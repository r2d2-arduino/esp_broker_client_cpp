#include "Config.h"
#include "BrokerClient.h"

#include <cstring>
#include <string>
#include <vector>
#include <cstdio>
#include <algorithm>

#include <sys/socket.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <arpa/inet.h>
#include <unistd.h>

#include "cJSON.h"

#include "esp_log.h"
#include "nvs_flash.h"
#include "lwip/ip4_addr.h"

static const char* TAG = "BrokerClient";

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT      BIT1

BrokerClient::BrokerClient() {}

BrokerClient::~BrokerClient() {
    unsubscribe();
    disconnect();
    cleanupWifi();
}

// ---------------------------------------------------------------------------
// Wi-Fi station initialization (counterpart of network.WLAN(STATION))
// ---------------------------------------------------------------------------
bool BrokerClient::initWifi() {
    if (initialized_) return true;

    // Step 1: NVS, required by the Wi-Fi driver for its calibration data.
    // A full partition or a layout from another IDF version is erased and retried.
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK) return false;
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(ret));
        return false;
    }

    // Step 2: netif and the default event loop. Both tolerate being called again,
    // ESP_ERR_INVALID_STATE simply means another component already set them up.
    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(ret));
        return false;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default failed: %s", esp_err_to_name(ret));
        return false;
    }

    // Step 3: default STA netif, created only once per instance.
    if (!station_netif_) {
        station_netif_ = esp_netif_create_default_wifi_sta();
        if (!station_netif_) {
            ESP_LOGE(TAG, "Failed to create default wifi STA netif");
            cleanupWifi();
            return false;
        }
    }

    // Step 4: Wi-Fi driver. Guarded by a flag because esp_wifi_init() cannot be
    // called twice without an intervening deinit.
    if (!wifi_driver_inited_) {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        ret = esp_wifi_init(&cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(ret));
            cleanupWifi();
            return false;
        }
        wifi_driver_inited_ = true;
    }

    // Step 5: event group used to hand the connect() result back to the caller.
    if (!wifi_event_group_) {
        wifi_event_group_ = xEventGroupCreate();
        if (!wifi_event_group_) {
            ESP_LOGE(TAG, "Failed to create event group");
            cleanupWifi();
            return false;
        }
    }

    // Step 6: event handlers, registered once so retries do not stack duplicates.
    if (!wifi_any_id_inst_) {
        ret = esp_event_handler_instance_register(
            WIFI_EVENT, ESP_EVENT_ANY_ID,
            &BrokerClient::wifiEventHandler, this, &wifi_any_id_inst_);
        if (ret != ESP_OK) {
            cleanupWifi();
            return false;
        }
    }

    if (!ip_got_ip_inst_) {
        ret = esp_event_handler_instance_register(
            IP_EVENT, IP_EVENT_STA_GOT_IP,
            &BrokerClient::wifiEventHandler, this, &ip_got_ip_inst_);
        if (ret != ESP_OK) {
            cleanupWifi();
            return false;
        }
    }

    // Step 7: station configuration and driver start. Power save is disabled to
    // keep latency low for the broker request/response exchange.
    wifi_config_t wifi_config = {};
    std::strncpy(reinterpret_cast<char*>(wifi_config.sta.ssid),
                 AP_SSID, sizeof(wifi_config.sta.ssid) - 1);
    std::strncpy(reinterpret_cast<char*>(wifi_config.sta.password),
                 AP_PASSWORD, sizeof(wifi_config.sta.password) - 1);
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    if (esp_wifi_set_mode(WIFI_MODE_STA) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_STA, &wifi_config) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure/start WiFi");
        cleanupWifi();
        return false;
    }

    esp_wifi_set_ps(WIFI_PS_NONE);
    initialized_ = true;
    return true;
}

// Tear down in reverse order of acquisition; safe to call on a partial init.
void BrokerClient::cleanupWifi() {
    if (wifi_any_id_inst_) {
        esp_event_handler_instance_unregister(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_any_id_inst_);
        wifi_any_id_inst_ = nullptr;
    }
    if (ip_got_ip_inst_) {
        esp_event_handler_instance_unregister(IP_EVENT, IP_EVENT_STA_GOT_IP, ip_got_ip_inst_);
        ip_got_ip_inst_ = nullptr;
    }
    if (wifi_driver_inited_) {
        esp_wifi_stop();
        esp_wifi_deinit();
        wifi_driver_inited_ = false;
    }
    if (station_netif_) {
        esp_netif_destroy_default_wifi(station_netif_);
        station_netif_ = nullptr;
    }
    if (wifi_event_group_) {
        vEventGroupDelete(wifi_event_group_);
        wifi_event_group_ = nullptr;
    }
    initialized_ = false;
}

// ---------------------------------------------------------------------------
// Wi-Fi / IP event handler
// ---------------------------------------------------------------------------
void BrokerClient::wifiEventHandler(void* arg,
                                    esp_event_base_t base,
                                    int32_t id,
                                    void* data) {
    auto* self = static_cast<BrokerClient*>(arg);

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        auto* event = static_cast<wifi_event_sta_disconnected_t*>(data);
        if (DEBUG_MODE) {
            ESP_LOGW(TAG, "[WiFi] Disconnected, reason=%d (%s)",
                     event->reason, statusToStr(event->reason));
        }
        xEventGroupSetBits(self->wifi_event_group_, WIFI_FAIL_BIT);
    }
    else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        auto* event = static_cast<ip_event_got_ip_t*>(data);
        if (DEBUG_MODE) {
            ESP_LOGI(TAG, "[WiFi] Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        }
        xEventGroupSetBits(self->wifi_event_group_, WIFI_CONNECTED_BIT);
    }
}

// ---------------------------------------------------------------------------
// Refresh the cached addresses (currentIP / serverIP)
// ---------------------------------------------------------------------------
void BrokerClient::updateIpInfo() {
    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(station_netif_, &ip_info) != ESP_OK) return;

    char buf[16];

    ip4addr_ntoa_r(reinterpret_cast<ip4_addr_t*>(&ip_info.ip), buf, sizeof(buf));
    current_ip_ = buf;

    // The MicroPython original used ifconfig()[2], i.e. the gateway, as the
    // broker address. Keep that convention and latch it once: if not self.serverIP.
    if (server_ip_.empty()) {
        ip4addr_ntoa_r(reinterpret_cast<ip4_addr_t*>(&ip_info.gw), buf, sizeof(buf));
        server_ip_ = buf;
    }
}

// ---------------------------------------------------------------------------
// Associate with the access point
// ---------------------------------------------------------------------------
bool BrokerClient::connect(uint32_t timeout_ms) {
    if (!initWifi()) return false;

    // Reuse a live association: an assigned IP means there is nothing to wait for.
    esp_netif_ip_info_t ip_info;
    if (esp_netif_get_ip_info(station_netif_, &ip_info) == ESP_OK &&
        ip_info.ip.addr != 0) {
        if (DEBUG_MODE) ESP_LOGI(TAG, "[WiFi] Already connected: " IPSTR,
                                 IP2STR(&ip_info.ip));
        updateIpInfo();
        return true;
    }

    // Drop results of any previous attempt, then start association.
    xEventGroupClearBits(wifi_event_group_, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);

    if (DEBUG_MODE) ESP_LOGI(TAG, "[WiFi] Connecting to network...");

    esp_err_t err = esp_wifi_connect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN) {
        // ESP_ERR_WIFI_CONN means an association is already in progress, which is fine.
        if (DEBUG_MODE) ESP_LOGW(TAG, "esp_wifi_connect: %s", esp_err_to_name(err));
    }

    // Block until either event fires; the bits are left set for the next reader.
    EventBits_t bits = xEventGroupWaitBits(
        wifi_event_group_,
        WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
        pdFALSE, pdFALSE,
        pdMS_TO_TICKS(timeout_ms));

    if (bits & WIFI_CONNECTED_BIT) {
        updateIpInfo();
        return true;
    }

    if (DEBUG_MODE) ESP_LOGW(TAG, "[WiFi] Connection failed");
    disconnect();
    return false;
}

// ---------------------------------------------------------------------------
// Disassociation
// ---------------------------------------------------------------------------
void BrokerClient::disconnect() {
    if (initialized_) {
        esp_wifi_disconnect();
    }
    if (DEBUG_MODE) ESP_LOGI(TAG, "[WiFi] Disconnected");
}

// ---------------------------------------------------------------------------
// Open a TCP socket to the broker
// ---------------------------------------------------------------------------
int BrokerClient::getSocket() {
    if (server_ip_.empty()) {
        if (DEBUG_MODE) ESP_LOGE(TAG, "[Socket] server IP unknown");
        return -1;
    }

    int sock = ::socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (sock < 0) {
        if (DEBUG_MODE) ESP_LOGE(TAG, "[Socket] socket() errno=%d", errno);
        return -1;
    }

    sockaddr_in dest = {};
    dest.sin_family      = AF_INET;
    dest.sin_port        = htons(SOCKET_PORT);
    dest.sin_addr.s_addr = inet_addr(server_ip_.c_str());

    if (::connect(sock, reinterpret_cast<sockaddr*>(&dest), sizeof(dest)) != 0) {
        if (DEBUG_MODE) ESP_LOGE(TAG, "[Socket] connect(%s:%d) errno=%d",
                                 server_ip_.c_str(), SOCKET_PORT, errno);
        ::close(sock);
        return -1;
    }
    return sock;
}

// ---------------------------------------------------------------------------
// One-shot request with retries (counterpart of sendMsg)
// ---------------------------------------------------------------------------
// Writes the complete request and reads every TCP segment until the server
// closes the socket, so a reply split across packets is never truncated.
int BrokerClient::sendMsg(const std::string& msg,
                          char* out_buf,
                          size_t out_buf_size,
                          int max_retries) {
    if (!out_buf || out_buf_size == 0) return -1;
    out_buf[0] = '\0';

    // Retry loop: each attempt needs both an association and a fresh socket,
    // since the broker handles exactly one request per connection.
    int attempts = 0;
    while (attempts < max_retries) {
        attempts++;

        if (!connect()) {
            disconnect();
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        int sock = getSocket();
        if (sock < 0) {
            disconnect();
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        // Bounded waits: a silent broker must not stall the caller forever.
        struct timeval tv = { .tv_sec = 5, .tv_usec = 0 };
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        // 1. Write the whole request, looping over partial sends.
        size_t total_sent = 0;
        bool send_ok = true;
        while (total_sent < msg.size()) {
            ssize_t sent = ::send(sock, msg.data() + total_sent, msg.size() - total_sent, 0);
            if (sent <= 0) {
                send_ok = false;
                break;
            }
            total_sent += sent;
        }

        // 2. Read the reply until EOF (recvd == 0): the server closes the socket
        // right after answering, which is the only reliable end-of-message marker.
        int result = -1;
        if (send_ok) {
            size_t total_recvd = 0;
            while (total_recvd < out_buf_size - 1) {
                int recvd = ::recv(sock,
                                   out_buf + total_recvd,
                                   (out_buf_size - 1) - total_recvd,
                                   0);
                if (recvd > 0) {
                    total_recvd += recvd;
                } else if (recvd == 0) {
                    // Clean shutdown by the server: the reply is complete.
                    out_buf[total_recvd] = '\0';
                    result = static_cast<int>(total_recvd);
                    break;
                } else {
                    // Receive timeout or socket error.
                    result = -1;
                    break;
                }
            }
            // Buffer filled to capacity: terminate the string anyway.
            if (total_recvd == out_buf_size - 1) {
                out_buf[total_recvd] = '\0';
                result = static_cast<int>(total_recvd);
            }
        }

        // Only a complete read counts as success; anything else is retried.
        ::close(sock);
        if (result >= 0) return result;
    }
    return -1;
}


// ---------------------------------------------------------------------------
// Subscription to server updates (persistent TCP connection)
// ---------------------------------------------------------------------------

// Write the entire buffer, retrying partial sends; false on any socket error.
bool BrokerClient::sendAll(int sock, const std::string& data) {
    size_t total_sent = 0;
    while (total_sent < data.size()) {
        ssize_t sent = ::send(sock, data.data() + total_sent, data.size() - total_sent, 0);
        if (sent <= 0) return false;
        total_sent += sent;
    }
    return true;
}

// Socket options for a long-lived connection: keepalive detects a dead peer,
// NODELAY keeps small update lines from being batched.
void BrokerClient::enableKeepalive(int sock) {
    int keepalive = 1;
    int keepidle  = 15; // Start probing after 15 s of silence
    int keepintvl = 5;  // 5 s between probes
    int keepcnt   = 3;  // Drop the socket after 3 failed probes (~30 s)

    setsockopt(sock, SOL_SOCKET, SO_KEEPALIVE, &keepalive, sizeof(keepalive));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPIDLE, &keepidle, sizeof(keepidle));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPINTVL, &keepintvl, sizeof(keepintvl));
    setsockopt(sock, IPPROTO_TCP, TCP_KEEPCNT, &keepcnt, sizeof(keepcnt));

    int nodelay = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

    // Wait for server events indefinitely; keepalive is the liveness check.
    struct timeval tv_inf = { .tv_sec = 0, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv_inf, sizeof(tv_inf));

    struct timeval tv_snd = { .tv_sec = 5, .tv_usec = 0 };
    setsockopt(sock, SOL_SOCKET, SO_SNDTIMEO, &tv_snd, sizeof(tv_snd));
}

// Trim separators and force the broker topic prefix: "meteo/temp" -> "sub/meteo/temp".
// Wildcards and empty topics collapse to "sub" (everything).
std::string BrokerClient::normalizeSubTopic(const std::string& topic) {
    std::string clean = topic;
    while (!clean.empty() && (clean.front() == '/' || clean.front() == ' ')) {
        clean.erase(clean.begin());
    }
    while (!clean.empty() && (clean.back() == '/' || clean.back() == ' ' || clean.back() == '\r' || clean.back() == '\n')) {
        clean.pop_back();
    }

    if (clean.empty() || clean == "*" || clean == "*/*") {
        return "sub";
    }
    if (clean == "sub" || clean.rfind("sub/", 0) == 0) {
        return clean;
    }
    return "sub/" + clean;
}

// Register a topic (and optionally a new callback) and make sure the background
// task is running. Adding a topic to a live connection sends it immediately.
bool BrokerClient::subscribe(const std::string& topic,
                             UpdateCallback callback,
                             uint32_t task_stack_size,
                             UBaseType_t task_priority) {
    std::string norm_topic = normalizeSubTopic(topic);

    // Shared state: the subscription task may be reading it right now.
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        if (callback) {
            sub_callback_ = std::move(callback);
        }
        if (std::find(sub_topics_.begin(), sub_topics_.end(), norm_topic) == sub_topics_.end()) {
            sub_topics_.push_back(norm_topic);
        }

        // Connection already up: push the new topic into the open socket.
        if (sub_sock_ >= 0) {
            sendAll(sub_sock_, norm_topic + "\n");
        }
    }

    // One task serves all topics, so an already running one is reused.
    if (sub_running_.load()) {
        return true;
    }

    sub_running_ = true;
    BaseType_t res = xTaskCreate(
        &BrokerClient::subscribeTask,
        "broker_sub",
        task_stack_size,
        this,
        task_priority,
        &sub_task_handle_);

    if (res != pdPASS) {
        sub_running_ = false;
        sub_task_handle_ = nullptr;
        ESP_LOGE(TAG, "[Sub] Failed to create subscribe task");
        return false;
    }

    return true;
}

// Stop the task and release the socket. Closing it here is what unblocks the
// recv() the task is parked in, so shutdown does not have to wait for keepalive.
void BrokerClient::unsubscribe() {
    sub_running_ = false;
    sub_active_  = false;

    // Close the socket to immediately unblock recv() in the background task.
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        if (sub_sock_ >= 0) {
            ::shutdown(sub_sock_, SHUT_RDWR);
            ::close(sub_sock_);
            sub_sock_ = -1;
        }
        sub_topics_.clear();
    }

    // Wait for the task to exit on its own (up to 1 s).
    for (int i = 0; i < 20 && sub_task_handle_ != nullptr; ++i) {
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

// Parse one received line: either the subscription acknowledgement or an update
// notification, which is forwarded to the user callback.
void BrokerClient::processSubLine(const std::string& line) {
    if (line == "sub:ok") {
        sub_active_ = true;
        if (DEBUG_MODE) ESP_LOGI(TAG, "[Sub] Subscription confirmed");
        return;
    }

    // Expected server format: upd/<device>/<sensor>/<value>
    if (line.rfind("upd/", 0) == 0) {
        size_t pos1 = line.find('/', 4);
        if (pos1 == std::string::npos) return;

        size_t pos2 = line.find('/', pos1 + 1);
        if (pos2 == std::string::npos) return;

        std::string device = line.substr(4, pos1 - 4);
        std::string sensor = line.substr(pos1 + 1, pos2 - (pos1 + 1));
        std::string value  = line.substr(pos2 + 1); // The value may contain '/', take the rest of the line

        // Copy the callback under the lock, then invoke it outside: user code
        // may call subscribe() again and must not deadlock on sub_mutex_.
        UpdateCallback cb;
        {
            std::lock_guard<std::mutex> lock(sub_mutex_);
            cb = sub_callback_;
        }
        if (cb) {
            cb(device, sensor, value);
        }
    }
}

// Background task body: maintain one persistent connection, replay all topics
// after every reconnect and dispatch incoming lines until unsubscribe().
void BrokerClient::subscribeTask(void* arg) {
    auto* self = static_cast<BrokerClient*>(arg);
    std::string rx_accum;
    char buf[256];

    // Outer loop: one iteration per connection attempt.
    while (self->sub_running_.load()) {
        if (!self->connect()) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        int sock = self->getSocket();
        if (sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        enableKeepalive(sock);

        // Build the subscription packet from all active topics and publish the
        // socket handle so subscribe() can add topics to this connection.
        std::string sub_payload;
        {
            std::lock_guard<std::mutex> lock(self->sub_mutex_);
            self->sub_sock_ = sock;
            for (const auto& t : self->sub_topics_) {
                sub_payload += t + "\n";
            }
        }

        if (!sub_payload.empty() && !sendAll(sock, sub_payload)) {
            std::lock_guard<std::mutex> lock(self->sub_mutex_);
            if (self->sub_sock_ == sock) {
                ::close(sock);
                self->sub_sock_ = -1;
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }

        rx_accum.clear();

        // Inner loop: read incoming lines until the link drops or unsubscribe()
        // is called. TCP gives no message boundaries, so bytes are accumulated
        // and split on '\n'; a partial line stays in rx_accum for the next recv().
        while (self->sub_running_.load()) {
            ssize_t r = ::recv(sock, buf, sizeof(buf) - 1, 0);
            if (r <= 0) {
                if (self->sub_running_.load() && DEBUG_MODE) {
                    ESP_LOGW(TAG, "[Sub] Connection lost (r=%d, errno=%d), reconnecting...",
                             static_cast<int>(r), errno);
                }
                break;
            }

            rx_accum.append(buf, r);

            size_t pos;
            while ((pos = rx_accum.find('\n')) != std::string::npos) {
                std::string line = rx_accum.substr(0, pos);
                rx_accum.erase(0, pos + 1);

                while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) {
                    line.pop_back();
                }
                if (!line.empty()) {
                    self->processSubLine(line);
                }
            }
        }

        // Connection teardown: clear the confirmed flag and release the socket
        // only if it is still the one this iteration opened.
        self->sub_active_ = false;
        {
            std::lock_guard<std::mutex> lock(self->sub_mutex_);
            if (self->sub_sock_ == sock) {
                ::close(sock);
                self->sub_sock_ = -1;
            }
        }

        if (self->sub_running_.load()) {
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
    }

    // Clear the handle before self-deleting so unsubscribe() stops waiting.
    self->sub_task_handle_ = nullptr;
    vTaskDelete(nullptr);
}

// ---------------------------------------------------------------------------
// Disconnect reason codes to text (counterpart of _status_to_str)
// ---------------------------------------------------------------------------
const char* BrokerClient::statusToStr(uint8_t reason) {
    switch (reason) {
        case WIFI_REASON_AUTH_EXPIRE:       return "AUTH EXPIRE";
        case WIFI_REASON_AUTH_FAIL:         return "WRONG PASSWORD / AUTH FAIL";
        case WIFI_REASON_NO_AP_FOUND:       return "NETWORK NOT FOUND";
        case WIFI_REASON_ASSOC_FAIL:        return "ASSOC FAIL";
        case WIFI_REASON_HANDSHAKE_TIMEOUT: return "HANDSHAKE TIMEOUT";
        case WIFI_REASON_BEACON_TIMEOUT:    return "WIFI BEACON TIMEOUT";
        case WIFI_REASON_CONNECTION_FAIL:   return "CONNECT FAIL";
        default:                             return "UNKNOWN";
    }
}

// ---------------------------------------------------------------------------
// JSON helper: pull one [value, timestamp] pair out of a broker reply
// ---------------------------------------------------------------------------
SensorVal BrokerClient::getSensorValue(const char* json,
                                       const char* sensor,
                                       const char* category) {
    SensorVal result;
    if (!json || !sensor || sensor[0] == '\0') {
        return result;
    }

    cJSON* root = cJSON_Parse(json);
    if (!root) {
        return result;
    }

    // A non-empty category selects a nested object, otherwise the root is used.
    const cJSON* target_obj = root;
    if (category && category[0] != '\0') {
        target_obj = cJSON_GetObjectItemCaseSensitive(root, category);
    }

    // The broker encodes each sensor as a two-element array: [value, timestamp].
    // Both element types are checked so a malformed reply yields success = false.
    if (cJSON_IsObject(target_obj)) {
        const cJSON* arr = cJSON_GetObjectItemCaseSensitive(target_obj, sensor);
        if (cJSON_IsArray(arr) && cJSON_GetArraySize(arr) >= 2) {
            const cJSON* val = cJSON_GetArrayItem(arr, 0);
            const cJSON* ts  = cJSON_GetArrayItem(arr, 1);

            if (cJSON_IsString(val) && cJSON_IsNumber(ts)) {
                result.value     = val->valuestring;
                result.timestamp = static_cast<long long>(ts->valuedouble);
                result.success   = true;
            }
        }
    }

    cJSON_Delete(root);
    return result;
}
