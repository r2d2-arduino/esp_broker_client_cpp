#pragma once

#include <string>
#include <vector>
#include <functional>
#include <atomic>
#include <mutex>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"

/**
 * @brief A single sensor reading extracted from a broker JSON reply.
 *
 * value and timestamp are only meaningful when success is true.
 */
struct SensorVal {
    bool        success   = false;
    std::string value;
    long long   timestamp = 0;
};

/**
 * @brief Wi-Fi station and TCP client for the local sensor broker.
 *
 * C++ port of the original MicroPython client. The broker is assumed to run on
 * the gateway of the joined network (see updateIpInfo()) and to listen on
 * SOCKET_PORT. Credentials and port are taken from Config.h.
 *
 * Two exchange patterns are supported:
 * - one-shot request/response through sendMsg(): the server replies and closes
 *   the socket, so the answer is read until EOF;
 * - push subscription through subscribe(): a persistent socket kept alive by
 *   TCP keepalive and served by a dedicated FreeRTOS task that reconnects on
 *   any failure.
 *
 * The instance owns all Wi-Fi state (netif, driver, event handlers, event
 * group); the destructor stops the subscription, disconnects and releases it.
 * Subscription state is guarded by an internal mutex, so subscribe() and
 * unsubscribe() may be called from a different task than the one receiving
 * updates. The update callback itself runs in the subscription task context.
 */
class BrokerClient {
public:
    /// Set to 1 to enable verbose Wi-Fi / socket / subscription tracing.
    static constexpr int DEBUG_MODE = 0;

    /// Incoming update handler: (device, sensor, value).
    using UpdateCallback = std::function<void(const std::string& device,
                                              const std::string& sensor,
                                              const std::string& value)>;

    BrokerClient();
    ~BrokerClient();

    /**
     * @brief Join the configured access point and wait for an IP address.
     *
     * Initializes Wi-Fi on the first call and reuses an existing association
     * when one is already up. On timeout or failure the station is disconnected.
     *
     * @param timeout_ms Maximum time to wait for the GOT_IP event.
     * @return true if the station has an IP address.
     */
    bool connect(uint32_t timeout_ms = 10000);

    /// Disassociate from the AP. The driver stays initialized, so connect() can run again.
    void disconnect();

    /**
     * @brief Open a TCP socket to serverIP():SOCKET_PORT.
     * @return Socket descriptor (>= 0) on success, -1 on failure.
     *         The caller owns the descriptor and must close it.
     */
    int getSocket();

    /**
     * @brief Send a one-shot request ("pub/..." or "ret/...") and read the reply.
     *
     * The whole request is written, then the answer is accumulated until the
     * server closes the connection or the buffer is full. Failed attempts are
     * retried after a 2 s pause. out_buf is always NUL-terminated.
     *
     * @param msg          Request line, without a trailing newline.
     * @param out_buf      Buffer that receives the reply.
     * @param out_buf_size Capacity of out_buf, including the terminating NUL.
     * @param max_retries  Maximum number of attempts.
     * @return Number of bytes stored in out_buf, or -1 if all attempts failed.
     */
    int sendMsg(const std::string& msg,
                char* out_buf,
                size_t out_buf_size,
                int max_retries = 5);

    /**
     * @brief Subscribe to server push updates in a background FreeRTOS task.
     *
     * The first call starts the task, later calls add topics to the live
     * connection. The callback is invoked for every "upd/<device>/<sensor>/<value>"
     * line, from the subscription task context.
     *
     * @param topic Examples: "sub" (everything), "sub/meteo" (one device),
     *              "sub/meteo/temp" (one sensor). A bare "meteo" or "meteo/temp"
     *              also works, the "sub/" prefix is added automatically.
     * @param callback Handler for incoming updates; keep the previous one if empty.
     * @param task_stack_size Stack size of the subscription task, in bytes.
     * @param task_priority   FreeRTOS priority of the subscription task.
     * @return false only if the task could not be created.
     */
    bool subscribe(const std::string& topic,
                   UpdateCallback callback,
                   uint32_t task_stack_size = 4096,
                   UBaseType_t task_priority = 5);

    /// Stop the subscription, close the persistent socket and clear all topics.
    /// Blocks for up to 1 s waiting for the background task to exit.
    void unsubscribe();

    /// true once the server confirmed the subscription ("sub:ok") on the current connection.
    bool isSubscribed() const { return sub_active_.load(); }

    /// IP address of the station, refreshed on every successful connect().
    const std::string& currentIP() const { return current_ip_; }
    /// Broker address: the network gateway, captured once after the first connect().
    const std::string& serverIP()  const { return server_ip_;  }

    /**
     * @brief Extract one sensor reading from a broker JSON reply.
     *
     * Expected shape: {"temp": ["21.5", 1700000000], ...}, optionally nested
     * inside a category object.
     *
     * @param json     NUL-terminated JSON document.
     * @param sensor   Sensor key to look up.
     * @param category Optional enclosing object; nullptr or "" searches the root.
     * @return Parsed reading, with success = false when absent or malformed.
     */
    static SensorVal getSensorValue(const char* json,
                                    const char* sensor,
                                    const char* category = nullptr);

private:
    /// Bring up NVS, netif, the Wi-Fi driver and event handlers. Idempotent.
    bool initWifi();
    /// Release everything initWifi() acquired, in reverse order.
    void cleanupWifi();
    /// Cache the station IP and, once, the gateway used as broker address.
    void updateIpInfo();

    /// Wi-Fi / IP event sink; signals the connect() wait through the event group.
    static void        wifiEventHandler(void* arg,
                                        esp_event_base_t base,
                                        int32_t id,
                                        void* data);
    /// Human-readable name of a Wi-Fi disconnect reason code.
    static const char* statusToStr(uint8_t reason);

    // Subscription helpers
    static void        subscribeTask(void* arg);   ///< Background task: connect, subscribe, dispatch, reconnect.
    static void        enableKeepalive(int sock);  ///< TCP keepalive / NODELAY / timeouts for the persistent socket.
    static bool        sendAll(int sock, const std::string& data); ///< Write the whole buffer, handling partial sends.
    static std::string normalizeSubTopic(const std::string& topic); ///< Trim and force the "sub/" prefix.
    void               processSubLine(const std::string& line);    ///< Handle one received line ("sub:ok" or "upd/...").

    esp_netif_t*                 station_netif_      = nullptr;
    EventGroupHandle_t           wifi_event_group_   = nullptr;
    esp_event_handler_instance_t wifi_any_id_inst_   = nullptr;
    esp_event_handler_instance_t ip_got_ip_inst_     = nullptr;
    bool                         wifi_driver_inited_ = false;
    bool                         initialized_        = false;

    std::string current_ip_;
    std::string server_ip_;

    // Persistent subscription state
    std::atomic<bool>        sub_running_{false};
    std::atomic<bool>        sub_active_{false};
    int                      sub_sock_        = -1;
    TaskHandle_t             sub_task_handle_ = nullptr;
    std::mutex               sub_mutex_;
    std::vector<std::string> sub_topics_;
    UpdateCallback           sub_callback_;
};
