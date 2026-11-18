#pragma once

#include <string>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"

struct SensorVal {
    bool        success   = false;
    std::string value;
    long long   timestamp = 0; // Инициализируем нулём, чтобы избежать мусора
};

class BrokerClient {
public:
    // Аналог DEBUG_MODE в MicroPython
    static constexpr int DEBUG_MODE = 0;

    BrokerClient();
    ~BrokerClient();

    // Подключиться к WiFi. Возвращает true при успехе.
    bool connect(uint32_t timeout_ms = 10000);

    // Отключиться / выключить станцию.
    void disconnect();

    // Открыть TCP-сокет к серверу. Возвращает fd >= 0 при успехе, -1 — иначе.
    int getSocket();

    // Отправить сообщение с ретраями. Возвращает ответ сервера (пустая строка — ошибка).
    int sendMsg(const std::string& msg,
                          char* out_buf,
                          size_t out_buf_size,
                          int max_retries = 5);

    const std::string& currentIP() const { return current_ip_; }
    const std::string& serverIP()  const { return server_ip_;  }

    static SensorVal getSensorValue(const char* json,
                                    const char* sensor,
                                    const char* category = nullptr);

private:
    bool initWifi();
    void cleanupWifi();
    void updateIpInfo();

    static void        wifiEventHandler(void* arg,
                                        esp_event_base_t base,
                                        int32_t id,
                                        void* data);

    static const char* statusToStr(uint8_t reason);

    esp_netif_t*                 station_netif_      = nullptr;
    EventGroupHandle_t           wifi_event_group_   = nullptr;
    esp_event_handler_instance_t wifi_any_id_inst_   = nullptr;
    esp_event_handler_instance_t ip_got_ip_inst_     = nullptr;
    bool                         wifi_driver_inited_ = false;
    bool                         initialized_        = false;

    std::string current_ip_;
    std::string server_ip_;   // как self.serverIP — IP шлюза
};