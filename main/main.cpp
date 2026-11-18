#include <stdio.h>
#include "esp_log.h"

#include "BrokerClient.h"

//static const char *TAG = "APP";

void ret_test(BrokerClient& client){
    if (client.connect()) {
        ESP_LOGI("APP", "WiFi OK, my IP=%s, server IP=%s",
                 client.currentIP().c_str(),
                 client.serverIP().c_str());
        
        char c_reply[512];
        int res = client.sendMsg("ret/meteo", c_reply, sizeof(c_reply));

        if (res > 0){
            printf( "Response: %s\n", c_reply);

            SensorVal temp = BrokerClient::getSensorValue(c_reply, "temp");
            const char* temp_val = "-";
            if (temp.success) {
                temp_val = temp.value.c_str();    
            }
            printf("Temp: %s\n", temp_val);

            SensorVal hum = BrokerClient::getSensorValue(c_reply, "hum");
            if (hum.success) {
                printf("Hum: %s\n", hum.value.c_str());
            }
        } else {
            printf( "No response!\n");
        }
    } else {
        ESP_LOGE("APP", "WiFi connect failed");
    }
}

void sub_test(BrokerClient& client){
    if (client.connect()) {
        ESP_LOGI("APP", "WiFi OK, server IP=%s", client.serverIP().c_str());

        // Подписываемся на все датчики устройства "meteo" (или "sub" для вообще всех событий)
        client.subscribe("sub/meteo", [](const std::string& device,
                                         const std::string& sensor,
                                         const std::string& value) {
            printf("[UPDATE] %s/%s = %s\n",
                   device.c_str(), sensor.c_str(), value.c_str());
        });
    }

    while (true) {
        // Основной цикл свободен (например, для обновления дисплея)
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

extern "C" void app_main() {
    vTaskDelay(pdMS_TO_TICKS(2000));

    BrokerClient client;

    //ret_test(client);
    sub_test(client);

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}