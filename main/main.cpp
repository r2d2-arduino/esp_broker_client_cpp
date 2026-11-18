#include <stdio.h>
#include "esp_log.h"

#include "BrokerClient.h"

//static const char *TAG = "APP";

extern "C" void app_main() {
    BrokerClient client;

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
        

        /*int err = 5;
        ESP_LOGE(TAG, "Ошибка: код %d", err);
        ESP_LOGW(TAG, "Предупреждение");
        ESP_LOGI(TAG, "Приложение запущено");
        ESP_LOGD(TAG, "Отладочное значение: %d", 123);
        ESP_LOGV(TAG, "Очень подробное сообщение");*/

        //ESP_LOGI("APP", "Reply: %s", reply.c_str());
    } else {
        ESP_LOGE("APP", "WiFi connect failed");
    }

    while (true) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}