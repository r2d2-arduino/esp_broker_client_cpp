idf_component_register(
    SRCS "main.cpp" "BrokerClient.cpp" 
    INCLUDE_DIRS "."
    REQUIRES esp_wifi esp_event nvs_flash esp_netif lwip json
)
