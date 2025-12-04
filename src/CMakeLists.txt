# Component definition for the application sources
idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_gpio esp_event esp_netif esp_wifi esp_eth nvs_flash esp_http_server mbedtls app_update
)
