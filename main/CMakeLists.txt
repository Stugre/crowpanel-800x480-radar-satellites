idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES
        driver
        esp_http_client
        esp_http_server
        esp_lcd
        esp_netif
        esp_wifi
        esp_driver_sdspi
        esp_driver_spi
        fatfs
        mbedtls
        nvs_flash
        sdmmc
)
