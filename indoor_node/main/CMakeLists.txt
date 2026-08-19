idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_http_client esp_wifi esp_event nvs_flash lvgl driver esp_driver_spi)