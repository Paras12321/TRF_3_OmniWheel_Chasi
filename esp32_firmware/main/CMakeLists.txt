idf_component_register(SRCS "hello_world_main.c"
                       PRIV_REQUIRES spi_flash esp_wifi nvs_flash esp_event led_strip esp_driver_gpio esp_driver_uart 
                       INCLUDE_DIRS "")
