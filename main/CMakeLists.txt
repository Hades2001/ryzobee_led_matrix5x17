idf_component_register(SRCS "led_strip_example_main.c"
                       PRIV_REQUIRES esp_driver_rmt esp_wifi esp_netif esp_event nvs_flash
                       INCLUDE_DIRS ".")
