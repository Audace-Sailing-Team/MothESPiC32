idf_component_register(
    SRCS "main.c" "us_acquisition.c"
    INCLUDE_DIRS "."
    REQUIRES driver esp_timer freertos esp_rom esp_wifi esp_event esp_netif nvs_flash lwip esp_system
)
