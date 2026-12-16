idf_component_register(
    SRCS
        "src/bno055.c"
        "src/bno055_support.c"
        "src/bno055_uart.c"

    INCLUDE_DIRS
        "include"

    REQUIRES
        esp_driver_uart
        esp_driver_gpio

    PRIV_REQUIRES
        log
)