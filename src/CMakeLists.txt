idf_component_register(
    SRCS
        "main.c"
        "i2c_bus.c"
        "bma180.c"
        "itg3205.c"
        "imu_service.c"
        "uart_cli.c"
        "gps_service.c"
        "trip_button.c"
    INCLUDE_DIRS "."
    REQUIRES
        esp_driver_i2c
        esp_driver_gpio
        esp_driver_uart
        esp_timer
        esp_hw_support
)
