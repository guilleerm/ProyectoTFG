idf_component_register(
    SRCS
        "bno08x_hal.c"
        "bno08x_hal_spi.c"
        "euler.c"
        "sh2.c"
        "sh2_SensorValue.c"
        "sh2_util.c"
        "shtp.c"
    INCLUDE_DIRS "."
    REQUIRES
        "driver"
        "esp_driver_spi"
        "esp_timer"
        "freertos"
)
