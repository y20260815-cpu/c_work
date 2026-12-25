idf_component_register(
    SRCS "Buzzer.cpp"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_i2c freertos lvgl__lvgl
    PRIV_REQUIRES esp_timer
)
