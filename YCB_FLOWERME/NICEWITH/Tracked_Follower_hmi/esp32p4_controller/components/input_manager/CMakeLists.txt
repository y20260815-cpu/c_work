idf_component_register(
    SRCS "InputManager.cpp"
    INCLUDE_DIRS "."
    REQUIRES buzzer driver esp_adc freertos esp_timer
)
