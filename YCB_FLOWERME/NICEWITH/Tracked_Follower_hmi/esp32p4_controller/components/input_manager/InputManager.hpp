#pragma once

#include <stdint.h>

#include "Buzzer.hpp"
#include "esp_adc/adc_oneshot.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/** Continuously sampled, shared snapshot for hardware and touch inputs. */
class InputManager {
public:
    struct Snapshot {
        Buzzer::PortStatus pca{};
        Buzzer::AdcStatus adc{};
        uint8_t direction_keys = 0; // bit0=F, bit1=R, bit2=GPIO3, bit3=GPIO4
        bool gpio5_high = false;
        bool adc20_valid = false;
        int adc20_raw = -1;
        uint8_t touch_direction_keys = 0;
        uint8_t touch_lift_keys = 0;
        bool touch_cruise = false;
        int64_t touch_sample_us = 0;
        uint32_t pca_sequence = 0;
        uint32_t adc_sequence = 0;
        uint32_t touch_sequence = 0;
    };

    static InputManager &instance();
    bool start();
    Snapshot read() const;
    void publishTouchDirection(uint8_t direction_keys);
    void publishTouchAux(uint8_t lift_keys, bool cruise);

private:
    InputManager() = default;
    static void taskEntry(void *context);
    void run();

    mutable portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    Snapshot snapshot_{};
    adc_oneshot_unit_handle_t adc1_ = nullptr;
    TaskHandle_t task_ = nullptr;
};
