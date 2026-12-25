#pragma once

#include <stdint.h>
#include <atomic>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "lvgl.h"

class Buzzer {
public:
    struct PortStatus {
        enum class Error : uint8_t {
            None, BusInit, AddressNack, BusTimeout, Setup, ReadInput
        };
        bool valid = false;
        uint8_t inputs = 0;
        uint8_t outputs = 0;
        Error error = Error::BusInit;
        uint8_t address_acks = 0; // Bits 0..7 represent addresses 0x20..0x27.
    };

    // ADS1115 state types are kept here because the converter shares this
    // component's I2C bus; sampling is scheduled by InputManager.
    struct AdcStatus {
        enum class Error : uint8_t {
            None, BusInit, AddressNack, BusTimeout, ConfigWrite, ConversionRead
        };
        bool valid = false;
        int16_t raw[4] = {0, 0, 0, 0};
        float millivolts[4] = {0, 0, 0, 0};
        Error error = Error::BusInit;
    };

    static Buzzer &instance();
    esp_err_t initialize();
    PortStatus initialPortStatus() const { return initial_port_status_; }
    PortStatus readPortStatus();
    AdcStatus initialAdcStatus() const { return initial_adc_status_; }
    bool adcReady() const { return adc_ != nullptr; }
    esp_err_t beginAdcConversion(uint8_t channel);
    esp_err_t readAdcConversion(int16_t &raw);
    void keyTone(uint32_t duration_ms = 45);
    void attach(lv_obj_t *object);
    void attachToTree(lv_obj_t *root);

private:
    Buzzer() = default;
    static void toneTask(void *context);
    static void touchEvent(lv_event_t *event);
    esp_err_t writeRegister(uint8_t reg, uint8_t value);

    i2c_master_bus_handle_t bus_ = nullptr;
    i2c_master_dev_handle_t expander_ = nullptr;
    i2c_master_dev_handle_t adc_ = nullptr;
    QueueHandle_t tone_requests_ = nullptr;
    std::atomic<uint8_t> output_latch_{0};
    PortStatus initial_port_status_;
    AdcStatus initial_adc_status_;
};
