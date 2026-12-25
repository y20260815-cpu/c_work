#include "Buzzer.hpp"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <algorithm>

namespace {
constexpr const char *TAG = "Buzzer";
constexpr uint8_t kPca9555Address = 0x21; // A0 high, A1/A2 low.
constexpr uint8_t kInputPort0 = 0x00;
constexpr uint8_t kOutputPort1 = 0x03;
constexpr uint8_t kConfigPort0 = 0x06;
constexpr uint8_t kConfigPort1 = 0x07;
constexpr uint8_t kBuzzerMask = 1u << 7; // IO_17 / IOO_7, active high.
constexpr int kI2cTimeoutMs = 20;

constexpr uint8_t kAds1115Address = 0x48; // ADDR tied to GND through R1 (10K).
constexpr uint8_t kAdsConversionReg = 0x00;
constexpr uint8_t kAdsConfigReg = 0x01;
constexpr uint16_t kAdsMuxAin0Single = 0x4; // 100b: AINx vs GND, x = mux + channel.
constexpr uint16_t kAdsDataRate128Sps = 0x4;
constexpr int kAdsI2cTimeoutMs = 5;
}

Buzzer &Buzzer::instance()
{
    static Buzzer buzzer;
    return buzzer;
}

esp_err_t Buzzer::writeRegister(uint8_t reg, uint8_t value)
{
    const uint8_t bytes[] = {reg, value};
    return i2c_master_transmit(expander_, bytes, sizeof(bytes), kI2cTimeoutMs);
}

esp_err_t Buzzer::beginAdcConversion(uint8_t channel)
{
    if (!adc_ || channel > 3) return ESP_ERR_INVALID_STATE;
    const uint16_t config = (1u << 15) | ((kAdsMuxAin0Single + channel) << 12) |
                            (1u << 9) | (1u << 8) |
                            (kAdsDataRate128Sps << 5) | 0x0003;
    const uint8_t bytes[] = {kAdsConfigReg, uint8_t(config >> 8), uint8_t(config & 0xff)};
    return i2c_master_transmit(adc_, bytes, sizeof(bytes), kAdsI2cTimeoutMs);
}

esp_err_t Buzzer::readAdcConversion(int16_t &raw)
{
    uint8_t rx[2];
    const esp_err_t err = i2c_master_transmit_receive(
        adc_, &kAdsConversionReg, 1, rx, sizeof(rx), kAdsI2cTimeoutMs);
    if (err == ESP_OK) raw = int16_t((rx[0] << 8) | rx[1]);
    return err;
}

esp_err_t Buzzer::initialize()
{
    if (tone_requests_) return ESP_OK;

    i2c_master_bus_config_t bus_config{};
    bus_config.i2c_port = I2C_NUM_0; // Touch and camera use BSP I2C1.
    bus_config.sda_io_num = GPIO_NUM_47;
    bus_config.scl_io_num = GPIO_NUM_46;
    bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_config.glitch_ignore_cnt = 7;
    bus_config.flags.enable_internal_pullup = true;

    i2c_device_config_t device_config{};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = kPca9555Address;
    device_config.scl_speed_hz = 100000;

    using Error = PortStatus::Error;
    initial_port_status_ = {};
    esp_err_t err = i2c_new_master_bus(&bus_config, &bus_);
    if (err == ESP_OK) {
        err = i2c_master_probe(bus_, kPca9555Address, kI2cTimeoutMs);
        if (err == ESP_ERR_NOT_FOUND) {
            initial_port_status_.error = Error::AddressNack;
            for (uint8_t address = 0x20; address <= 0x27; ++address) {
                if (address == kPca9555Address) continue;
                const esp_err_t probe = i2c_master_probe(bus_, address, kI2cTimeoutMs);
                if (probe == ESP_OK) {
                    initial_port_status_.address_acks |= 1u << (address - 0x20);
                } else if (probe == ESP_ERR_TIMEOUT) {
                    initial_port_status_.error = Error::BusTimeout;
                    break;
                }
            }
        } else if (err == ESP_ERR_TIMEOUT) {
            initial_port_status_.error = Error::BusTimeout;
        } else if (err == ESP_OK) {
            initial_port_status_.error = Error::Setup;
            initial_port_status_.address_acks = 1u << (kPca9555Address - 0x20);
        }
    }
    if (err == ESP_OK) err = i2c_master_bus_add_device(bus_, &device_config, &expander_);
    // Set the output latch low before enabling the relay driver outputs.
    if (err == ESP_OK) err = writeRegister(kOutputPort1, 0);
    if (err == ESP_OK) err = writeRegister(kConfigPort0, 0xff);
    if (err == ESP_OK) err = writeRegister(kConfigPort1, 0);
    if (err == ESP_OK) {
        err = i2c_master_transmit_receive(expander_, &kInputPort0, 1,
                                          &initial_port_status_.inputs, 1, kI2cTimeoutMs);
    }
    output_latch_.store(0, std::memory_order_relaxed);

    // ADS1115 (0x48) shares the same bus. Its absence must not fail the
    // buzzer/PCA9555 path, so failures here only affect initial_adc_status_.
    using AdcError = AdcStatus::Error;
    initial_adc_status_ = {};
    if (err == ESP_OK) {
        const esp_err_t adc_probe = i2c_master_probe(bus_, kAds1115Address, kI2cTimeoutMs);
        if (adc_probe == ESP_OK) {
            i2c_device_config_t adc_config{};
            adc_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
            adc_config.device_address = kAds1115Address;
            adc_config.scl_speed_hz = 100000;
            const esp_err_t add_err = i2c_master_bus_add_device(bus_, &adc_config, &adc_);
            if (add_err != ESP_OK) {
                initial_adc_status_.error = AdcError::BusInit;
                ESP_LOGW(TAG, "ADS1115 0x%02X add failed: %s", (unsigned)kAds1115Address,
                         esp_err_to_name(add_err));
            }
        } else {
            initial_adc_status_.error = adc_probe == ESP_ERR_TIMEOUT ?
                AdcError::BusTimeout : AdcError::AddressNack;
            ESP_LOGW(TAG, "ADS1115 0x%02X not found: %s", (unsigned)kAds1115Address,
                     esp_err_to_name(adc_probe));
        }
    }

    if (err == ESP_OK) {
        tone_requests_ = xQueueCreate(1, sizeof(uint32_t));
        if (!tone_requests_ ||
            xTaskCreate(toneTask, "buzzer", 3072, this, 3, nullptr) != pdPASS)
            err = ESP_ERR_NO_MEM;
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCA9555 0x%02X initialization failed: %s stage=%u ack_mask=0x%02X",
                 (unsigned)kPca9555Address, esp_err_to_name(err),
                 (unsigned)initial_port_status_.error, (unsigned)initial_port_status_.address_acks);
        if (tone_requests_) vQueueDelete(tone_requests_);
        if (adc_) i2c_master_bus_rm_device(adc_);
        if (expander_) i2c_master_bus_rm_device(expander_);
        if (bus_) i2c_del_master_bus(bus_);
        tone_requests_ = nullptr;
        adc_ = nullptr;
        expander_ = nullptr;
        bus_ = nullptr;
        return err;
    }

    initial_port_status_.valid = true;
    initial_port_status_.error = Error::None;
    ESP_LOGI(TAG, "PCA9555 0x%02X ready on SDA47/SCL46, buzzer IO_17; ADS1115 0x%02X %s",
             (unsigned)kPca9555Address, (unsigned)kAds1115Address, adc_ ? "ready" : "not found");
    return ESP_OK;
}

void Buzzer::keyTone(uint32_t duration_ms)
{
    if (tone_requests_ && duration_ms) xQueueOverwrite(tone_requests_, &duration_ms);
}

Buzzer::PortStatus Buzzer::readPortStatus()
{
    PortStatus status;
    status.address_acks = 1u << (kPca9555Address - 0x20);
    if (!expander_) {
        status.error = PortStatus::Error::BusInit;
        return status;
    }
    const esp_err_t input_err = i2c_master_transmit_receive(
        expander_, &kInputPort0, 1, &status.inputs, 1, 5);
    status.outputs = output_latch_.load(std::memory_order_relaxed);
    if (input_err != ESP_OK) {
        status.error = input_err == ESP_ERR_TIMEOUT
            ? PortStatus::Error::BusTimeout : PortStatus::Error::ReadInput;
        return status;
    }
    status.valid = true;
    status.error = PortStatus::Error::None;
    return status;
}

void Buzzer::attach(lv_obj_t *object)
{
    if (object && lv_obj_has_flag(object, LV_OBJ_FLAG_CLICKABLE)) {
        lv_obj_add_event_cb(object, touchEvent, LV_EVENT_PRESSED, this);
    }
}

void Buzzer::attachToTree(lv_obj_t *root)
{
    if (!root) return;
    attach(root);
    const uint32_t count = lv_obj_get_child_cnt(root);
    for (uint32_t i = 0; i < count; ++i) {
        attachToTree(lv_obj_get_child(root, i));
    }
}

void Buzzer::toneTask(void *context)
{
    auto *self = static_cast<Buzzer *>(context);
    int64_t off_due_us = 0;
    for (;;) {
        TickType_t wait = portMAX_DELAY;
        if (off_due_us) {
            const int64_t wait_us = off_due_us - esp_timer_get_time();
            wait = wait_us <= 0 ? 0 :
                std::max<TickType_t>(1, pdMS_TO_TICKS((wait_us + 999) / 1000));
        }
        uint32_t duration_ms = 0;
        const bool tone = xQueueReceive(self->tone_requests_, &duration_ms, wait) == pdTRUE;
        const int64_t now = esp_timer_get_time();
        const bool write_output = tone || (off_due_us && now >= off_due_us);
        if (write_output) {
            const esp_err_t err = self->writeRegister(kOutputPort1, tone ? kBuzzerMask : 0);
            const int64_t written_us = esp_timer_get_time();
            if (err == ESP_OK) {
                self->output_latch_.store(tone ? kBuzzerMask : 0, std::memory_order_relaxed);
                off_due_us = tone ? written_us + int64_t(duration_ms) * 1000 : 0;
            } else {
                ESP_LOGW(TAG, "PCA9555 buzzer write failed: %s", esp_err_to_name(err));
                off_due_us = written_us + 20000;
            }
        }
    }
}

void Buzzer::touchEvent(lv_event_t *event)
{
    static_cast<Buzzer *>(lv_event_get_user_data(event))->keyTone();
}
