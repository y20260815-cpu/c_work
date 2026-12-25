#include "InputManager.hpp"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "soc/adc_channel.h"
#include "freertos/task.h"

namespace {
constexpr const char *kTag = "InputManager";
constexpr gpio_num_t kLeftTurnGpio = GPIO_NUM_3;
constexpr gpio_num_t kRightTurnGpio = GPIO_NUM_4;
constexpr gpio_num_t kEncoderZGpio = GPIO_NUM_5;
constexpr TickType_t kInputPeriod = pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1;
constexpr int64_t kGpioPeriodUs = 10000;
constexpr int64_t kAdsConversionUs = 9000;
constexpr int64_t kAdsChannelPeriodUs = 20000;
constexpr uint16_t kAdsPgaFsrMv = 4096;
}

InputManager &InputManager::instance()
{
    static InputManager manager;
    return manager;
}

bool InputManager::start()
{
    if (task_) return true;
    const gpio_config_t input_config = {
        .pin_bit_mask = (1ULL << kLeftTurnGpio) | (1ULL << kRightTurnGpio) |
                        (1ULL << kEncoderZGpio),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&input_config) != ESP_OK) return false;

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    esp_err_t adc_err = adc_oneshot_new_unit(&unit_cfg, &adc1_);
    if (adc_err == ESP_OK) {
        const adc_oneshot_chan_cfg_t channel_cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        adc_err = adc_oneshot_config_channel(adc1_,
            static_cast<adc_channel_t>(ADC1_GPIO20_CHANNEL), &channel_cfg);
    }
    if (adc_err != ESP_OK && adc1_) {
        adc_oneshot_del_unit(adc1_);
        adc1_ = nullptr;
    }
    if (adc_err != ESP_OK)
        ESP_LOGE(kTag, "GPIO20 ADC unavailable: %s", esp_err_to_name(adc_err));

    portENTER_CRITICAL(&lock_);
    snapshot_.pca = Buzzer::instance().initialPortStatus();
    snapshot_.adc = Buzzer::instance().initialAdcStatus();
    snapshot_.adc20_valid = adc_err == ESP_OK;
    snapshot_.adc20_raw = -1;
    snapshot_.direction_keys = snapshot_.pca.valid
        ? static_cast<uint8_t>(snapshot_.pca.inputs & 0x03u) : 0u;
    snapshot_.pca_sequence = 1;
    snapshot_.adc_sequence = 1;
    portEXIT_CRITICAL(&lock_);
    if (xTaskCreate(taskEntry, "input_manager", 4096, this, 6, &task_) != pdPASS) {
        task_ = nullptr;
        if (adc1_) {
            adc_oneshot_del_unit(adc1_);
            adc1_ = nullptr;
        }
        return false;
    }
    return true;
}

InputManager::Snapshot InputManager::read() const
{
    Snapshot result;
    portENTER_CRITICAL(&lock_);
    result = snapshot_;
    portEXIT_CRITICAL(&lock_);
    return result;
}

void InputManager::publishTouchDirection(uint8_t direction_keys)
{
    const int64_t sample_us = esp_timer_get_time();
    portENTER_CRITICAL(&lock_);
    direction_keys &= 0x0f;
    if (snapshot_.touch_direction_keys != direction_keys) {
        snapshot_.touch_direction_keys = direction_keys;
        ++snapshot_.touch_sequence;
    }
    snapshot_.touch_sample_us = sample_us;
    portEXIT_CRITICAL(&lock_);
}

void InputManager::publishTouchAux(uint8_t lift_keys, bool cruise)
{
    const int64_t sample_us = esp_timer_get_time();
    portENTER_CRITICAL(&lock_);
    lift_keys &= 0x03;
    if (snapshot_.touch_lift_keys != lift_keys || snapshot_.touch_cruise != cruise) {
        snapshot_.touch_lift_keys = lift_keys;
        snapshot_.touch_cruise = cruise;
        ++snapshot_.touch_sequence;
    }
    snapshot_.touch_sample_us = sample_us;
    portEXIT_CRITICAL(&lock_);
}

void InputManager::taskEntry(void *context)
{
    static_cast<InputManager *>(context)->run();
}

void InputManager::run()
{
    auto &buzzer = Buzzer::instance();
    Buzzer::PortStatus pca_state = buzzer.initialPortStatus();
    Buzzer::AdcStatus adc_state = buzzer.initialAdcStatus();
    uint32_t pca_sequence = 1;
    uint32_t adc_sequence = 1;
    uint8_t adc_channel = 0;
    bool conversion_pending = false;
    int64_t conversion_due_us = 0;
    int64_t next_ads_start_us = 0;
    const bool ads_available = buzzer.adcReady();
    int64_t next_gpio_sample_us = 0;
    int64_t next_adc20_sample_us = 0;
    int64_t last_slow_log_us = 0;
    TickType_t wake_tick = xTaskGetTickCount();

    for (;;) {
        const int64_t loop_start_us = esp_timer_get_time();
        const int64_t now = esp_timer_get_time();
        if (now >= next_gpio_sample_us) {
            next_gpio_sample_us = now + kGpioPeriodUs;
            const int64_t pca_start_us = esp_timer_get_time();
            const Buzzer::PortStatus sampled = buzzer.readPortStatus();
            const int64_t pca_duration_us = esp_timer_get_time() - pca_start_us;
            if (pca_duration_us >= 3000 && now - last_slow_log_us >= 1000000) {
                ESP_LOGW(kTag, "PCA9555 read took %lld ms",
                         static_cast<long long>(pca_duration_us / 1000));
                last_slow_log_us = now;
            }
            if (sampled.valid != pca_state.valid || sampled.inputs != pca_state.inputs ||
                sampled.outputs != pca_state.outputs || sampled.error != pca_state.error ||
                sampled.address_acks != pca_state.address_acks) {
                pca_state = sampled;
                ++pca_sequence;
            }
        }

        if (adc1_ && now >= next_adc20_sample_us) {
            next_adc20_sample_us = now + kGpioPeriodUs;
            int raw = -1;
            const esp_err_t err = adc_oneshot_read(adc1_,
                static_cast<adc_channel_t>(ADC1_GPIO20_CHANNEL), &raw);
            portENTER_CRITICAL(&lock_);
            snapshot_.adc20_valid = err == ESP_OK;
            snapshot_.adc20_raw = err == ESP_OK ? raw : -1;
            portEXIT_CRITICAL(&lock_);
        }

        if (conversion_pending && now >= conversion_due_us) {
            int16_t raw = 0;
            const int64_t adc_start_us = esp_timer_get_time();
            const esp_err_t err = buzzer.readAdcConversion(raw);
            const int64_t adc_duration_us = esp_timer_get_time() - adc_start_us;
            if (adc_duration_us >= 3000 && now - last_slow_log_us >= 1000000) {
                ESP_LOGW(kTag, "ADS1115 conversion read took %lld ms",
                         static_cast<long long>(adc_duration_us / 1000));
                last_slow_log_us = now;
            }
            const bool old_valid = adc_state.valid;
            const auto old_error = adc_state.error;
            const int16_t old_raw = adc_state.raw[adc_channel];
            if (err == ESP_OK) {
                adc_state.raw[adc_channel] = raw;
                adc_state.millivolts[adc_channel] =
                    static_cast<float>(raw) * static_cast<float>(kAdsPgaFsrMv) / 32768.0f;
            }
            adc_state.valid = err == ESP_OK;
            adc_state.error = adc_state.valid ? Buzzer::AdcStatus::Error::None :
                err == ESP_ERR_TIMEOUT ? Buzzer::AdcStatus::Error::BusTimeout :
                                         Buzzer::AdcStatus::Error::ConversionRead;
            if (old_valid != adc_state.valid || old_error != adc_state.error ||
                old_raw != adc_state.raw[adc_channel]) ++adc_sequence;
            adc_channel = (adc_channel + 1) & 0x03;
            conversion_pending = false;
        }
        if (ads_available && now >= next_ads_start_us && !conversion_pending) {
            if (buzzer.beginAdcConversion(adc_channel) == ESP_OK) {
                conversion_pending = true;
                conversion_due_us = esp_timer_get_time() + kAdsConversionUs;
                next_ads_start_us = esp_timer_get_time() + kAdsChannelPeriodUs;
            } else {
                const bool changed = adc_state.valid ||
                    adc_state.error != Buzzer::AdcStatus::Error::ConfigWrite;
                adc_state.valid = false;
                adc_state.error = Buzzer::AdcStatus::Error::ConfigWrite;
                if (changed) ++adc_sequence;
                next_ads_start_us = now + 100000;
            }
        }

        uint8_t directions = pca_state.valid
            ? static_cast<uint8_t>(pca_state.inputs & 0x03u) : 0u;
        if (gpio_get_level(kLeftTurnGpio)) directions |= 0x04u;
        if (gpio_get_level(kRightTurnGpio)) directions |= 0x08u;
        const bool gpio5_high = gpio_get_level(kEncoderZGpio) != 0;

        portENTER_CRITICAL(&lock_);
        snapshot_.pca = pca_state;
        snapshot_.adc = adc_state;
        snapshot_.pca_sequence = pca_sequence;
        snapshot_.adc_sequence = adc_sequence;
        snapshot_.direction_keys = directions;
        snapshot_.gpio5_high = gpio5_high;
        portEXIT_CRITICAL(&lock_);
        const int64_t loop_duration_us = esp_timer_get_time() - loop_start_us;
        if (loop_duration_us >= 6000 &&
            loop_start_us - last_slow_log_us >= 1000000) {
            ESP_LOGW(kTag, "input cycle took %lld ms",
                     static_cast<long long>(loop_duration_us / 1000));
            last_slow_log_us = loop_start_us;
        }
        vTaskDelayUntil(&wake_tick, kInputPeriod);
    }
}
