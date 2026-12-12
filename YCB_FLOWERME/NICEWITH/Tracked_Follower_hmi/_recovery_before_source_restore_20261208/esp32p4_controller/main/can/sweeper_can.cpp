/*
 * sweeper_can.cpp
 * ─────────────────────────────────────────────────────────────
 *  CAN (TWAI) 통신 — SweeperCan 구현
 * ─────────────────────────────────────────────────────────────
 */

#include "sweeper_can.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "SweeperCan";

/* ═══════════════════════════════════════════════════════════
 *  SweeperCan::init()
 * ═══════════════════════════════════════════════════════════ */
bool SweeperCan::init(int tx_gpio, int rx_gpio, int /*baud_kbps*/,
                      bool suppress_tx_test_mode)
{
    m_current = {};
    m_tx_suppressed = suppress_tx_test_mode;
    if (m_tx_suppressed) {
        m_ready = true;
        ESP_LOGI(TAG, "CAN TX suppressed for disconnected test mode");
        return true;
    }

    twai_general_config_t gc = {
        .mode           = TWAI_MODE_NORMAL,
        .tx_io          = (gpio_num_t)tx_gpio,
        .rx_io          = (gpio_num_t)rx_gpio,
        .clkout_io      = TWAI_IO_UNUSED,
        .bus_off_io     = TWAI_IO_UNUSED,
        .tx_queue_len   = 10,
        .rx_queue_len   = 10,
        .alerts_enabled = TWAI_ALERT_NONE,
        .clkout_divider = 0,
        .intr_flags     = ESP_INTR_FLAG_LEVEL1,
    };
    twai_timing_config_t tc = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t fc = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&gc, &tc, &fc) != ESP_OK) {
        ESP_LOGE(TAG, "driver_install failed — check GPIO wiring");
        m_ready = false;
        return false;
    }
    if (twai_start() != ESP_OK) {
        ESP_LOGE(TAG, "twai_start failed");
        m_ready = false;
        return false;
    }

    m_ready = true;
    ESP_LOGI(TAG, "500 kbps ready (GPIO%d TX / GPIO%d RX, NORMAL ACK)",
             tx_gpio, rx_gpio);
    return true;
}

/* ═══════════════════════════════════════════════════════════
 *  SweeperCan::sendDrive()
 *  ID 0x701, DLC=8
 *  [L_H][L_L][accel][battery][R_H][R_L][toggle][button]
 * ═══════════════════════════════════════════════════════════ */
bool SweeperCan::sendDrive(int16_t L, int16_t R, bool enable, bool emergency,
                           uint8_t acceleration_raw, uint8_t deceleration_raw,
                           unsigned lift_keys)
{
    if (!m_ready || m_tx_suppressed) return false;

    if (!enable) L = R = 0;
    if (L > 1000) L = 1000;
    if (L < -1000) L = -1000;
    if (R > 1000) R = 1000;
    if (R < -1000) R = -1000;

    twai_message_t m = {};
    m.identifier       = kIdDrive;
    m.extd             = 0;     /* 표준 프레임 11-bit */
    m.data_length_code = 8;
    m.data[0] = (uint8_t)((L >> 8) & 0xFF);
    m.data[1] = (uint8_t)(L        & 0xFF);
    /* Full-scale S-curve duration in 100 ms units; match STM32 bounds. */
    m.data[2] = acceleration_raw < 10 ? 10 : acceleration_raw > 200 ? 200 : acceleration_raw;
    m.data[3] = 3;     /* battery setting retained from AS format */
    if (DriveTiming::valid(acceleration_raw, 0x80u | deceleration_raw)) {
        m.data[2] = acceleration_raw;
        m.data[3] = 0x80u | deceleration_raw;
    }
    m.data[4] = (uint8_t)((R >> 8) & 0xFF);
    m.data[5] = (uint8_t)(R        & 0xFF);
    m.data[6] = LiftControl::encode(lift_keys, emergency);
    /* STM32 MY_BUTTON.emergency is byte7 bit7. */
    m.data[7] = emergency ? 0x80 : 0x00;

    esp_err_t err = twai_transmit(&m, pdMS_TO_TICKS(5));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "sendDrive TX error: 0x%X", err);
    }
    return err == ESP_OK;
}

/* ═══════════════════════════════════════════════════════════
 *  Status receive
 * ═══════════════════════════════════════════════════════════ */
SweeperCan::Status SweeperCan::pollStatus()
{
    Status newest;
    if (!m_ready || m_tx_suppressed) return newest;

    twai_message_t message = {};
    while (twai_receive(&message, 0) == ESP_OK) {
        if (!message.extd && !message.rtr && message.identifier == 0x5B9u) {
            m_current.receive(message.data, message.data_length_code, esp_timer_get_time());
            continue;
        }
        if (!message.extd && !message.rtr &&
            message.identifier == kIdStatus && message.data_length_code == 8) {
            const uint16_t encoded_m1 =
                ((uint16_t)message.data[0] << 4) |
                ((uint16_t)message.data[1] >> 4);
            const uint16_t encoded_m2 =
                ((uint16_t)(message.data[1] & 0x0F) << 8) |
                (uint16_t)message.data[2];
            newest.motor1_rpm = (int16_t)(
                ((int32_t)encoded_m1 * 7200L) / 4095L - 3600L);
            newest.motor2_rpm = (int16_t)(
                ((int32_t)encoded_m2 * 7200L) / 4095L - 3600L);
            if (newest.motor1_rpm >= -3 && newest.motor1_rpm <= 3)
                newest.motor1_rpm = 0;
            if (newest.motor2_rpm >= -3 && newest.motor2_rpm <= 3)
                newest.motor2_rpm = 0;
            newest.battery_decivolts =
                ((uint16_t)message.data[4] << 2) |
                ((uint16_t)message.data[5] >> 6);
            /* STM32 0x5B8 byte 3 is current in whole amperes. */
            newest.current_deciamps = (uint16_t)message.data[3] * 10u;
            newest.current_received_us = esp_timer_get_time();
            newest.brake_applied = (message.data[7] & 0x08u) != 0;
            newest.emergency = (message.data[7] & 0x04u) != 0;
            newest.valid = true;
        }
    }
    if (newest.valid && m_current.fresh(esp_timer_get_time())) {
        newest.current_deciamps = m_current.value;
        newest.current_received_us = m_current.received_us;
    }
    return newest;
}

SweeperCan::Diagnostics SweeperCan::diagnostics() const
{
    Diagnostics result;
    if (!m_ready || m_tx_suppressed) return result;
    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK) return result;
    result.state = (int)status.state;
    result.tx_queue = status.msgs_to_tx;
    result.rx_queue = status.msgs_to_rx;
    result.tx_errors = status.tx_error_counter;
    result.rx_errors = status.rx_error_counter;
    result.tx_failed = status.tx_failed_count;
    result.bus_errors = status.bus_error_count;
    result.valid = true;
    return result;
}
