/*
 * sweeper_can.h
 * ─────────────────────────────────────────────────────────────
 *  CAN (TWAI) 통신 캡슐화 — SweeperCan 클래스 선언
 *  SN65HVD230 transceiver / compatible drive ID 0x701
 *
 *  CAN 프레임 설계
 *    ID 0x701 : compatible drive command (DLC=8)
 *      [0-1] int16_t left command, Big-Endian
 *      [2] brake delay in 5 ms units, [3] 0 = retain model voltage
 *      [4-5] int16_t right command, Big-Endian
 *      [6] bit3 = lift up, bit4 = lift down (mutually exclusive); bit5 = either direction active
 *      [7] button/status (bit7 = emergency stop)
 *
 *  속도 매핑
 *    +1000 = 전진 100%   0 = 정지   -1000 = 후진 100%
 * ─────────────────────────────────────────────────────────────
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "current_telemetry.h"
#include "drive_timing.h"
#include "lift_control.h"

class SweeperCan {
public:
    struct Status {
        uint16_t battery_decivolts = 0;
        uint16_t current_deciamps = 0;
        uint64_t current_received_us = 0;
        int16_t motor1_rpm = 0;
        int16_t motor2_rpm = 0;
        bool brake_applied = false; // STM32 relay command, not a physical sensor
        bool emergency = false;
        bool valid = false;
    };

    struct Diagnostics {
        int state = -1;
        uint32_t tx_queue = 0;
        uint32_t rx_queue = 0;
        uint32_t tx_errors = 0;
        uint32_t rx_errors = 0;
        uint32_t tx_failed = 0;
        uint32_t bus_errors = 0;
        bool valid = false;
    };

    SweeperCan() = default;
    ~SweeperCan() = default;

    /**
     * @brief TWAI 드라이버 초기화 및 시작
     * @param tx_gpio  CAN TX GPIO 번호
     * @param rx_gpio  CAN RX GPIO 번호
     * @param baud_kbps 속도 (현재 500 kbps 고정)
     * @return true: 성공 / false: 실패 (배선 확인)
     */
    bool init(int tx_gpio, int rx_gpio, int baud_kbps = 500,
              bool suppress_tx_test_mode = false);

    /**
     * @brief Drive command (ID 0x701, STM32 2026ydriver format)
     * @param L      좌측 모터 속도 (-1000 ~ +1000)
     * @param R      우측 모터 속도 (-1000 ~ +1000)
     * @param enable true: 구동 활성화 / false: 정지
     * @param brake_delay_ms electromagnetic-brake delay, 100..1000 ms
     * @param lift_keys held contacts: 1=up, 2=down, 0/3=off (independent of wheel enable)
     */
    bool sendDrive(int16_t L, int16_t R, bool enable,
                   bool emergency = false, float brake_delay_ms = 300.0f,
                   unsigned lift_keys = 0);

    /** Receive and decode the newest STM32 status frame (ID 0x5B8). */
    Status pollStatus();

    /** Snapshot the legacy TWAI driver's live error counters. */
    Diagnostics diagnostics() const;

    void pauseForUpdate(bool emergency, float brake_delay_ms);
    bool resumeAfterUpdate();
    bool updatePaused() const { return m_update_paused; }

    /** @return 초기화 성공 여부 */
    bool isReady() const { return m_ready; }

private:
    CurrentTelemetry m_current;
    bool m_ready = false;
    bool m_tx_suppressed = false;
    bool m_update_paused = false;
    uint8_t m_last_lift_command = 0;
    int64_t m_last_lift_conflict_log_us = 0;

    static constexpr uint32_t kIdDrive = 0x701u;
    static constexpr uint32_t kIdStatus = 0x5B8u;
};
