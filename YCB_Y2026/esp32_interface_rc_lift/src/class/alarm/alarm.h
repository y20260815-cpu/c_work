// clang-format off
#pragma once

#include <stdint.h>

class Buzzer;  // 전방 선언 (순환 include 방지)

// ─────────────────────────────────────────────────────────────────────────────
//  AlarmManager — 경보/알람 통합 관리자
//
//  담당 경보:
//    1. 기울기 경보  (피치 / 롤)  — sensorUpdate() 내 100ms마다
//    2. 저전압 경보               — sensorUpdate() 내 100ms마다
//    3. 장애물 경보               — sensorUpdate() 내 100ms마다
//    4. 하드웨어 경보 (FET온도/모터온도/과전류)
//                                — sensorUpdate() 내 100ms마다
//
//  부저 패턴:
//    피치 경보    → beepTimes(2)       롤 경보      → beepTimes(3)
//    저전압 경보  → beepTimes(1)       장애물 경보  → setDistanceBeep(dist)
//    하드웨어 경보 → beepPeriod(300)   (빠른 연속 비프)
//
//  ERR 표시:
//    gVehicleStatus.vehicleStatus.overheat_fault  → LCD 페이지3 "과열 ERR"
//    gVehicleStatus.vehicleStatus.lowVoltage_fault → LCD 페이지3 "저전압 ERR"
// ─────────────────────────────────────────────────────────────────────────────
class AlarmManager {
public:
    AlarmManager();

    // Buzzer 객체 연결 (main.cpp setup에서 호출)
    void init(Buzzer* buzzer);

    // ── 통합 센서 업데이트 (TaskManager 100ms 루프에서 호출) ──
    // MPU6050 읽기 → 기울기 경보
    // Obstacle 읽기 → 장애물 경보
    // 배터리 전압   → 저전압 경보
    void sensorUpdate();

    // ── 상태 조회 (menu_driver 오버레이용) ────────────────────
    bool isVoltAlarm() const { return _voltAlarmActive; }

    // ── 개별 경보 (내부 / mpu6050에서 직접 호출) ──────────────
    // 기울기: mpu6050::updateTiltWarningAndVelocity()에서 1초마다 호출
    void checkTilt(float abs_pitch, float abs_roll);

private:
    void checkVoltage(float volt_now);
    void checkObstacle(float distance);
    void checkHardware();              // FET온도 / 모터온도 / 과전류
    void _updateBuzzer();              // 우선순위별 beepOn/beepOff 호출

    Buzzer*  _buzzer;            // 부저 제어 객체
    uint8_t  _lastTilt;          // 이전 tilt 레벨 (변화 시만 beep)
    uint32_t _tiltHoldStartMs;   // 기울기 임계 초과 지속 시작 시각 (ms, 0=미초과)
    bool     _voltAlarmActive;   // 저전압 경보 발령 중 플래그
    uint32_t _voltLowStartMs;    // SOC 기준 이하 지속 시작 시각 (ms, 0=조건 안될시)
    uint32_t _voltRecoverStartMs; // 경보 발령 후 기준 초과 복귀 시작 시각 (ms, 0=대기 없음)
    bool     _obstAlarmActive;   // 장애물 경보 발령 중 플래그
    bool     _hwAlarmActive;     // 하드웨어(온도/전류) 경보 발령 중 플래그
    bool     _reverseBuzzerActive;
    uint16_t _obstBeepPeriod;    // 장애물 거리→주기 캐시 (ms)
};

// 전역 인스턴스 (alarm.cpp에서 정의)
extern AlarmManager gAlarmMan;
