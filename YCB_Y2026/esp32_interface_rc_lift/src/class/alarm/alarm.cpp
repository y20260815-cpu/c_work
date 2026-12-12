// clang-format off
#include "../../inc/extern.h"   // gCfg, gSystemFlag, gMainBatteryInfo, Buzzer* 등 (alarm.h 포함됨)

// -- 전역 인스턴스 -------------------------------------------------
AlarmManager gAlarmMan;

// -----------------------------------------------------------------
AlarmManager::AlarmManager()
    : _buzzer(nullptr), _lastTilt(0xFF), _voltAlarmActive(false),
      _obstAlarmActive(false), _hwAlarmActive(false), _reverseBuzzerActive(false), _obstBeepPeriod(800),
      _voltLowStartMs(0), _voltRecoverStartMs(0), _tiltHoldStartMs(0) {}

void AlarmManager::init(Buzzer* buzzer) {
    _buzzer = buzzer;
    printf("[AlarmManager] 초기화 완료\r\n");
}

// -----------------------------------------------------------------
//  _updateBuzzer() 우선순위에 따라 beepOn / beepOff
//  우선순위: tilt > hw > obstacle > voltage > reverse > none
//  각 check*() 함수 안에서 호출 후 beepLoop()가 다음 tick에서 실행
// -----------------------------------------------------------------
void AlarmManager::_updateBuzzer() {
    if (!_buzzer) return;

    if (gSystemFlag.tilt != 0) {
        // 기울기/롤 경보: 500ms 삐
        _buzzer->beepOn(500);
    } else if (_hwAlarmActive) {
        // 하드웨어(온도/과전류) 경보: 300ms 빠른 비프
        _buzzer->beepOn(300);
    } else if (_obstAlarmActive) {
        // 장애물 경보: 거리 가변 삐
        _buzzer->beepOn(_obstBeepPeriod);
    } else if (_voltAlarmActive) {
        // 저전압 경보: 2000ms 느린 비프
        _buzzer->beepOn(2000);
    } else if (_reverseBuzzerActive) {
        _buzzer->beepOn(1000);
    } else {
        // 모든 경보 해제
        _buzzer->beepOff();
    }
}

// -----------------------------------------------------------------
//  센서 상태 업데이트 -> TaskManager CAN 20ms 루프에서 호출
// -----------------------------------------------------------------
void AlarmManager::sensorUpdate() {
    if (pMPU6050) pMPU6050->update();
    checkTilt(fabsf(gSensorData.imu.pitch), fabsf(gSensorData.imu.roll));

    static float dist = -1.0f;
    if (pObstacle && pObstacle->hasNewFrame()) {
        dist = pObstacle->getDistance();
        pObstacle->clearNewFrame();
        gSensorData.obstacleDistance = dist;
    }
    checkObstacle(dist);

    checkVoltage(gMainBatteryInfo.v_display);
    checkHardware();

    const bool reverseBuzzer = gCfg.reverseBuzzerEnable &&
                               gVehicleStatus.button_status.rr &&
                               !gCfg.flag_button_state.drawing_setup;
    if (reverseBuzzer != _reverseBuzzerActive) {
        _reverseBuzzerActive = reverseBuzzer;
        _updateBuzzer();
    }

    // 기울기 경보: 좌우 LED 동시 깜빡임 (500ms 주기)
    {
        static uint32_t lastTiltLedMs = 0;
        if (gSystemFlag.tilt != 0 && pLED) {
            uint32_t now = millis();
            if (now - lastTiltLedMs >= 500) {
                lastTiltLedMs = now;
                pLED->blinkTimesRed(3, 100);
                pLED->blinkTimesGreen(3, 100);
            }
        } else {
            lastTiltLedMs = 0;
        }
    }
}

// -----------------------------------------------------------------
//  1. 기울기 경보
// -----------------------------------------------------------------
void AlarmManager::checkTilt(float abs_pitch, float abs_roll) {
    // 기울기 경보 OFF 설정 시 즉시 반환
    if (!gCfg.tiltAlarmEnable) {
        if (gSystemFlag.tilt != 0) {
            gSystemFlag.tilt = 0;
            _tiltHoldStartMs = 0;
            _lastTilt = 0;
            _updateBuzzer();
        }
        return;
    }

    // 진동 오경보 방지: 3초 연속 임계 초과 시에만 경보 발령
    const uint32_t tiltHoldDurMs = 3000;

    const bool overThresh = (abs_pitch >= gCfg.tiltAlarm) || (abs_roll >= gCfg.tiltAlarm);

    if (overThresh) {
        if (_tiltHoldStartMs == 0) {
            _tiltHoldStartMs = millis();
        }
        const uint32_t elapsed = millis() - _tiltHoldStartMs;
        if (elapsed < tiltHoldDurMs) {
            // 아직 지속 시간 미달 → 경보 유지만 (이미 발령 중이면 유지, 아니면 대기)
            return;
        }
        // 3초 이상 연속 초과 → 경보 레벨 확정
        uint8_t tiltLevel = 0;
        if      (abs_pitch >= gCfg.tiltAlarm) tiltLevel = 1;
        else if (abs_roll  >= gCfg.tiltAlarm) tiltLevel = 2;

        if (tiltLevel != gSystemFlag.tilt) {
            gSystemFlag.tilt = tiltLevel;
            printf("[Alarm] 기울기 경보 발령! 피치=%.1f(임계%.0f) 롤=%.1f(임계%.0f) -> tilt=%u (%.1fs 지속)\r\n",
                   abs_pitch, gCfg.tiltAlarm, abs_roll, gCfg.tiltAlarm, tiltLevel, elapsed / 1000.0f);
            _lastTilt = tiltLevel;
            _updateBuzzer();
        }
    } else {
        // 임계 이하 → 즉시 해제 + 타이머 리셋
        _tiltHoldStartMs = 0;
        if (gSystemFlag.tilt != 0) {
            gSystemFlag.tilt = 0;
            _lastTilt = 0;
            printf("[Alarm] 기울기 경보 해제. 피치=%.1f 롤=%.1f\r\n", abs_pitch, abs_roll);
            _updateBuzzer();
        }
    }
}

// -----------------------------------------------------------------
//  2. 저전압 경보
// -----------------------------------------------------------------
void AlarmManager::checkVoltage(float volt_now) {
    if (volt_now < 1.0f) return;   // 측정값 없음

    const float  warnSoc   = (gCfg.battWarnSoc > 0.0f)      ? gCfg.battWarnSoc      : 20.0f;
    const uint32_t warnDurMs = (uint32_t)((gCfg.battWarnDuration > 0.0f ?
                                            gCfg.battWarnDuration : 30.0f) * 1000.0f);

    const bool belowThresh = (gMainBatteryInfo.soc_percent <= warnSoc);
    // 경보 해제 지연: 기준 초과 후 10초 이상 유지해야 해제 (부하에 의한 순간 회복 무시)
    const uint32_t recoverDurMs = 10000;

    if (belowThresh) {
        // 기준 이하 → 회복 대기 타이머 취소
        _voltRecoverStartMs = 0;

        if (_voltLowStartMs == 0) {
            _voltLowStartMs = millis();
        }
        const uint32_t elapsed = millis() - _voltLowStartMs;
        if (elapsed >= warnDurMs && !_voltAlarmActive) {
            _voltAlarmActive = true;
            printf("[Alarm] low-volt! SOC=%.0f%%(thr=%.0f%%) %.1fV dur=%us\r\n",
                   gMainBatteryInfo.soc_percent, warnSoc, volt_now, elapsed / 1000);
            _updateBuzzer();
        }
    } else {
        // 기준 초과 → 활성화 타이머 리셋
        _voltLowStartMs = 0;

        if (_voltAlarmActive) {
            // 경보 발령 중: 10초 이상 기준 초과 유지 시에만 해제
            if (_voltRecoverStartMs == 0) {
                _voltRecoverStartMs = millis();
                printf("[Alarm] low-volt 회복 대기 중... %.1fV SOC=%.0f%%\r\n",
                       volt_now, gMainBatteryInfo.soc_percent);
            }
            const uint32_t recoverElapsed = millis() - _voltRecoverStartMs;
            if (recoverElapsed >= recoverDurMs) {
                _voltAlarmActive    = false;
                _voltRecoverStartMs = 0;
                printf("[Alarm] low-volt cleared. %.1fV SOC=%.0f%%\r\n",
                       volt_now, gMainBatteryInfo.soc_percent);
                _updateBuzzer();
            }
        } else {
            // 경보 미발령 상태에서 정상 복귀 → 회복 대기 타이머 정리
            _voltRecoverStartMs = 0;
        }
    }
}

// -----------------------------------------------------------------
//  3. 장애물 경보
// -----------------------------------------------------------------
void AlarmManager::checkObstacle(float distance) {
    const bool detected = (distance >= 0.0f && distance <= 1.2f);
    if (gSystemFlag.obstacle != detected) {
        gSystemFlag.obstacle = detected;
    }

    // 거리 -> 삐 주기 갱신
    if (detected) {
        if      (distance <= 0.3f) _obstBeepPeriod = 150;
        else if (distance <= 0.6f) _obstBeepPeriod = 300;
        else if (distance <= 0.9f) _obstBeepPeriod = 500;
        else                       _obstBeepPeriod = 900;
    }

    if (detected && !_obstAlarmActive) {
        _obstAlarmActive = true;
        printf("[Alarm] 장애물 경보! 거리=%.2fm\r\n", distance);
    } else if (!detected && _obstAlarmActive) {
        _obstAlarmActive = false;
        printf("[Alarm] 장애물 해제. 거리=%.2fm\r\n", distance);
    } else {
        // 경보 유지이면 거리만 변하는 경우 삐 업데이트
        if (_obstAlarmActive) _updateBuzzer();
        return;
    }
    _updateBuzzer();
}

// -----------------------------------------------------------------
//  4. 하드웨어 경보 - FET온도 / 모터온도 / 과전류
// -----------------------------------------------------------------
void AlarmManager::checkHardware() {
    VEHICLE_STATUS& vs = gVehicleStatus.vehicleStatus;

    const bool fetOver   = ((float)vs.fet_temperature   > gCfg.MaxFetTemp);
    const bool motorOver = ((float)vs.motor_temperature > gCfg.MaxMotorTemp);
    const bool currOver  = ((float)vs.main_current      > gCfg.MaxCurrent);
    const bool hwFault   = fetOver || motorOver || currOver;

    vs.overheat_fault = fetOver || motorOver;

    if (hwFault && !_hwAlarmActive) {
        _hwAlarmActive = true;
        printf("[Alarm] 하드웨어 경보! FET=%d(임계%.0f) 모터=%d(임계%.0f) 전류=%d(임계%.0f)\r\n",
               vs.fet_temperature, gCfg.MaxFetTemp,
               vs.motor_temperature, gCfg.MaxMotorTemp,
               vs.main_current, gCfg.MaxCurrent);
    } else if (!hwFault && _hwAlarmActive) {
        _hwAlarmActive = false;
        printf("[Alarm] 하드웨어 경보 해제.\r\n");
    } else {
        return;
    }
    _updateBuzzer();
}
