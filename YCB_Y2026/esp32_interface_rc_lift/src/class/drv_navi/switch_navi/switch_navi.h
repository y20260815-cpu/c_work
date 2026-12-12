// clang-format off
#pragma once
#include <Arduino.h>
#include "../../../inc/typedef.h"
#include "../joy_navi/joy_navi.h"

/**
 * @class SwitchNavi
 * @brief 스위치(버튼) 입력으로 전진/후진/좌우회전 주행 액션 결정
 *
 * BUTTON_STATE(ff / rr / left / right 비트) 조합 → VEHICLE_ACTION 매핑,
 * 스로틀 볼륨 값 적용 → JoystickMotorControl 반환
 *
 * 조이스틱 없이 물리적 방향 스위치만으로 차량을 조종할 때 사용.
 * 버튼 조합 규칙:
 *   ff + left              → TURN_LEFT_FF  (전진 좌회전)
 *   ff + right             → TURN_RIGHT_FF (전진 우회전)
 *   rr + left              → TURN_LEFT_RR  (후진 좌회전)
 *   rr + right             → TURN_RIGHT_RR (후진 우회전)
 *   ff only                → JENJIN        (직진)
 *   rr only                → HUJIN         (후진)
 *   left/right 단독         → STOP  (스핀 없음)
 *   none / invalid combo   → STOP
 *
 * 속도 규칙:
 *   STOP       : leftMotor = rightMotor = 0 (무조건)
 *   스로틀 입력이 있으면 스로틀 우선, 없으면 크루즈 사용
 *   좌/우회전  : L=R=spd, 별도 차동 없음 (방향은 CAN toggle)
 */
class SwitchNavi {
public:
  SwitchNavi() {}

  /**
   * 버튼 비트 조합 → VEHICLE_ACTION 결정
   * @param bs   gVehicleStatus.button_status
   * @return     해당 VEHICLE_ACTION
   */
  VEHICLE_ACTION resolveAction(const BUTTON_STATE& bs);

  /**
   * 버튼 액션 + 스로틀 볼륨 → JoystickMotorControl 반환
   * 좌우 모터는 동일 속도, 방향 전환은 CAN toggle 비트로 제어.
   * @param bs        gVehicleStatus.button_status
   * @param vol1      adc_value1 (0~1)
   * @param vol2      adc_value2 (0~1)
   * @param vol_limit adc_value3 속도 제한 (0~1)
   */
  JoystickMotorControl calculate(const BUTTON_STATE& bs,
                                  float vol1, float vol2, float vol_limit);

  // 비상정지 등 Ramp를 거치지 않아야 하는 상황에서 내부 상태도 즉시 정지
  void forceStop();

private:
  float          _out             = 0.0f;          // 현재 출력 속도 (Jerk Ramp 상태)
  float          _rate            = 0.0f;          // 현재 출력 변화율 (/s)
  uint32_t       _lastMs          = 0;             // 직전 호출 시각
  bool           _stopping        = false;
  float          _stopStartOut    = 0.0f;
  uint32_t       _stopStartMs     = 0;
  uint32_t       _stopDurationMs  = 0;
  int8_t         _lastFnrDir      = 0;             // 마지막 FNR 방향: +1=전진, -1=후진, 0=중립
  VEHICLE_ACTION _lastMovingAction = ACTION_STOP;  // 마지막 비-정지 액션 (감속 중 방향 유지용)
};

extern SwitchNavi gSwitchNavi;
