// clang-format off
#pragma once
#include "../../../inc/typedef.h"

// ── 모터 제어 결과 구조체 ────────────────────────────────────
struct JoystickMotorControl {
  VEHICLE_ACTION action;
  float leftMotor;       // -1.0 ~ +1.0
  float rightMotor;      // -1.0 ~ +1.0
  float angle_deg;       // 0=전진, ±90=좌우, ±180=후진
  bool  isFullyStopped;
};
