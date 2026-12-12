// clang-format off
#include "switch_navi.h"
#include "stop_profile.h"
#include "../../../inc/extern.h"
#include <math.h>

// ── 전역 인스턴스 ─────────────────────────────────────────────
SwitchNavi gSwitchNavi;

void SwitchNavi::forceStop() {
  _out = 0.0f;
  _rate = 0.0f;
  _stopping = false;
  _lastMs = millis();
  _lastMovingAction = ACTION_STOP;
}

// ─────────────────────────────────────────────────────────────
// resolveAction
//   버튼 비트 조합 → VEHICLE_ACTION
//
//   ff+left  → TURN_LEFT_FF    ff+right → TURN_RIGHT_FF
//   rr+left  → TURN_LEFT_RR    rr+right → TURN_RIGHT_RR
//   ff만     → JENJIN           rr만     → HUJIN
//   left/right 단독 → STOP (스핀 없음)
//   나머지   → STOP
// ─────────────────────────────────────────────────────────────
VEHICLE_ACTION SwitchNavi::resolveAction(const BUTTON_STATE& bs) {
  if      (bs.ff && bs.left  && !bs.right && !bs.rr) return ACTION_TURN_LEFT_FF;
  else if (bs.ff && bs.right && !bs.left  && !bs.rr) return ACTION_TURN_RIGHT_FF;
  else if (bs.rr && bs.left  && !bs.right && !bs.ff) return ACTION_TURN_LEFT_RR;
  else if (bs.rr && bs.right && !bs.left  && !bs.ff) return ACTION_TURN_RIGHT_RR;
  else if ( bs.ff && !bs.rr  && !bs.left  && !bs.right) return ACTION_JENJIN;
  else if ( bs.rr && !bs.ff  && !bs.left  && !bs.right) return ACTION_HUJIN;
  // left/right 단독은 스핀 없음 → 정지
  else return ACTION_STOP;
}

// ─────────────────────────────────────────────────────────────
// calculate
//   resolveAction 으로 액션 결정 후 스로틀/리밋 적용 규칙:
//   - STOP      : leftMotor = rightMotor = 0 (무조건)
//   - 스로틀 입력 우선, 입력이 없을 때만 크루즈 사용
//   - 좌/우회전 : 별도 PWM 차이 없음, L=R=spd (방향은 CAN toggle)
// ─────────────────────────────────────────────────────────────
JoystickMotorControl SwitchNavi::calculate(const BUTTON_STATE& bs, float vol1, float vol2, float vol_limit) {
  // ── 마지막 FNR 방향 갱신 ─────────────────────────────────────
  //if      (bs.ff && !bs.rr)  _lastFnrDir = +1;
  //else if (bs.rr && !bs.ff)  _lastFnrDir = -1;
  //else if (!bs.ff && !bs.rr && !bs.left && !bs.right) _lastFnrDir = 0;

  VEHICLE_ACTION action = resolveAction(bs);

  // ── 마지막 주행 방향 추적 (감속 중 방향 부호 유지용) ────────────
  if (action != ACTION_STOP) {
    _lastMovingAction = action;
  }

  // ── 주행 중 LEFT/RIGHT 단독 입력: 마지막 FNR 방향으로 회전 ──────
  // (전/후진 버튼을 먼저 누르고 이후 방향 버튼을 추가하는 패턴 대응)
    //   if (action == ACTION_STOP && _out > 0.05f && _lastFnrDir != 0) {
    //     if (bs.left && !bs.right) {
    //       action = (_lastFnrDir == +1) ? ACTION_TURN_LEFT_FF : ACTION_TURN_LEFT_RR;
    //     } else if (bs.right && !bs.left) {
    //       action = (_lastFnrDir == +1) ? ACTION_TURN_RIGHT_FF : ACTION_TURN_RIGHT_RR;
    //     }
    //   }

  // 타깃 속도 계산
  const float throttleInput = fmaxf(vol1, vol2);
  float throttle = StopProfile::throttle(throttleInput, bs.cruse);
  float targetSpd = fminf(throttle, vol_limit);
  if (action == ACTION_STOP) targetSpd = 0.0f;

  // ── Jerk Limited Ramp: 설정된 가속/감속 시간으로 S-curve 생성 ──
  uint32_t now = millis();
  float dt = (_lastMs == 0) ? 0.020f : (float)(now - _lastMs) * 0.001f;
  _lastMs = now;
  if (dt < 0.001f) dt = 0.001f;
  if (dt > 0.100f) dt = 0.100f;  // 일시 정지 후 한 번에 큰 폭으로 변하지 않도록 제한

  // ── Kick-start: 정지 상태에서 첫 구동 요청 시 최소 PWM으로 즉시 시작 ──
  // VCU CheckBrakeState: STOP_INPUT_PWM=0.10f (source_pwm>0.10 → EMB 해제)
  // source_pwm = CAN velocity/1000 (raw, 슬루레이트 적용 전) 기준 체크
  // 0.11(=110/1000) 는 최대 출력의 11% → threshold 확실히 초과, 급출발 위험 없음.
  const float KICK_MIN = 0.11f;
  if (_out == 0.0f && targetSpd > 0.0f) {
    _out = fminf(targetSpd, KICK_MIN);
    _rate = 0.0f;
  }

  if (targetSpd <= 0.0f && _out > 0.0f && !_stopping) {
    _stopping = true;
    _stopStartOut = _out;
    _stopStartMs = now;
    _stopDurationMs = (uint32_t)(fmaxf(gCfg.decelRate, 0.10f) * 1000.0f + 0.5f);
  } else if (targetSpd > 0.0f) {
    _stopping = false;
  }

  const float error = targetSpd - _out;
  if (_stopping) {
    const uint32_t elapsedMs = now - _stopStartMs;
    if (elapsedMs >= _stopDurationMs) {
      _out = 0.0f;
      _rate = 0.0f;
      _stopping = false;
    } else {
      const float phase = (float)elapsedMs / (float)_stopDurationMs;
      _out = StopProfile::outputAt(_stopStartOut, elapsedMs, _stopDurationMs);
      const float unboundedOut = _stopStartOut * StopProfile::remaining(phase);
      _rate = _out > unboundedOut ? 0.0f :
          -_stopStartOut * 6.0f * phase * (1.0f - phase)
          / ((float)_stopDurationMs * 0.001f);
    }
  } else if (fabsf(error) < 0.0002f && fabsf(_rate) < 0.005f) {
    _out = targetSpd;
    _rate = 0.0f;
  } else {
    // 설정 시간의 20%를 변화율 전환구간으로 사용한다.
    // maxRate=1.25/T, jerk=6.25/T² → 0↔100% 도달시간이 약 T가 된다.
    const bool accelerating = error >= 0.0f;
    float rampTime = accelerating ? gCfg.accelRate : gCfg.decelRate;
    if (rampTime < 0.10f) rampTime = 0.10f;
    const float maxRate = 1.25f / rampTime;
    const float jerk = 6.25f / (rampTime * rampTime);
    float desiredRate = fminf(maxRate, sqrtf(2.0f * jerk * fabsf(error)));
    if (error < 0.0f) desiredRate = -desiredRate;

    float rateDelta = desiredRate - _rate;
    const float maxRateDelta = jerk * dt;
    if (rateDelta >  maxRateDelta) rateDelta =  maxRateDelta;
    if (rateDelta < -maxRateDelta) rateDelta = -maxRateDelta;

    const float oldOut = _out;
    const float oldRate = _rate;
    _rate += rateDelta;
    _out += (oldRate + _rate) * 0.5f * dt;

    // 목표를 통과하면 정확히 목표값에서 정지시켜 오버슈트를 방지한다.
    if ((targetSpd - oldOut) * (targetSpd - _out) <= 0.0f) {
      _out = targetSpd;
      _rate = 0.0f;
    }
  }
  if (_out <= 0.0f) { _out = 0.0f; if (_rate < 0.0f) _rate = 0.0f; }
  if (_out >= 1.0f) { _out = 1.0f; if (_rate > 0.0f) _rate = 0.0f; }
  if (!_stopping && _out < 0.005f && targetSpd <= 0.0f) { _out = 0.0f; _rate = 0.0f; }

  float spd = _out;
  if (spd == 0.0f) _lastMovingAction = ACTION_STOP;

  // LCD 화살표 각도
  float sw_angle = 0.0f;
  switch (action) {
    case ACTION_JENJIN:        sw_angle =   0.0f; break;
    case ACTION_HUJIN:         sw_angle = 180.0f; break;
    case ACTION_TURN_LEFT_FF:  sw_angle = -45.0f; break;
    case ACTION_TURN_RIGHT_FF: sw_angle =  45.0f; break;
    case ACTION_TURN_LEFT_RR:  sw_angle =-135.0f; break;
    case ACTION_TURN_RIGHT_RR: sw_angle = 135.0f; break;
    default:                   sw_angle =   0.0f; break;
  }

  // ── 감속 중 방향 유지: ACTION_STOP이지만 _out>0 → 마지막 방향 유지 ──
  // → espCan.cpp 의 후진 부호 반전이 올바르게 적용되도록 함
  VEHICLE_ACTION reportedAction = action;
  if (action == ACTION_STOP && spd > 0.0f && _lastMovingAction != ACTION_STOP) {
    reportedAction = _lastMovingAction;
  }

  JoystickMotorControl ctrl;
  ctrl.action         = reportedAction;
  ctrl.leftMotor      = spd;
  ctrl.rightMotor     = spd;
  ctrl.angle_deg      = sw_angle;
  ctrl.isFullyStopped = (spd == 0.0f);

  return ctrl;
}
