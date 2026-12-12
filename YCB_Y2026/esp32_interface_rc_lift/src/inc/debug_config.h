#pragma once

// ─── CAN 디버그 로그 ─────────────────────────────────────────────────────────
// 아래 줄의 주석을 해제하면 espCan.cpp 의 모든 CAN 디버그 메시지가 출력됩니다.
// 평상시에는 주석 처리 상태로 두고, CAN 디버깅 시에만 해제 후 재빌드하세요.
// #define CAN_DEBUG_LOG

// IMU 이동 실측용 시리얼 로그 (시험 후 주석 처리)
#define MOTION_DIAGNOSTICS

#ifdef CAN_DEBUG_LOG
  #define CAN_LOG(fmt, ...)  printf(fmt, ##__VA_ARGS__)
#else
  #define CAN_LOG(fmt, ...)  ((void)0)
#endif
