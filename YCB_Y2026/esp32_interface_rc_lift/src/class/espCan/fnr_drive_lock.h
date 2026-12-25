#pragma once

#include <stdint.h>

namespace FnrDriveLock {
struct State {
  uint32_t idleStartMs;
  bool timing;
  bool locked;

  constexpr State(uint32_t start = 0, bool active = false, bool isLocked = false)
      : idleStartMs(start), timing(active), locked(isLocked) {}
};

constexpr bool validMinutes(uint8_t minutes) {
  return minutes <= 120 && minutes % 10 == 0;
}

constexpr State update(State state, uint32_t now, uint8_t minutes,
                       bool directionSelected, bool commandZero) {
  return !directionSelected ? State()
      : state.locked ? state
      : minutes == 0 ? State()
      : !commandZero ? State()
      : !state.timing ? State(now, true)
      : (uint32_t)(now - state.idleStartMs) >= (uint32_t)minutes * 60000UL
          ? State(state.idleStartMs, true, true)
          : state;
}
}
