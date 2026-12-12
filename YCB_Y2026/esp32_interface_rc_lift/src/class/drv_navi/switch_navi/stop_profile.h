#pragma once
#include <stdint.h>

namespace StopProfile {
constexpr float throttle(float input, bool cruise) {
  return input > 0.0f ? input : (cruise ? 1.0f : 0.0f);
}

constexpr float remaining(float phase) {
  return 1.0f - phase * phase * (3.0f - 2.0f * phase);
}

constexpr float floorOutput(float start, float value) {
  return value < (start < 0.005f ? start : 0.005f)
      ? (start < 0.005f ? start : 0.005f) : value;
}

constexpr float outputAt(float start, uint32_t elapsedMs, uint32_t durationMs) {
  return elapsedMs >= durationMs ? 0.0f :
      floorOutput(start, start * remaining((float)elapsedMs / (float)durationMs));
}
}
