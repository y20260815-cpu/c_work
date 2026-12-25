#pragma once

#include <stdint.h>

namespace SpeedDisplay {
enum Source : uint8_t {
  M1 = 0,
  M2 = 1,
  Average = 2
};

constexpr bool isValid(uint8_t source) {
  return source <= Average;
}

constexpr float magnitude(int16_t rpm) {
  return rpm < 0 ? -(float)rpm : (float)rpm;
}

constexpr float selectedRpm(int16_t rpm1, int16_t rpm2, uint8_t source) {
  return source == M2 ? magnitude(rpm2)
       : source == Average ? (magnitude(rpm1) + magnitude(rpm2)) * 0.5f
       : magnitude(rpm1);
}
}
