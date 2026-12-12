#pragma once

#include <stdint.h>
#include <string.h>

struct LegacyTelemetry {
  uint8_t action;
  float batteryVoltage;
  int16_t current;
  int16_t fetTemperature;
  int16_t motorTemperature;
  int16_t speed;
  uint8_t buttonId;
  uint8_t buttonState;
  int8_t buttonRssi;
};

inline void encodeLegacyTelemetry(const LegacyTelemetry& telemetry, uint8_t (&data)[51]) {
  memset(data, 0, sizeof(data));
  data[0] = telemetry.action;
  memcpy(data + 4, &telemetry.batteryVoltage, sizeof(telemetry.batteryVoltage));
  const int16_t values[] = {telemetry.current, telemetry.fetTemperature,
                            telemetry.motorTemperature, telemetry.speed};
  for (unsigned int i = 0; i < 4; ++i) {
    uint16_t value = static_cast<uint16_t>(values[i]);
    data[36 + i * 2] = static_cast<uint8_t>(value);
    data[37 + i * 2] = static_cast<uint8_t>(value >> 8);
  }
  data[46] = 1;
  data[48] = telemetry.buttonId;
  data[49] = telemetry.buttonState;
  data[50] = static_cast<uint8_t>(telemetry.buttonRssi);
}
