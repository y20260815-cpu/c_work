#pragma once

// Centralized message struct definitions shared across the project

#include <stdint.h>

#include "typedef.h"

// Remote -> Controller simple button message
typedef struct __attribute__((packed)) RfButtonMessage {
  uint8_t buttonId;
  uint8_t buttonState;
  int8_t tx_rssi;
} RfButtonMessage;

// Vehicle telemetry message (from vehicle to controller)
typedef struct __attribute__((packed)) {
  VEHICLE_STATUS msg_vehicleStatus;
  RfButtonMessage msg_button;  // embedded button message for convenience
} vehicle_message;

// Vehicle settings structure (shared)
typedef struct __attribute__((packed)) VehicleSettings {
  uint16_t batteryVoltage;  // 배터리 전압 (48V = 4800)
  uint16_t limitCurrent;    // 최대허용 전류
  int16_t limitMotorTemp;   // 최대허용 모터 온도
  int16_t limitFetTemp;     // 최대 허용 FET 온도
  uint16_t lowBattery;      // 배터리 Low Voltage 알람
  uint8_t barityIm;
  uint8_t motor1Polarity;
  uint8_t motor2Polarity;
  uint16_t throttleOffset;
  uint16_t throttleInflec;
  uint8_t forward;
  uint8_t backward;
  uint8_t accel;
  uint8_t decel;
  uint16_t brakeDelay;
  uint8_t brakeRate;
  uint32_t timestamp;
} VehicleSettings;

// ESP-NOW settings message (contains full VehicleSettings)
typedef struct settings_message {
  uint8_t messageType;  // 0: request, 1: response, 2: update
  VehicleSettings settings;
  uint32_t checksum;
} settings_message;
