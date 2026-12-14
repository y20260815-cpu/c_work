#ifndef RELAY_H
#define RELAY_H

#include <stdint.h>
#include <Arduino.h>

#include "../../inc/typedef.h"
#include "../pca9555_driver/Pca9555Driver.h"
#include "I2C.h"
#include "esp_err.h"

/**
 * Relay Controller using PCA9555 GPIO Expander
 *
 * Port Configuration:
 * - P00~P09 (Pin 0-9): Input (used by button class)
 * - P10~P15 (Pin 10-15): Output (relay control)
 *
 * H/W 극성:
 * - IOO_0 (Pin 10): 비프(내장 Buzzer)  → Active HIGH (1=ON,  0=OFF) ← Buzzer 클래스 직접 제어
 * - IOO_1 (Pin 11): RELAY2             → Active LOW  (0=ON,  1=OFF)
 * - IOO_2 (Pin 12): RELAY3             → Active LOW  (0=ON,  1=OFF)
 * - IOO_3 (Pin 13): RELAY4             → Active HIGH (1=ON,  0=OFF)  ← motorBrake
 * - IOO_4 (Pin 14): ODRELAY            → Active LOW  (0=ON,  1=OFF)
 * - IOO_5 (Pin 15): EX-Buzzer          → Active LOW  (0=ON,  1=OFF)
 */
class Relay {
 public:
  // Relay channel definitions (IOO_N index 순)
  enum RelayChannel {
    RELAY_RESERVED    = 0,   // IOO_0 Pin 10: 비프(내장 Buzzer) Active HIGH → Buzzer 클래스 전용
    RELAY_LEFT_SIGNAL = 1,   // IOO_1 Pin 11: RELAY2   Active LOW
    RELAY_RIGHT_SIGNAL= 2,   // IOO_2 Pin 12: RELAY3   Active LOW
    RELAY_MOTOR_BRAKE = 3,   // IOO_3 Pin 13: RELAY4   Active HIGH ← motorBrake
    RELAY_LIGHT       = 4,   // IOO_4 Pin 14: ODRELAY  Active LOW
    RELAY_HORN        = 5,   // IOO_5 Pin 15: EX-Buzzer Active LOW
    RELAY_CHANNEL_COUNT = 6
  };

  // Constructor/Destructor
  Relay();
  ~Relay();

  // Initialize relay controller with existing PCA9555 driver
  esp_err_t begin(Pca9555Driver* pca9555);

  // Initialize relay controller with I2C parameters
  esp_err_t begin(I2C* i2c, uint8_t device_addr = 0x21);

  // Individual relay control
  esp_err_t setRelay(RelayChannel channel, bool state);
  bool getRelay(RelayChannel channel);

  // Multiple relay control
  esp_err_t setRelays(uint8_t mask);  // 6-bit mask for all relays
  uint8_t getRelays();

  // Update relays from IO_SIGNAL structure
  esp_err_t updateFromIoSignal(const IO_SIGNAL& ioSignal);

  // Turn all relays off
  esp_err_t allOff();

  // Status check
  bool isInitialized() const { return initialized_; }

  // 100ms 주기로 호출 (TaskManager 100ms loop에서 호출 권장)
  void ADC_Read();
  uint16_t adc_raw1 = 0;
  uint16_t adc_raw2 = 0;
  uint16_t adc_raw3 = 0;
  bool adc_samples_valid = false;
  float adc_value1 = 0; // PAN1(GPIO36)
  float adc_value2 = 0; // PAN2(GPIO39)
  float adc_value3 = 0; // PAN3(GPIO34)
  float adc_value4 = 0; // PAN4(GPIO35)

 private:
  Pca9555Driver* pca9555_;
  bool initialized_;
  bool owns_driver_;     // true if this class created the PCA9555 driver
  uint8_t relay_state_;  // Current state of all 6 relays (bit 0-5)

  // Pin number mapping (relay channel to PCA9555 pin)
  static const uint8_t RELAY_PIN_BASE = 10;

  // Convert relay channel to pin number
  uint8_t channelToPin(RelayChannel channel) const {
    return RELAY_PIN_BASE + static_cast<uint8_t>(channel);
  }

  // Internal update to hardware
  esp_err_t updateHardware();
};

#endif  // RELAY_H
