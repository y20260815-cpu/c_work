#include "relay.h"

#include <string.h>
#include "../../inc/extern.h"


static const char* TAG = "Relay";
static Relay _gRelay;
Relay* pRelay = &_gRelay;

// Convert logical relay state (true=ON, false=OFF) to physical pin level.
// IOO_0 is Active HIGH, IOO_1..IOO_5 are Active LOW.
static inline bool relayLogicalToPinLevel(uint8_t channel, bool logicalOn) {
  // Active HIGH channels: RELAY_RESERVED(0), RELAY_MOTOR_BRAKE(3)
  if (channel == Relay::RELAY_RESERVED || channel == Relay::RELAY_MOTOR_BRAKE) {
    return logicalOn;
  }
  return !logicalOn;
}

Relay::Relay() : pca9555_(nullptr), initialized_(false), owns_driver_(false), relay_state_(0x00) {}

Relay::~Relay() {
  if (owns_driver_ && pca9555_) {
    delete pca9555_;
    pca9555_ = nullptr;
  }
}

esp_err_t Relay::begin(Pca9555Driver* pca9555) {
  if (!pca9555) {
    printf("%s: PCA9555 driver pointer is null\n", TAG);
    return ESP_ERR_INVALID_ARG;
  }

  if (!pca9555->isInitialized()) {
    printf("%s: PCA9555 driver is not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }

  pca9555_ = pca9555;
  owns_driver_ = false;

  // Configure pins 10-15 as outputs (relay control)
  // Pins 0-9 are already configured as inputs by button class
  for (int i = 0; i < RELAY_CHANNEL_COUNT; i++) {
    esp_err_t err = pca9555_->setPinMode(RELAY_PIN_BASE + i, false);  // false = output
    if (err != ESP_OK) {
      printf("%s: Failed to set pin %d as output: %d\n", TAG, RELAY_PIN_BASE + i, err);
      return err;
    }
  }

  // Set initialized flag before calling updateHardware
  initialized_ = true;

  // Initialize all relays to OFF state
  relay_state_ = 0x00;
  esp_err_t err = updateHardware();
  if (err != ESP_OK) {
    printf("%s: Failed to initialize relay state: %d\n", TAG, err);
    initialized_ = false;  // Reset flag on failure
    return err;
  }

  printf("%s: Initialized successfully (pins 10-15 configured as outputs)\n", TAG);
  return ESP_OK;
}

esp_err_t Relay::begin(I2C* i2c, uint8_t device_addr) {
  if (!i2c) {
    printf("%s: I2C pointer is null\n", TAG);
    return ESP_ERR_INVALID_ARG;
  }

  // Create new PCA9555 driver instance
  pca9555_ = new Pca9555Driver(device_addr);
  if (!pca9555_) {
    printf("%s: Failed to create PCA9555 driver\n", TAG);
    return ESP_ERR_NO_MEM;
  }

  owns_driver_ = true;

  // Initialize PCA9555
  esp_err_t err = pca9555_->begin(i2c, device_addr);
  if (err != ESP_OK) {
    printf("%s: Failed to initialize PCA9555: %d\n", TAG, err);
    delete pca9555_;
    pca9555_ = nullptr;
    owns_driver_ = false;
    return err;
  }

  // Configure relay pins
  return begin(pca9555_);
}

esp_err_t Relay::setRelay(RelayChannel channel, bool state) {
  if (!initialized_) { return ESP_ERR_INVALID_STATE; }
  if (channel >= RELAY_CHANNEL_COUNT) { return ESP_ERR_INVALID_ARG;}

  // Update relay state
  if (state) {
    relay_state_ |= (1 << channel);
  } else {
    relay_state_ &= ~(1 << channel);
  }

  // Write to hardware
  uint8_t pin = channelToPin(channel);
  const bool pinLevel = relayLogicalToPinLevel(static_cast<uint8_t>(channel), state);
  return pca9555_->writePin(pin, pinLevel);
}

bool Relay::getRelay(RelayChannel channel) {
  if (channel >= RELAY_CHANNEL_COUNT) {
    return false;
  }

  return (relay_state_ & (1 << channel)) != 0;
}

esp_err_t Relay::setRelays(uint8_t mask) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  // Only use lower 6 bits
  relay_state_ = mask & 0x3F;

  return updateHardware();
}

uint8_t Relay::getRelays() { return relay_state_; }

esp_err_t Relay::updateFromIoSignal(const IO_SIGNAL& ioSignal) {
  // printf("(1)Updating relays from IO_SIGNAL: L:%d R:%d H:%d Lt:%d MB:%d\n", ioSignal.leftSignal,
  //        ioSignal.rightSignal, ioSignal.hornSignal, ioSignal.lightSignal, ioSignal.motorBrake);

  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }
  // Build relay state from IO_SIGNAL structure
  uint8_t new_state = 0;

  // Pin 10 (RELAY_RESERVED)은 Buzzer 클래스가 사용하므로 여기서 제어하지 않음
  if (ioSignal.leftSignal)  new_state |= (1 << RELAY_LEFT_SIGNAL);
  if (ioSignal.rightSignal) new_state |= (1 << RELAY_RIGHT_SIGNAL);
  if (ioSignal.hornSignal)   new_state |= (1 << RELAY_HORN);
  if (ioSignal.lightSignal) new_state |= (1 << RELAY_LIGHT);
  if (ioSignal.motorBrake)   new_state |= (1 << RELAY_MOTOR_BRAKE);

  // Only update if state changed
  if (new_state != relay_state_) {
    relay_state_ = new_state;
    return updateHardware();
  }

  return ESP_OK;
}

esp_err_t Relay::allOff() {
  relay_state_ = 0x00;
  return updateHardware();
}

//----Adc read-----
void Relay::ADC_Read() {
  // 멀티 샘플링: 8회 읽어 평균 → 순간 노이즈 제거
  const int SAMPLES = 8;
  long sum1 = 0, sum2 = 0, sum3 = 0;
  for (int i = 0; i < SAMPLES; i++) {
    adc_raw1 = analogRead(PAN1_PIN);
    adc_raw2 = analogRead(PAN2_PIN);
    adc_raw3 = analogRead(PAN3_PIN);
    sum1 += adc_raw1;
    sum2 += adc_raw2;
    sum3 += adc_raw3;
  }
  adc_samples_valid = true;
  float raw1 = (sum1 / SAMPLES) / 4095.0f;
  float raw2 = (sum2 / SAMPLES) / 4095.0f;
  float raw3 = (sum3 / SAMPLES) / 4095.0f;

  // 지수 이동 평균(EMA) 필터: alpha 작을수록 더 부드러움 (0.1~0.3 권장)
  const float alpha = 0.2f;
  adc_value1 = (adc_value1 == 0.0f) ? raw1 : (alpha * raw1 + (1.0f - alpha) * adc_value1);
  adc_value2 = (adc_value2 == 0.0f) ? raw2 : (alpha * raw2 + (1.0f - alpha) * adc_value2);
  adc_value3 = (adc_value3 == 0.0f) ? raw3 : (alpha * raw3 + (1.0f - alpha) * adc_value3);

  adc_value4 = 0.0f;  // GPIO35 ADC 읽기 비활성화 (Obstacle PPM과 충돌 방지)
  // printf("ADC Readings - PAN1: %.2f, PAN2: %.2f, PAN3: %.2f, PAN4: %.2f\n", adc_value1, adc_value2, adc_value3, adc_value4);
}

esp_err_t Relay::updateHardware() {
  if (!initialized_ || !pca9555_) {
    return ESP_ERR_INVALID_STATE;
  }

  // Write each relay state to corresponding pin
  esp_err_t result = ESP_OK;
  for (int i = 0; i < RELAY_CHANNEL_COUNT; i++) {
    bool logicalOn = (relay_state_ & (1 << i)) != 0;
    bool pinLevel = relayLogicalToPinLevel(static_cast<uint8_t>(i), logicalOn);
    uint8_t pin = RELAY_PIN_BASE + i;
    // printf("Writing relay %d (pin %d) logicalOn: %d pinLevel: %d\n", i, pin, logicalOn, pinLevel);
    esp_err_t err = pca9555_->writePin(pin, pinLevel);
    if (err != ESP_OK) {
      printf("%s: Failed to write relay %d (pin %d): %d\n", TAG, i, pin, err);
      result = err;
    }
  }

  return result;
}
