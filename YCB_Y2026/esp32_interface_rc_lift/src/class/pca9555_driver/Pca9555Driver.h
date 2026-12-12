#ifndef PCA9555_DRIVER_H
#define PCA9555_DRIVER_H

#include <stdint.h>

#include "I2C.h"
#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"

/**
 * PCA9555 I2C GPIO Expander Driver
 * 16-bit I/O expander with I2C interface
 */
class Pca9555Driver {
 public:
  // PCA9555 레지스터 주소
  enum Register {
    INPUT_PORT_0 = 0x00,    // Input port 0 (P00-P07)
    INPUT_PORT_1 = 0x01,    // Input port 1 (P10-P17)
    OUTPUT_PORT_0 = 0x02,   // Output port 0
    OUTPUT_PORT_1 = 0x03,   // Output port 1
    POLARITY_INV_0 = 0x04,  // Polarity inversion port 0
    POLARITY_INV_1 = 0x05,  // Polarity inversion port 1
    CONFIG_PORT_0 = 0x06,   // Configuration port 0 (1=input, 0=output)
    CONFIG_PORT_1 = 0x07    // Configuration port 1
  };

  // 생성자/소멸자
  Pca9555Driver(uint8_t device_addr = 0x21);
  ~Pca9555Driver();

  // I2C 초기화
  esp_err_t begin(i2c_port_t i2c_port, gpio_num_t sda_pin, gpio_num_t scl_pin,
                  uint32_t freq_hz = 100000);
  esp_err_t begin(I2C* i2c, uint8_t device_addr = 0x21);
  void end();

  // 포트 설정
  esp_err_t configurePort(uint8_t port,
                          uint8_t config);    // port: 0 or 1, config: bit mask (1=input)
  esp_err_t configurePorts(uint16_t config);  // 16-bit config (1=input)

  // 입력 읽기
  esp_err_t readPort(uint8_t port, uint8_t* value);
  esp_err_t readPorts(uint16_t* value);
  uint16_t readPortsValue();  // 에러 시 0xFFFF 반환

  // 출력 쓰기
  esp_err_t writePort(uint8_t port, uint8_t value);
  esp_err_t writePorts(uint16_t value);

  // 개별 핀 제어
  esp_err_t setPinMode(uint8_t pin, bool is_input);  // pin: 0-15
  bool readPin(uint8_t pin);
  esp_err_t writePin(uint8_t pin, bool value);

  // 폴라리티 반전
  esp_err_t setPolarityInversion(uint8_t port, uint8_t mask);

  // 상태 확인
  bool isInitialized() const { return initialized_; }
  uint8_t getDeviceAddress() const { return device_addr_; }

 private:
  I2C* i2c_ = nullptr;
  bool initialized_;
  bool i2c_initialized_by_this_;
  uint8_t device_addr_;
  i2c_port_t i2c_port_;
  // stored pins/freq for retry
  gpio_num_t sda_pin_;
  gpio_num_t scl_pin_;
  uint32_t freq_hz_;
  // retry task handle to perform periodic re-init if init fails
  TaskHandle_t retryTaskHandle_ = nullptr;

  // I2C 통신
  esp_err_t writeRegister(uint8_t reg, uint8_t value);
  esp_err_t readRegister(uint8_t reg, uint8_t* value);

  // 로그 태그
  static constexpr const char* TAG = "Pca9555Driver";
};

#endif  // PCA9555_DRIVER_H
