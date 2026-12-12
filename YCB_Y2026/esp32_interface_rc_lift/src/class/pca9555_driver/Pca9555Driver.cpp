#include "Pca9555Driver.h"

#include <stdio.h>

#include "../../inc/extern.h"

static I2C _gPca9555I2C;  // 전역 I2C 인스턴스 (null 없음, 절대 해제 안 함)

Pca9555Driver::Pca9555Driver(uint8_t device_addr)
    : initialized_(false),
      i2c_initialized_by_this_(false),
      device_addr_(device_addr),
      i2c_port_(I2C_NUM_0) {}

Pca9555Driver::~Pca9555Driver() {
  end();
  // i2c_는 전역 인스턴스를 가리키므로 delete 하지 않음
}

esp_err_t Pca9555Driver::begin(i2c_port_t i2c_port, gpio_num_t sda_pin, gpio_num_t scl_pin,
                               uint32_t freq_hz) {
  printf("%s:PCA9555 initialized.....\r\n", TAG);

  if (initialized_) {
    printf("PCA9555 already initialized\n");
    return ESP_OK;
  }

  i2c_port_ = i2c_port;
  // store pins/freq for potential retry task
  sda_pin_ = sda_pin;
  scl_pin_ = scl_pin;
  freq_hz_ = freq_hz;

  esp_err_t ret = ESP_OK;
  // 전역 I2C 인스턴스 사용 (new/delete 불필요)
  i2c_ = &_gPca9555I2C;
  i2c_initialized_by_this_ = false;

  ret = i2c_->begin(sda_pin, scl_pin, freq_hz, true, true);
  if (ret != ESP_OK) {
    printf("%s: I2C initialization failed: %s\n", TAG, esp_err_to_name(ret));
    i2c_ = nullptr;
    return ret;
  }

  // Try reading a known register several times with short delay between attempts
  const int max_attempts = 3;
  uint8_t test_value;
  for (int attempt = 1; attempt <= max_attempts; ++attempt) {
    ret = readRegister(INPUT_PORT_0, &test_value);
    if (ret == ESP_OK) {
      initialized_ = true;
      break;
    }
    printf("%s: PCA9555 communication test attempt %d failed: %s\n", TAG, attempt,
           esp_err_to_name(ret));
    vTaskDelay(pdMS_TO_TICKS(100 * attempt));  // backoff
  }

  if (!initialized_) {
    printf("%s: PCA9555 init failed after %d attempts, scheduling periodic retry\n", TAG,
           max_attempts);
    // clean up driver; retry task will re-create when attempting again
    if (i2c_initialized_by_this_ && i2c_) {
      delete i2c_;
      i2c_ = nullptr;
      i2c_initialized_by_this_ = false;
    }
    // create a retry task if not already running
    if (!retryTaskHandle_) {
      auto retryTask = [](void* arg) {
        Pca9555Driver* self = static_cast<Pca9555Driver*>(arg);
        const TickType_t waitTicks = pdMS_TO_TICKS(5000);
        while (!self->initialized_) {
          vTaskDelay(waitTicks);
          printf("%s: Retry task attempting PCA9555 init...\n", Pca9555Driver::TAG);
          // attempt begin again using stored pins/freq
          esp_err_t r =
              self->begin(self->i2c_port_, self->sda_pin_, self->scl_pin_, self->freq_hz_);
          if (r == ESP_OK)
            break;
        }
        // delete this task
        self->retryTaskHandle_ = nullptr;
        vTaskDelete(NULL);
      };
      xTaskCreatePinnedToCore(retryTask, "pca9555_retry", 4096, this, 1, &retryTaskHandle_, 1);
    }
    return ESP_ERR_TIMEOUT;
  }
  // printf("%s: PCA9555 initialized at address 0x%02X\n", TAG, device_addr_);
  return ESP_OK;
}

esp_err_t Pca9555Driver::begin(I2C* i2c, uint8_t device_addr) {
  printf("%s: PCA9555 initialized with shared I2C.....\\r\\n", TAG);

  if (initialized_) {
    printf("PCA9555 already initialized\\n");
    return ESP_OK;
  }

  device_addr_ = device_addr;
  i2c_ = i2c;
  i2c_initialized_by_this_ = false;  // Using external I2C instance

  if (!i2c_ || !i2c_->isInitialized()) {
    printf("%s: Invalid or uninitialized I2C instance\\n", TAG);
    return ESP_ERR_INVALID_ARG;
  }

  i2c_port_ = i2c_->getPort();

  // Try reading a known register to verify device communication
  const int max_attempts = 3;
  uint8_t test_value;
  esp_err_t ret;
  for (int attempt = 1; attempt <= max_attempts; ++attempt) {
    ret = readRegister(INPUT_PORT_0, &test_value);
    if (ret == ESP_OK) {
      initialized_ = true;
      printf("%s: PCA9555 initialized at address 0x%02X\\n", TAG, device_addr_);
      return ESP_OK;
    }
    printf("%s: PCA9555 communication test attempt %d failed: %s\\n", TAG, attempt,
           esp_err_to_name(ret));
    vTaskDelay(pdMS_TO_TICKS(100 * attempt));
  }

  printf("%s: PCA9555 init failed after %d attempts, will retry in background\\n", TAG,
         max_attempts);

  // Create retry task even when using shared I2C
  if (!retryTaskHandle_) {
    auto retryTask = [](void* arg) {
      Pca9555Driver* self = static_cast<Pca9555Driver*>(arg);
      const TickType_t waitTicks = pdMS_TO_TICKS(5000);
      while (!self->initialized_) {
        vTaskDelay(waitTicks);
        printf("%s: Retry task attempting PCA9555 init at 0x%02X...\\n", Pca9555Driver::TAG,
               self->device_addr_);

        // Try reading register with existing I2C instance
        uint8_t test_val;
        esp_err_t r = self->readRegister(INPUT_PORT_0, &test_val);
        if (r == ESP_OK) {
          self->initialized_ = true;
          printf("%s: PCA9555 successfully initialized at 0x%02X\\n", Pca9555Driver::TAG,
                 self->device_addr_);
          break;
        }
      }
      // delete this task
      self->retryTaskHandle_ = nullptr;
      vTaskDelete(NULL);
    };
    xTaskCreatePinnedToCore(retryTask, "pca9555_retry", 4096, this, 1, &retryTaskHandle_, 1);
  }

  return ESP_ERR_TIMEOUT;
}

void Pca9555Driver::end() {
  // i2c_는 전역 인스턴스 - 해제하지 않음
  initialized_ = false;
}

esp_err_t Pca9555Driver::configurePort(uint8_t port, uint8_t config) {
  if (!initialized_) {
    printf("%s: PCA9555 not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }

  if (port > 1) {
    printf("%s: Invalid port number: %d\n", TAG, port);
    return ESP_ERR_INVALID_ARG;
  }
  uint8_t reg = (port == 0) ? CONFIG_PORT_0 : CONFIG_PORT_1;
  // printf("%s: Configuring reg %d with config 0x%02X\n", TAG, reg, (unsigned int)config);
  return writeRegister(reg, config);
}

esp_err_t Pca9555Driver::configurePorts(uint16_t config) {
  esp_err_t ret = configurePort(0, config & 0xFF);
  if (ret != ESP_OK)
    return ret;

  return configurePort(1, (config >> 8) & 0xFF);
}

esp_err_t Pca9555Driver::readPort(uint8_t port, uint8_t* value) {
  if (!initialized_) {
    printf("%s: PCA9555 not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }

  if (port > 1) {
    printf("%s: Invalid port number: %d\n", TAG, port);
    return ESP_ERR_INVALID_ARG;
  }

  uint8_t reg = (port == 0) ? INPUT_PORT_0 : INPUT_PORT_1;
  return readRegister(reg, value);
}

esp_err_t Pca9555Driver::readPorts(uint16_t* value) {
  uint8_t port0, port1;

  esp_err_t ret = readPort(0, &port0);
  if (ret != ESP_OK)
    return ret;

  ret = readPort(1, &port1);
  if (ret != ESP_OK)
    return ret;

  *value = port0 | (port1 << 8);
  // printf("%s: Read ports value: 0x%04X\n", TAG, (unsigned int)(*value));
  return ESP_OK;
}

uint16_t Pca9555Driver::readPortsValue() {
  uint16_t value;
  esp_err_t ret = readPorts(&value);
  if (ret != ESP_OK) {
    printf("%s: Failed to read ports: %s\n", TAG, esp_err_to_name(ret));
    return 0xFFFF;  // 에러 시 모든 비트 1
  }
  // printf("%s: Read ports value: 0x%04X\n", TAG, (unsigned int)value);
  return value;
}

esp_err_t Pca9555Driver::writePort(uint8_t port, uint8_t value) {
  if (!initialized_) {
    printf("%s: PCA9555 not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }

  if (port > 1) {
    printf("%s: Invalid port number: %d\n", TAG, port);
    return ESP_ERR_INVALID_ARG;
  }

  uint8_t reg = (port == 0) ? OUTPUT_PORT_0 : OUTPUT_PORT_1;
  return writeRegister(reg, value);
}

esp_err_t Pca9555Driver::writePorts(uint16_t value) {
  esp_err_t ret = writePort(0, value & 0xFF);
  if (ret != ESP_OK)
    return ret;

  return writePort(1, (value >> 8) & 0xFF);
}

esp_err_t Pca9555Driver::setPinMode(uint8_t pin, bool is_input) {
  if (pin >= 16) {
    printf("%s: Invalid pin number: %d\n", TAG, pin);
    return ESP_ERR_INVALID_ARG;
  }

  uint8_t port = pin / 8;
  uint8_t bit = pin % 8;
  uint8_t reg = (port == 0) ? CONFIG_PORT_0 : CONFIG_PORT_1;

  // 현재 설정 읽기
  uint8_t config;
  esp_err_t ret = readRegister(reg, &config);
  if (ret != ESP_OK)
    return ret;

  // 비트 수정
  if (is_input) {
    config |= (1 << bit);
  } else {
    config &= ~(1 << bit);
  }

  return writeRegister(reg, config);
}

bool Pca9555Driver::readPin(uint8_t pin) {
  if (pin >= 16) {
    printf("%s: Invalid pin number: %d\n", TAG, pin);
    return false;
  }

  uint8_t port = pin / 8;
  uint8_t bit = pin % 8;

  uint8_t value;
  esp_err_t ret = readPort(port, &value);
  if (ret != ESP_OK) {
    return false;
  }

  return (value & (1 << bit)) != 0;
}

esp_err_t Pca9555Driver::writePin(uint8_t pin, bool value) {
  if (pin >= 16) {
    printf("%s: Invalid pin number: %d\n", TAG, pin);
    return ESP_ERR_INVALID_ARG;
  }

  uint8_t port = pin / 8;
  uint8_t bit = pin % 8;
  uint8_t reg = (port == 0) ? OUTPUT_PORT_0 : OUTPUT_PORT_1;

  // 현재 출력 읽기
  uint8_t current;
  esp_err_t ret = readRegister(reg, &current);
  if (ret != ESP_OK)
    return ret;

  // 비트 수정
  if (value) {
    current |= (1 << bit);
  } else {
    current &= ~(1 << bit);
  }

  return writeRegister(reg, current);
}

esp_err_t Pca9555Driver::setPolarityInversion(uint8_t port, uint8_t mask) {
  if (!initialized_) {
    printf("%s: PCA9555 not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }

  if (port > 1) {
    printf("%s: Invalid port number: %d\n", TAG, port);
    return ESP_ERR_INVALID_ARG;
  }

  uint8_t reg = (port == 0) ? POLARITY_INV_0 : POLARITY_INV_1;
  return writeRegister(reg, mask);
}

esp_err_t Pca9555Driver::writeRegister(uint8_t reg, uint8_t value) {
  if (!i2c_) {
    // Fallback to direct ESP-IDF API if I2C class not available (e.g., when PiSugar initialized the
    // bus)
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device_addr_ << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(i2c_port_, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);

    if (ret != ESP_OK) {
      printf("%s: Write register 0x%02X failed: %s\n", TAG, reg, esp_err_to_name(ret));
    }
    return ret;
  }

  esp_err_t ret = i2c_->writeRegister(device_addr_, reg, value, 1000);
  if (ret != ESP_OK) {
    printf("%s: Write register 0x%02X failed: %s\n", TAG, reg, esp_err_to_name(ret));
  }
  return ret;
}

esp_err_t Pca9555Driver::readRegister(uint8_t reg, uint8_t* value) {
  if (!i2c_) {
    // Fallback to direct ESP-IDF API if I2C class not available (e.g., when PiSugar initialized the
    // bus) 레지스터 주소 쓰기
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device_addr_ << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(i2c_port_, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);

    if (ret != ESP_OK) {
      printf("%s: Write register address 0x%02X failed: %s\n", TAG, reg, esp_err_to_name(ret));
      return ret;
    }

    // 데이터 읽기
    cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (device_addr_ << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, value, I2C_MASTER_NACK);
    i2c_master_stop(cmd);

    ret = i2c_master_cmd_begin(i2c_port_, cmd, pdMS_TO_TICKS(1000));
    i2c_cmd_link_delete(cmd);

    if (ret != ESP_OK) {
      printf("%s: Read register 0x%02X failed: %s\n", TAG, reg, esp_err_to_name(ret));
    }
    return ret;
  }

  esp_err_t ret = i2c_->readRegister(device_addr_, reg, value, 1000);
  if (ret != ESP_OK) {
    printf("%s: Read register 0x%02X failed: %s\n", TAG, reg, esp_err_to_name(ret));
  }
  return ret;
}
