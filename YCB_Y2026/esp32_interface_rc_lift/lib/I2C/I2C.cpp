#include "I2C.h"

#include <stdio.h>

#include <cstring>

I2C::I2C(i2c_port_t port)
    : port_(port),
      sda_pin_(GPIO_NUM_NC),
      scl_pin_(GPIO_NUM_NC),
      freq_hz_(100000),
      initialized_(false) {}

I2C::I2C(i2c_port_t port, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz)
    : port_(port), sda_pin_(sda_pin), scl_pin_(scl_pin), freq_hz_(freq_hz), initialized_(false) {
  // Auto-initialize in constructor
  begin(sda_pin, scl_pin, freq_hz);
}

I2C::~I2C() { end(); }

esp_err_t I2C::begin(gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz, bool sda_pullup,
                     bool scl_pullup) {
  if (initialized_) {
    ESP_LOGW(TAG, "I2C port %d already initialized", port_);
    return ESP_OK;
  }

  sda_pin_ = sda_pin;
  scl_pin_ = scl_pin;
  freq_hz_ = freq_hz;

  // Configure I2C parameters
  i2c_config_t conf = {};
  conf.mode = I2C_MODE_MASTER;
  conf.sda_io_num = sda_pin_;
  conf.scl_io_num = scl_pin_;
  conf.sda_pullup_en = sda_pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  conf.scl_pullup_en = scl_pullup ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE;
  conf.master.clk_speed = freq_hz_;
  conf.clk_flags = 0;

  esp_err_t ret = i2c_param_config(port_, &conf);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "i2c_param_config failed: %s", esp_err_to_name(ret));
    return ret;
  }

  ret = i2c_driver_install(port_, conf.mode, 0, 0, 0);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "i2c_driver_install failed: %s", esp_err_to_name(ret));
    return ret;
  }

  initialized_ = true;
  ESP_LOGI(TAG, "I2C initialized on port %d: SDA=%d, SCL=%d, freq=%lu Hz", port_, sda_pin_,
           scl_pin_, freq_hz_);

  return ESP_OK;
}

void I2C::end() {
  if (initialized_) {
    i2c_driver_delete(port_);
    initialized_ = false;
    ESP_LOGI(TAG, "I2C port %d de-initialized", port_);
  }
}

int I2C::scanDevices(bool print_results, uint8_t* devices, int max_devices) {
  if (!initialized_) {
    ESP_LOGE(TAG, "I2C not initialized");
    return -1;
  }

  if (print_results) {
    printf("Scanning I2C bus (port %d, SDA=%d, SCL=%d):\n", port_, sda_pin_, scl_pin_);
  }

  int found_count = 0;
  for (int addr = 1; addr < 127; addr++) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_stop(cmd);

    esp_err_t ret = i2c_master_cmd_begin(port_, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);

    if (ret == ESP_OK) {
      if (print_results) {
        printf("  Found device at 0x%02X\n", addr);
      }
      if (devices && found_count < max_devices) {
        devices[found_count] = addr;
      }
      found_count++;
    }
  }

  if (print_results) {
    if (found_count == 0) {
      printf("  No I2C devices found\n");
    } else {
      printf("  Total: %d device(s) found\n", found_count);
    }
  }

  return found_count;
}

bool I2C::probeDevice(uint8_t device_addr) {
  if (!initialized_) {
    return false;
  }

  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (device_addr << 1) | I2C_MASTER_WRITE, true);
  i2c_master_stop(cmd);

  esp_err_t ret = i2c_master_cmd_begin(port_, cmd, pdMS_TO_TICKS(100));
  i2c_cmd_link_delete(cmd);

  return (ret == ESP_OK);
}

esp_err_t I2C::readRegister(uint8_t device_addr, uint8_t reg_addr, uint8_t* data,
                            uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  // Use command link approach instead of i2c_master_write_read_device
  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (device_addr << 1) | I2C_MASTER_WRITE, true);
  i2c_master_write_byte(cmd, reg_addr, true);
  i2c_master_start(cmd);  // Repeated start
  i2c_master_write_byte(cmd, (device_addr << 1) | I2C_MASTER_READ, true);
  i2c_master_read_byte(cmd, data, I2C_MASTER_NACK);
  i2c_master_stop(cmd);

  esp_err_t ret = i2c_master_cmd_begin(port_, cmd, pdMS_TO_TICKS(timeout_ms));
  i2c_cmd_link_delete(cmd);

  return ret;
}

esp_err_t I2C::readRegisters(uint8_t device_addr, uint8_t reg_addr, uint8_t* data, size_t len,
                             uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  return i2c_master_write_read_device(port_, device_addr, &reg_addr, 1, data, len,
                                      pdMS_TO_TICKS(timeout_ms));
}

esp_err_t I2C::writeRegister(uint8_t device_addr, uint8_t reg_addr, uint8_t data,
                             uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  uint8_t write_buf[2] = {reg_addr, data};
  return i2c_master_write_to_device(port_, device_addr, write_buf, 2, pdMS_TO_TICKS(timeout_ms));
}

esp_err_t I2C::writeRegisters(uint8_t device_addr, uint8_t reg_addr, const uint8_t* data,
                              size_t len, uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  // Create buffer with register address + data
  uint8_t* write_buf = (uint8_t*)malloc(len + 1);
  if (!write_buf) {
    return ESP_ERR_NO_MEM;
  }

  write_buf[0] = reg_addr;
  memcpy(write_buf + 1, data, len);

  esp_err_t ret =
      i2c_master_write_to_device(port_, device_addr, write_buf, len + 1, pdMS_TO_TICKS(timeout_ms));
  free(write_buf);
  return ret;
}

esp_err_t I2C::readBytes(uint8_t device_addr, uint8_t* data, size_t len, uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  i2c_cmd_handle_t cmd = i2c_cmd_link_create();
  i2c_master_start(cmd);
  i2c_master_write_byte(cmd, (device_addr << 1) | I2C_MASTER_READ, true);

  if (len > 1) {
    i2c_master_read(cmd, data, len - 1, I2C_MASTER_ACK);
  }
  i2c_master_read_byte(cmd, data + len - 1, I2C_MASTER_NACK);
  i2c_master_stop(cmd);

  esp_err_t ret = i2c_master_cmd_begin(port_, cmd, pdMS_TO_TICKS(timeout_ms));
  i2c_cmd_link_delete(cmd);

  return ret;
}

esp_err_t I2C::writeBytes(uint8_t device_addr, const uint8_t* data, size_t len,
                          uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  return i2c_master_write_to_device(port_, device_addr, data, len, pdMS_TO_TICKS(timeout_ms));
}

esp_err_t I2C::writeReadBytes(uint8_t device_addr, const uint8_t* write_data, size_t write_len,
                              uint8_t* read_data, size_t read_len, uint32_t timeout_ms) {
  if (!initialized_) {
    return ESP_ERR_INVALID_STATE;
  }

  return i2c_master_write_read_device(port_, device_addr, write_data, write_len, read_data,
                                      read_len, pdMS_TO_TICKS(timeout_ms));
}

void I2C::dumpRegisters(uint8_t device_addr, uint8_t start_reg, uint8_t end_reg) {
  if (!initialized_) {
    ESP_LOGE(TAG, "I2C not initialized");
    return;
  }

  printf("Register dump for device 0x%02X (0x%02X - 0x%02X):\n", device_addr, start_reg, end_reg);

  for (uint16_t reg = start_reg; reg <= end_reg; reg++) {
    if ((reg % 16) == 0) {
      printf("\n%04X: ", reg);
    }

    uint8_t reg_addr = (uint8_t)reg;
    uint8_t value = 0;
    esp_err_t ret = readRegister(device_addr, reg_addr, &value, 50);

    if (ret == ESP_OK) {
      printf("%02X ", value);
    } else {
      printf("-- ");
    }
  }
  printf("\n--- End of dump ---\n");
}
