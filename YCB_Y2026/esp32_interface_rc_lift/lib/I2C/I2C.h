#ifndef I2C_H
#define I2C_H

#include <stdint.h>

#include "driver/i2c.h"
#include "esp_err.h"
#include "esp_log.h"

/**
 * @brief I2C Master Driver Class
 *
 * This class provides a convenient interface for I2C master operations
 * including device initialization, scanning, reading, and writing.
 */
class I2C {
 public:
  /**
   * @brief Constructor
   * @param port I2C port number (I2C_NUM_0 or I2C_NUM_1)
   */
  explicit I2C(i2c_port_t port = I2C_NUM_0);

  /**
   * @brief Constructor with auto-initialization
   * @param port I2C port number (I2C_NUM_0 or I2C_NUM_1)
   * @param sda_pin GPIO number for SDA line
   * @param scl_pin GPIO number for SCL line
   * @param freq_hz I2C clock frequency in Hz (default: 100kHz)
   */
  I2C(i2c_port_t port, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz = 100000);

  /**
   * @brief Destructor - automatically calls end()
   */
  ~I2C();

  /**
   * @brief Initialize I2C master
   * @param sda_pin GPIO number for SDA line
   * @param scl_pin GPIO number for SCL line
   * @param freq_hz I2C clock frequency in Hz (default: 100kHz)
   * @param sda_pullup Enable internal pullup for SDA (default: true)
   * @param scl_pullup Enable internal pullup for SCL (default: true)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t begin(gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz = 100000,
                  bool sda_pullup = true, bool scl_pullup = true);

  /**
   * @brief De-initialize I2C master and free resources
   */
  void end();

  /**
   * @brief Scan I2C bus for devices
   * @param print_results Print scan results to console (default: true)
   * @param devices Optional array to store found device addresses
   * @param max_devices Maximum number of devices to store in array
   * @return Number of devices found
   */
  int scanDevices(bool print_results = true, uint8_t* devices = nullptr, int max_devices = 0);

  /**
   * @brief Check if a device exists at given address
   * @param device_addr 7-bit device address
   * @return true if device responds, false otherwise
   */
  bool probeDevice(uint8_t device_addr);

  /**
   * @brief Read single byte from device register
   * @param device_addr 7-bit device address
   * @param reg_addr Register address
   * @param data Pointer to store read data
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t readRegister(uint8_t device_addr, uint8_t reg_addr, uint8_t* data,
                         uint32_t timeout_ms = 100);

  /**
   * @brief Read multiple bytes from device register
   * @param device_addr 7-bit device address
   * @param reg_addr Register address
   * @param data Pointer to buffer for read data
   * @param len Number of bytes to read
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t readRegisters(uint8_t device_addr, uint8_t reg_addr, uint8_t* data, size_t len,
                          uint32_t timeout_ms = 100);

  /**
   * @brief Write single byte to device register
   * @param device_addr 7-bit device address
   * @param reg_addr Register address
   * @param data Data byte to write
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t writeRegister(uint8_t device_addr, uint8_t reg_addr, uint8_t data,
                          uint32_t timeout_ms = 100);

  /**
   * @brief Write multiple bytes to device register
   * @param device_addr 7-bit device address
   * @param reg_addr Register address
   * @param data Pointer to data buffer
   * @param len Number of bytes to write
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t writeRegisters(uint8_t device_addr, uint8_t reg_addr, const uint8_t* data, size_t len,
                           uint32_t timeout_ms = 100);

  /**
   * @brief Read data from device (without register address)
   * @param device_addr 7-bit device address
   * @param data Pointer to buffer for read data
   * @param len Number of bytes to read
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t readBytes(uint8_t device_addr, uint8_t* data, size_t len, uint32_t timeout_ms = 100);

  /**
   * @brief Write data to device (without register address)
   * @param device_addr 7-bit device address
   * @param data Pointer to data buffer
   * @param len Number of bytes to write
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t writeBytes(uint8_t device_addr, const uint8_t* data, size_t len,
                       uint32_t timeout_ms = 100);

  /**
   * @brief Combined write-read operation (write register address, then read data)
   * @param device_addr 7-bit device address
   * @param write_data Data to write (typically register address)
   * @param write_len Number of bytes to write
   * @param read_data Buffer for read data
   * @param read_len Number of bytes to read
   * @param timeout_ms Timeout in milliseconds (default: 100ms)
   * @return ESP_OK on success, error code otherwise
   */
  esp_err_t writeReadBytes(uint8_t device_addr, const uint8_t* write_data, size_t write_len,
                           uint8_t* read_data, size_t read_len, uint32_t timeout_ms = 100);

  /**
   * @brief Dump device registers for debugging
   * @param device_addr 7-bit device address
   * @param start_reg Starting register address
   * @param end_reg Ending register address
   */
  void dumpRegisters(uint8_t device_addr, uint8_t start_reg = 0x00, uint8_t end_reg = 0xFF);

  // Getters
  bool isInitialized() const { return initialized_; }
  i2c_port_t getPort() const { return port_; }
  gpio_num_t getSdaPin() const { return sda_pin_; }
  gpio_num_t getSclPin() const { return scl_pin_; }
  uint32_t getFrequency() const { return freq_hz_; }

 private:
  i2c_port_t port_;
  gpio_num_t sda_pin_;
  gpio_num_t scl_pin_;
  uint32_t freq_hz_;
  bool initialized_;

  static constexpr const char* TAG = "I2C";
};

#endif  // I2C_H
