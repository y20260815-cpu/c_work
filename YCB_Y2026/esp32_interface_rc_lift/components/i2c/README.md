# I2C Component

This component provides a convenient C++ wrapper for ESP-IDF I2C master operations.

## Features

- **Device Management**: Initialize and configure I2C master with customizable parameters
- **Device Scanning**: Scan I2C bus to detect connected devices
- **Register Operations**: Read/write single or multiple registers
- **Raw Operations**: Direct byte read/write without register addressing
- **Combined Operations**: Write-read operations for efficient communication
- **Debugging**: Register dump utility for troubleshooting

## Usage Example

```cpp
#include "I2C.h"

// Create I2C instance for I2C_NUM_0
I2C i2c(I2C_NUM_0);

void setup() {
    // Initialize I2C: SDA=GPIO13, SCL=GPIO2, 100kHz
    if (i2c.begin(GPIO_NUM_13, GPIO_NUM_2, 100000) == ESP_OK) {
        printf("I2C initialized successfully\n");
        
        // Scan for devices
        i2c.scanDevices();
        
        // Read register from device at 0x57
        uint8_t data;
        if (i2c.readRegister(0x57, 0x10, &data) == ESP_OK) {
            printf("Register 0x10: 0x%02X\n", data);
        }
        
        // Write to register
        i2c.writeRegister(0x57, 0x20, 0xFF);
    }
}
```

## API Reference

### Initialization
- `begin(sda_pin, scl_pin, freq_hz, sda_pullup, scl_pullup)` - Initialize I2C master
- `end()` - De-initialize and free resources

### Device Detection
- `scanDevices(print_results, devices, max_devices)` - Scan bus for devices
- `probeDevice(device_addr)` - Check if specific device exists

### Register Operations
- `readRegister(device_addr, reg_addr, data, timeout_ms)` - Read single register
- `readRegisters(device_addr, reg_addr, data, len, timeout_ms)` - Read multiple registers
- `writeRegister(device_addr, reg_addr, data, timeout_ms)` - Write single register
- `writeRegisters(device_addr, reg_addr, data, len, timeout_ms)` - Write multiple registers

### Raw Operations
- `readBytes(device_addr, data, len, timeout_ms)` - Read bytes without register address
- `writeBytes(device_addr, data, len, timeout_ms)` - Write bytes without register address
- `writeReadBytes(device_addr, write_data, write_len, read_data, read_len, timeout_ms)` - Combined write-read

### Utilities
- `dumpRegisters(device_addr, start_reg, end_reg)` - Dump register contents for debugging

### Getters
- `isInitialized()` - Check if I2C is initialized
- `getPort()` - Get I2C port number
- `getSdaPin()` - Get SDA GPIO pin
- `getSclPin()` - Get SCL GPIO pin
- `getFrequency()` - Get clock frequency

## Integration with Existing Code

This I2C class is designed to replace individual I2C implementations in other classes like PiSugar and Pca9555Driver, providing a centralized and reusable I2C interface.
