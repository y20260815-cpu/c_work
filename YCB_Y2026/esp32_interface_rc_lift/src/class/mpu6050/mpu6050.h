/**
 * @file mpu6050.h
 * @brief MPU6050 6-axis IMU sensor driver
 * 
 * Features:
 * - 3-axis accelerometer
 * - 3-axis gyroscope
 * - Tilt angle calculation (pitch, roll)
 * - Velocity estimation from acceleration
 * - Temperature measurement
 * - Complementary filter for angle fusion
 */

#ifndef MPU6050_H
#define MPU6050_H

#include <Arduino.h>
#include <Wire.h>
#include <driver/i2c.h>

// MPU6050 I2C address
#define MPU6050_ADDR_DEFAULT    0x68
#define MPU6050_ADDR_ALT        0x69

// MPU6050 Registers
#define MPU6050_REG_PWR_MGMT_1     0x6B
#define MPU6050_REG_SMPLRT_DIV     0x19
#define MPU6050_REG_CONFIG         0x1A
#define MPU6050_REG_GYRO_CONFIG    0x1B
#define MPU6050_REG_ACCEL_CONFIG   0x1C
#define MPU6050_REG_INT_ENABLE     0x38
#define MPU6050_REG_ACCEL_XOUT_H   0x3B
#define MPU6050_REG_TEMP_OUT_H     0x41
#define MPU6050_REG_GYRO_XOUT_H    0x43
#define MPU6050_REG_WHO_AM_I       0x75

// Configuration values
#define MPU6050_CLOCK_PLL_XGYRO    0x01
#define MPU6050_GYRO_FS_250        0x00
#define MPU6050_GYRO_FS_500        0x08
#define MPU6050_GYRO_FS_1000       0x10
#define MPU6050_GYRO_FS_2000       0x18
#define MPU6050_ACCEL_FS_2         0x00
#define MPU6050_ACCEL_FS_4         0x08
#define MPU6050_ACCEL_FS_8         0x10
#define MPU6050_ACCEL_FS_16        0x18

// Gyroscope sensitivity scale factors (LSB/deg/s)
#define MPU6050_GYRO_SCALE_250     131.0f
#define MPU6050_GYRO_SCALE_500     65.5f
#define MPU6050_GYRO_SCALE_1000    32.8f
#define MPU6050_GYRO_SCALE_2000    16.4f

// Accelerometer sensitivity scale factors (LSB/g)
#define MPU6050_ACCEL_SCALE_2      16384.0f
#define MPU6050_ACCEL_SCALE_4      8192.0f
#define MPU6050_ACCEL_SCALE_8      4096.0f
#define MPU6050_ACCEL_SCALE_16     2048.0f

/**
 * @brief MPU6050 raw sensor data structure
 */
typedef struct {
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu6050_raw_data_t;

/**
 * @brief MPU6050 processed sensor data structure
 */
typedef struct {
    float accel_x;      // m/s²
    float accel_y;      // m/s²
    float accel_z;      // m/s²
    float gyro_x;       // deg/s
    float gyro_y;       // deg/s
    float gyro_z;       // deg/s
    float temperature;  // °C
} mpu6050_data_t;

/**
 * @brief MPU6050 orientation data structure
 */
typedef struct {
    float pitch;        // deg (X-axis rotation)
    float roll;         // deg (Y-axis rotation)
    float yaw;          // deg (Z-axis rotation, drift-prone without magnetometer)
} mpu6050_orientation_t;

/**
 * @brief MPU6050 velocity data structure
 */
typedef struct {
    float velocity_x;   // m/s
    float velocity_y;   // m/s
    float velocity_z;   // m/s
} mpu6050_velocity_t;

/**
 * @brief MPU6050 sensor driver class
 */
class MPU6050 {
public:
    /**
     * @brief Constructor
     * @param addr I2C address (default: 0x68)
     */
    MPU6050(uint8_t addr = MPU6050_ADDR_DEFAULT);
    
    /**
     * @brief Destructor
     */
    ~MPU6050();
    
    /**
     * @brief Initialize MPU6050 with I2C bus
     * @param i2c_num I2C port number
     * @param sda_pin SDA pin
     * @param scl_pin SCL pin
     * @param freq I2C frequency (default: 400kHz)
     * @return true if successful
     */
    bool begin(i2c_port_t i2c_num, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq = 400000);
    
    /**
     * @brief Initialize MPU6050 with existing I2C instance
     * @param i2c_num I2C port number (already configured)
     * @return true if successful
     */
    bool begin(i2c_port_t i2c_num);
    
    /**
     * @brief Reset and calibrate the sensor
     * @param samples Number of samples for calibration (default: 1000)
     * @return true if successful
     */
    bool calibrate(uint16_t samples = 1000);
    
    /**
     * @brief Read raw sensor data
     * @param data Pointer to raw data structure
     * @return true if successful
     */
    bool readRaw(mpu6050_raw_data_t* data);
    
    /**
     * @brief Read processed sensor data (scaled and calibrated)
     * @param data Pointer to processed data structure
     * @return true if successful
     */
    bool readData(mpu6050_data_t* data);
    
    /**
     * @brief Get current orientation (pitch, roll, yaw)
     * @param orientation Pointer to orientation structure
     * @return true if successful
     */
    bool getOrientation(mpu6050_orientation_t* orientation);
    
    /**
     * @brief Get current tilt angles (pitch and roll)
     * @param pitch Pointer to pitch angle (degrees)
     * @param roll Pointer to roll angle (degrees)
     * @return true if successful
     */
    bool getTilt(float* pitch, float* roll);
    
    /**
     * @brief Get current velocity (integrated from acceleration)
     * @param velocity Pointer to velocity structure
     * @return true if successful
     */
    bool getVelocity(mpu6050_velocity_t* velocity);
    
    /**
     * @brief Reset velocity integrator (call when stationary)
     */
    void resetVelocity();
    
    /**
     * @brief Get temperature
     * @return Temperature in Celsius
     */
    float getTemperature();
    
    /**
     * @brief Check if sensor is connected and responding
     * @return true if device ID matches
     */
    bool isConnected();
    
    /**
     * @brief Set gyroscope full scale range
     * @param range 0=±250°/s, 1=±500°/s, 2=±1000°/s, 3=±2000°/s
     */
    void setGyroRange(uint8_t range);
    
    /**
     * @brief Set accelerometer full scale range
     * @param range 0=±2g, 1=±4g, 2=±8g, 3=±16g
     */
    void setAccelRange(uint8_t range);
    
    /**
     * @brief Set digital low pass filter bandwidth
     * @param bandwidth 0=260Hz, 1=184Hz, 2=94Hz, 3=44Hz, 4=21Hz, 5=10Hz, 6=5Hz
     */
    void setDLPF(uint8_t bandwidth);
    
    /**
     * @brief Set complementary filter alpha (for angle fusion)
     * @param alpha Filter coefficient (0.0 - 1.0), default 0.98
     */
    void setFilterAlpha(float alpha);
    
    /**
     * @brief Update loop - must be called regularly for accurate calculations
     * @return true if update successful
     */
    bool update();
    
    /**
     * @brief Process tilt warning beeps based on pitch and roll angles
     * @param beep_output Pointer to beep output signal (0=off, 1=on)
     * @param pitch_threshold Pitch warning threshold in degrees (default: 14.0)
     * @param roll_threshold Roll warning threshold in degrees (default: 20.0)
     */
    void processTiltWarning(uint8_t* beep_output, float pitch_threshold = 14.0f, float roll_threshold = 20.0f);
    
    /**
     * @brief Update velocity estimation based on angular velocity changes
     * @param interval_ms Update interval in milliseconds (default: 1000ms)
     * @return true if velocity was updated (interval elapsed)
     */
    bool updateVelocityEstimation(uint32_t interval_ms = 1000);
    
    /**
     * @brief Set velocity scale factor for angular velocity to linear velocity conversion
     * @param scale Scale factor (default: 0.1)
     */
    void setVelocityScaleFactor(float scale);
    
    /**
     * @brief Process tilt warning beeps based on pitch and roll angles
     * @param beep_output Pointer to beep output variable (will be set to 0 or 1)
     */
    void processTiltWarning(uint8_t* beep_output);
    
    /**
     * @brief Get absolute tilt angles
     * @param abs_pitch Pointer to store absolute pitch value
     * @param abs_roll Pointer to store absolute roll value
     */
    void getAbsTilt(float* abs_pitch, float* abs_roll);
    
    /**
     * @brief Update tilt warning level (updates gSystemFlag.tilt) and velocity estimation.
     *        Call every ~1 second.
     *        NOTE: Beep pattern is handled by Relay.
     */
    void updateTiltWarningAndVelocity();

    /**
     * @brief Backward-compatible overload (deprecated).
     */
    void updateTiltWarningAndVelocity(uint8_t& /*beep_output*/) { updateTiltWarningAndVelocity(); }

    /**
     * @brief Check tilt angles and trigger beep warnings
     * @param beep_callback Callback function to control beep (1=on, 0=off)
     */
    void checkTiltWarning(void (*beep_callback)(uint8_t));

    /**
     * @brief Update velocity estimation from gyroscope changes
     * @return true if successful
     */
    bool updateVelocityEstimation();

    /**
     * @brief Get velocity estimation data
     * @param vx Forward/backward velocity (m/s)
     * @param vy Left/right velocity (m/s)
     * @param vz Rotational velocity (rad/s)
     * @return true if successful
     */
    bool getVelocityEstimation(float* vx, float* vy, float* vz);

    /**
     * @brief Reset velocity estimation
     */
    void resetVelocityEstimation();

private:
    // I2C communication
    i2c_port_t _i2c_num;
    uint8_t _addr;
    bool _initialized;
    bool _i2c_initialized_by_this;
    
    // Sensor configuration
    float _gyro_scale;
    float _accel_scale;
    
    // Calibration offsets
    float _accel_offset_x;
    float _accel_offset_y;
    float _accel_offset_z;
    float _gyro_offset_x;
    float _gyro_offset_y;
    float _gyro_offset_z;
    
    // Current sensor data
    mpu6050_data_t _current_data;
    mpu6050_orientation_t _orientation;
    mpu6050_velocity_t _velocity;
    
    // Timing for integration
    uint32_t _last_update_time;
    float _dt;
    
    // Complementary filter coefficient
    float _filter_alpha;
    
    // Velocity estimation variables
    float _last_pitch;
    float _last_roll;
    float _last_yaw;
    float _accum_pitch;
    float _accum_roll;
    float _accum_yaw;
    uint16_t _sample_count;
    uint32_t _last_velocity_update;
    bool _first_velocity_calc;
    bool _orientation_initialized;  // 첫 update 시 accel로 직접 초기화 플래그
    float _velocity_scale_factor;
    
    // Tilt warning beep state
    uint8_t _beep_count;
    uint32_t _last_beep_time;
    
    // Tilt warning and velocity estimation
    unsigned long _last_velocity_update_ms;

    // Velocity estimation related
    float _estimated_velocity_x;
    float _estimated_velocity_y;
    float _estimated_velocity_z;
    
    // Tilt warning related
    unsigned long _last_beep_ms;
    
    // Accumulation for averaging
    unsigned long _last_avg_time;

    // I2C communication methods
    esp_err_t writeRegister(uint8_t reg, uint8_t value);
    esp_err_t readRegister(uint8_t reg, uint8_t* value);
    esp_err_t readRegisters(uint8_t reg, uint8_t* buffer, size_t len);
    
    // Data processing
    void updateOrientation();
    void updateVelocity();
    float calculatePitchFromAccel();
    float calculateRollFromAccel();
};

#endif // MPU6050_H
