/**
 * @file mpu6050.cpp
 * @brief MPU6050 6-axis IMU sensor driver implementation
 */

#include "mpu6050.h"
#include <math.h>

// BIT_SYSTEM_FLAG 타입
#include "../../inc/extern.h"
#include "../../inc/debug_config.h"

// gSystemFlag는 extern.h에서 정의되며, 여기서는 선언만 사용
//extern BIT_SYSTEM_FLAG gSystemFlag;
//extern Relay* pRelay;

#define GRAVITY_MS2 9.80665f  // Standard gravity in m/s²
// RAD_TO_DEG and DEG_TO_RAD are already defined in Arduino.h

MPU6050::MPU6050(uint8_t addr)
    : _addr(addr)
    , _i2c_num(I2C_NUM_0)
    , _initialized(false)
    , _i2c_initialized_by_this(false)
    , _gyro_scale(MPU6050_GYRO_SCALE_250)
    , _accel_scale(MPU6050_ACCEL_SCALE_2)
    , _accel_offset_x(0.0f)
    , _accel_offset_y(0.0f)
    , _accel_offset_z(0.0f)
    , _gyro_offset_x(0.0f)
    , _gyro_offset_y(0.0f)
    , _gyro_offset_z(0.0f)
    , _last_update_time(0)
    , _dt(0.0f)
    , _filter_alpha(0.99f)  // 진동 환경: 자이로 비중 증가로 고주파 진동 억제
    , _last_pitch(0.0f)
    , _last_roll(0.0f)
    , _last_yaw(0.0f)
    , _first_velocity_calc(true)
    , _orientation_initialized(false)
    , _estimated_velocity_x(0.0f)
    , _estimated_velocity_y(0.0f)
    , _estimated_velocity_z(0.0f)
    , _beep_count(0)
    , _last_beep_ms(0)
    , _accum_pitch(0.0f)
    , _accum_roll(0.0f)
    , _accum_yaw(0.0f)
    , _sample_count(0)
    , _last_avg_time(0)
{
    memset(&_current_data, 0, sizeof(_current_data));
    memset(&_orientation, 0, sizeof(_orientation));
    memset(&_velocity, 0, sizeof(_velocity));
}

MPU6050::~MPU6050() {
    if (_i2c_initialized_by_this) {
        i2c_driver_delete(_i2c_num);
    }
}

bool MPU6050::begin(i2c_port_t i2c_num, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq) {
    _i2c_num = i2c_num;
    
    // Configure I2C
    i2c_config_t conf = {};
    conf.mode = I2C_MODE_MASTER;
    conf.sda_io_num = sda_pin;
    conf.scl_io_num = scl_pin;
    conf.sda_pullup_en = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = freq;
    conf.clk_flags = 0;
    
    esp_err_t err = i2c_param_config(_i2c_num, &conf);
    if (err != ESP_OK) {
        Serial.printf("MPU6050: I2C config failed: %d\n", err);
        return false;
    }
    
    err = i2c_driver_install(_i2c_num, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK) {
        Serial.printf("MPU6050: I2C driver install failed: %d\n", err);
        return false;
    }
    
    _i2c_initialized_by_this = true;
    
    return begin(i2c_num);
}

bool MPU6050::begin(i2c_port_t i2c_num) {
    _i2c_num = i2c_num;
    
    Serial.printf("MPU6050: Initializing on I2C port %d, address 0x%02X\n", _i2c_num, _addr);
    
    // First, try to wake up the device (it might be in sleep mode)
    Serial.println("MPU6050: Attempting to wake up device...");
    writeRegister(MPU6050_REG_PWR_MGMT_1, 0x00);  // Clear sleep bit
    delay(100);  // Give it time to wake up
    
    // Check device ID
    if (!isConnected()) {
        Serial.println("MPU6050: Device not found!");
        return false;
    }
    
    // Reset device
    Serial.println("MPU6050: Resetting device...");
    if (writeRegister(MPU6050_REG_PWR_MGMT_1, 0x80) != ESP_OK) {
        Serial.println("MPU6050: Reset failed");
        return false;
    }
    delay(100);
    
    // Wake up device and set clock source
    Serial.println("MPU6050: Configuring device...");
    if (writeRegister(MPU6050_REG_PWR_MGMT_1, MPU6050_CLOCK_PLL_XGYRO) != ESP_OK) {
        Serial.println("MPU6050: Wake up failed");
        return false;
    }
    delay(10);
    
    // Set sample rate divider (1kHz / (1 + 7) = 125Hz)
    writeRegister(MPU6050_REG_SMPLRT_DIV, 0x07);
    
    // Set gyro range to ±250°/s
    setGyroRange(0);
    
    // Set accel range to ±2g
    setAccelRange(0);
    
    // Set DLPF to 94Hz
    setDLPF(2);
    
    _initialized = true;
    _last_update_time = millis();
    
    Serial.printf("MPU6050: Initialized at address 0x%02X\n", _addr);
    
    return true;
}

bool MPU6050::calibrate(uint16_t samples) {
    if (!_initialized) {
        Serial.println("MPU6050: Not initialized");
        return false;
    }
    
    Serial.printf("MPU6050: Calibrating with %d samples (keep sensor stationary)...\n", samples);
    
    float sum_ax = 0, sum_ay = 0, sum_az = 0;
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    
    mpu6050_raw_data_t raw;
    
    for (uint16_t i = 0; i < samples; i++) {
        if (!readRaw(&raw)) {
            Serial.println("MPU6050: Calibration read failed");
            return false;
        }
        
        sum_ax += (float)raw.accel_x;
        sum_ay += (float)raw.accel_y;
        sum_az += (float)raw.accel_z;
        sum_gx += (float)raw.gyro_x;
        sum_gy += (float)raw.gyro_y;
        sum_gz += (float)raw.gyro_z;
        
        if (i % 100 == 0) {
            Serial.print(".");
        }
        delay(2);
    }
    
    Serial.println();

    // ── 자이로 오프셋만 교정 ──────────────────────────────────────────
    // accel X/Y 오프셋을 설정하면 기울어진 상태로 전원 ON 시
    // 그 기울기가 "평지"로 등록되어 pitch/roll이 항상 0이 됨.
    // pitch/roll은 atan2(중력벡터) 로 계산하므로 accel 오프셋 불필요.
    _accel_offset_x = 0.0f;
    _accel_offset_y = 0.0f;
    _accel_offset_z = 0.0f;
    _gyro_offset_x = sum_gx / samples;
    _gyro_offset_y = sum_gy / samples;
    _gyro_offset_z = sum_gz / samples;

    Serial.printf("MPU6050: Calibration complete (gyro only)\n");
    Serial.printf("  Gyro offsets: X=%.2f, Y=%.2f, Z=%.2f\n",
                  _gyro_offset_x, _gyro_offset_y, _gyro_offset_z);
    
    return true;
}

bool MPU6050::readRaw(mpu6050_raw_data_t* data) {
    if (!_initialized || !data) {
        return false;
    }
    
    uint8_t buffer[14];
    
    // Read all sensor data in one burst (14 bytes)
    if (readRegisters(MPU6050_REG_ACCEL_XOUT_H, buffer, 14) != ESP_OK) {
        return false;
    }
    
    // Parse data (MSB first)
    data->accel_x = (int16_t)((buffer[0] << 8) | buffer[1]);
    data->accel_y = (int16_t)((buffer[2] << 8) | buffer[3]);
    data->accel_z = (int16_t)((buffer[4] << 8) | buffer[5]);
    data->temp = (int16_t)((buffer[6] << 8) | buffer[7]);
    data->gyro_x = (int16_t)((buffer[8] << 8) | buffer[9]);
    data->gyro_y = (int16_t)((buffer[10] << 8) | buffer[11]);
    data->gyro_z = (int16_t)((buffer[12] << 8) | buffer[13]);
    
    return true;
}

bool MPU6050::readData(mpu6050_data_t* data) {
   // printf("readData called\n");
    if (!_initialized || !data) {
        return false;
    }
    
    mpu6050_raw_data_t raw;
    if (!readRaw(&raw)) {
        return false;
    }
    
    // Convert to physical units and apply calibration
    data->accel_x = ((float)raw.accel_x - _accel_offset_x) / _accel_scale * GRAVITY_MS2;
    data->accel_y = ((float)raw.accel_y - _accel_offset_y) / _accel_scale * GRAVITY_MS2;
    data->accel_z = ((float)raw.accel_z - _accel_offset_z) / _accel_scale * GRAVITY_MS2;
    
    data->gyro_x = ((float)raw.gyro_x - _gyro_offset_x) / _gyro_scale;
    data->gyro_y = ((float)raw.gyro_y - _gyro_offset_y) / _gyro_scale;
    data->gyro_z = ((float)raw.gyro_z - _gyro_offset_z) / _gyro_scale;
    
    // Temperature: (TEMP_OUT / 340) + 36.53
    data->temperature = ((float)raw.temp / 340.0f) + 36.53f;
    
    return true;
}

bool MPU6050::update() {
    if (!readData(&_current_data)) {
#ifdef MOTION_DIAGNOSTICS
        static uint32_t lastErrorLogMs = 0;
        const uint32_t now = millis();
        if (now - lastErrorLogMs >= 1000) {
            lastErrorLogMs = now;
            printf("[MOTION_IMU] ms=%lu read_error\n", (unsigned long)now);
        }
#endif
        return false;
    }
    uint32_t now = millis();
#ifdef MOTION_DIAGNOSTICS
    static uint32_t lastMotionLogMs = 0;
    if (now - lastMotionLogMs >= 200) {
        lastMotionLogMs = now;
        printf("[MOTION_IMU] ms=%lu accel_mps2=%.3f,%.3f,%.3f gyro_dps=%.2f,%.2f,%.2f\n",
               (unsigned long)now, _current_data.accel_x, _current_data.accel_y,
               _current_data.accel_z, _current_data.gyro_x, _current_data.gyro_y,
               _current_data.gyro_z);
    }
#endif
    _dt = (now - _last_update_time) / 1000.0f;
    _last_update_time = now;

    updateOrientation();
    updateVelocity();

    // gSensorData.imu 갱신 (pitchOffset/rollOffset 보정 적용)
    gSensorData.imu.pitch      = _orientation.pitch + gCfg.pitchOffset;
    gSensorData.imu.roll       = _orientation.roll  + gCfg.rollOffset;
    gSensorData.imu.yaw        = _orientation.yaw;

    // 1초 누적 후 tilt 레벨 및 속도 추정 갱신
    updateTiltWarningAndVelocity();

    // 속도 추정값 갱신
    gSensorData.imu.velocity_x = _estimated_velocity_x;
    gSensorData.imu.velocity_y = _estimated_velocity_y;
    gSensorData.imu.velocity_z = _estimated_velocity_z;

    return true;
}

bool MPU6050::getOrientation(mpu6050_orientation_t* orientation) {
    if (!_initialized || !orientation) {
        return false;
    }
      *orientation = _orientation;
    return true;
}

bool MPU6050::getTilt(float* pitch, float* roll) {
    if (!_initialized || !pitch || !roll) {
        return false;
    }
    
    *pitch = _orientation.pitch;
    *roll = _orientation.roll;
    return true;
}

bool MPU6050::getVelocity(mpu6050_velocity_t* velocity) {
    if (!_initialized || !velocity) {
        return false;
    }
    
    *velocity = _velocity;
    return true;
}

void MPU6050::resetVelocity() {
    _velocity.velocity_x = 0.0f;
    _velocity.velocity_y = 0.0f;
    _velocity.velocity_z = 0.0f;
}

float MPU6050::getTemperature() {
    return _current_data.temperature;
}

bool MPU6050::isConnected() {
    uint8_t whoami = 0;
    esp_err_t err = readRegister(MPU6050_REG_WHO_AM_I, &whoami);
    
    Serial.printf("MPU6050: WHO_AM_I read result: err=%d, value=0x%02X\n", err, whoami);
    
    if (err != ESP_OK) {
        Serial.printf("MPU6050: I2C read error: %d\n", err);
        return false;
    }
    
    // MPU6050/MPU6500 compatible devices:
    // 0x68 = MPU6050
    // 0x70 = MPU6500
    // 0x71 = MPU9250
    // 0x72 = MPU6052
    if (whoami == 0x68 || whoami == 0x70 || whoami == 0x71 || whoami == 0x72) {
        const char* chip_name = "Unknown";
        switch (whoami) {
            case 0x68: chip_name = "MPU6050"; break;
            case 0x70: chip_name = "MPU6500"; break;
            case 0x71: chip_name = "MPU9250"; break;
            case 0x72: chip_name = "MPU6052"; break;
        }
        Serial.printf("MPU6050: Valid device detected: %s (WHO_AM_I=0x%02X)\n", chip_name, whoami);
        return true;
    }
    
    Serial.printf("MPU6050: Invalid WHO_AM_I value: 0x%02X (expected 0x68/0x70/0x71/0x72)\n", whoami);
    return false;
}

void MPU6050::setGyroRange(uint8_t range) {
    uint8_t config = 0;
    
    switch (range) {
        case 0: config = MPU6050_GYRO_FS_250; _gyro_scale = MPU6050_GYRO_SCALE_250; break;
        case 1: config = MPU6050_GYRO_FS_500; _gyro_scale = MPU6050_GYRO_SCALE_500; break;
        case 2: config = MPU6050_GYRO_FS_1000; _gyro_scale = MPU6050_GYRO_SCALE_1000; break;
        case 3: config = MPU6050_GYRO_FS_2000; _gyro_scale = MPU6050_GYRO_SCALE_2000; break;
        default: return;
    }
    
    writeRegister(MPU6050_REG_GYRO_CONFIG, config);
}

void MPU6050::setAccelRange(uint8_t range) {
    uint8_t config = 0;
    
    switch (range) {
        case 0: config = MPU6050_ACCEL_FS_2; _accel_scale = MPU6050_ACCEL_SCALE_2; break;
        case 1: config = MPU6050_ACCEL_FS_4; _accel_scale = MPU6050_ACCEL_SCALE_4; break;
        case 2: config = MPU6050_ACCEL_FS_8; _accel_scale = MPU6050_ACCEL_SCALE_8; break;
        case 3: config = MPU6050_ACCEL_FS_16; _accel_scale = MPU6050_ACCEL_SCALE_16; break;
        default: return;
    }
    
    writeRegister(MPU6050_REG_ACCEL_CONFIG, config);
}

void MPU6050::setDLPF(uint8_t bandwidth) {
    if (bandwidth > 6) return;
    writeRegister(MPU6050_REG_CONFIG, bandwidth);
}

void MPU6050::setFilterAlpha(float alpha) {
    if (alpha >= 0.0f && alpha <= 1.0f) {
        _filter_alpha = alpha;
    }
}

// Private methods

esp_err_t MPU6050::writeRegister(uint8_t reg, uint8_t value) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_write_byte(cmd, value, true);
    i2c_master_stop(cmd);
    
    esp_err_t ret = i2c_master_cmd_begin(_i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    
    return ret;
}

esp_err_t MPU6050::readRegister(uint8_t reg, uint8_t* value) {
    return readRegisters(reg, value, 1);
}

esp_err_t MPU6050::readRegisters(uint8_t reg, uint8_t* buffer, size_t len) {
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (_addr << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    i2c_master_start(cmd);  // Repeated start
    i2c_master_write_byte(cmd, (_addr << 1) | I2C_MASTER_READ, true);
    
    if (len > 1) {
        i2c_master_read(cmd, buffer, len - 1, I2C_MASTER_ACK);
    }
    i2c_master_read_byte(cmd, buffer + len - 1, I2C_MASTER_NACK);
    
    i2c_master_stop(cmd);
    
    esp_err_t ret = i2c_master_cmd_begin(_i2c_num, cmd, pdMS_TO_TICKS(100));
    i2c_cmd_link_delete(cmd);
    
    return ret;
}

void MPU6050::updateOrientation() {
    // Calculate pitch and roll from accelerometer
    float pitch_accel = calculatePitchFromAccel();
    float roll_accel = calculateRollFromAccel();

    // 첫 호출 시 가속도계 값으로 직접 초기화 → 기울어진 상태 reset에서도 즉시 실제 각도 반영
    if (!_orientation_initialized) {
        _orientation.pitch = pitch_accel;
        _orientation.roll  = roll_accel;
        _orientation_initialized = true;
        return;
    }

    // Integrate gyroscope data
    if (_dt > 0.0f && _dt < 1.0f) {  // Sanity check
        _orientation.pitch += _current_data.gyro_x * _dt;
        _orientation.roll += _current_data.gyro_y * _dt;
        _orientation.yaw += _current_data.gyro_z * _dt;
        
        // Apply complementary filter (fuse gyro and accel data)
        _orientation.pitch = _filter_alpha * _orientation.pitch + (1.0f - _filter_alpha) * pitch_accel;
        _orientation.roll = _filter_alpha * _orientation.roll + (1.0f - _filter_alpha) * roll_accel;
    } else {
        // Invalid dt, use accelerometer only
        _orientation.pitch = pitch_accel;
        _orientation.roll = roll_accel;
    }
}

void MPU6050::updateVelocity() {
    // Simple integration of acceleration
    // Note: This accumulates drift over time without external correction
    if (_dt > 0.0f && _dt < 1.0f) {
        _velocity.velocity_x += _current_data.accel_x * _dt;
        _velocity.velocity_y += _current_data.accel_y * _dt;
        _velocity.velocity_z += _current_data.accel_z * _dt;
    }
}

float MPU6050::calculatePitchFromAccel() {
    // Pitch = atan2(accel_y, sqrt(accel_x^2 + accel_z^2))
    return atan2f(_current_data.accel_y, 
                  sqrtf(_current_data.accel_x * _current_data.accel_x + 
                        _current_data.accel_z * _current_data.accel_z)) * RAD_TO_DEG;
}

float MPU6050::calculateRollFromAccel() {
    // Roll = atan2(-accel_x, accel_z)
    return atan2f(-_current_data.accel_x, _current_data.accel_z) * RAD_TO_DEG;
}

// 기울기 경고음 처리 함수 (무인자 버전)
void MPU6050::updateTiltWarningAndVelocity() {
    if (!_initialized) return;

    const uint32_t now_ms = millis();

    // -------------------------------
    // 1) 1초 평균/속도 계산용 누적
    // -------------------------------
    if (_last_avg_time == 0) {
        _last_avg_time = now_ms;
        return;
    }

    if ((now_ms - _last_avg_time) < 1000) {
        _accum_pitch += _orientation.pitch;
        _accum_roll += _orientation.roll;
        _accum_yaw += _orientation.yaw;
        _sample_count++;
        return;
    }

    // -------------------------------
    // 2) 1초 경과: 평균/속도 + tilt 레벨 산출(비프 패턴은 Relay가 수행)
    // -------------------------------
    if (_sample_count > 0) {
        const float avg_pitch = _accum_pitch / _sample_count;
        const float avg_roll = _accum_roll / _sample_count;
        const float avg_yaw = _accum_yaw / _sample_count;

        float delta_pitch = 0.0f;
        float delta_roll = 0.0f;
        float delta_yaw = 0.0f;

        if (!_first_velocity_calc) {
            delta_pitch = avg_pitch - _last_pitch;
            delta_roll = avg_roll - _last_roll;
            delta_yaw = avg_yaw - _last_yaw;

            const float SCALE_FACTOR = 0.1f;
            _estimated_velocity_x = delta_pitch * SCALE_FACTOR;
            _estimated_velocity_y = delta_roll * SCALE_FACTOR;
            _estimated_velocity_z = delta_yaw * SCALE_FACTOR;
        } else {
            _first_velocity_calc = false;
            _estimated_velocity_x = 0.0f;
            _estimated_velocity_y = 0.0f;
            _estimated_velocity_z = 0.0f;
        }

        _last_pitch = avg_pitch;
        _last_roll = avg_roll;
        _last_yaw = avg_yaw;

        const float abs_pitch = fabsf(avg_pitch);
        const float abs_roll  = fabsf(avg_roll);

    }

    _accum_pitch = 0.0f;
    _accum_roll = 0.0f;
    _accum_yaw = 0.0f;
    _sample_count = 0;
    _last_avg_time = now_ms;
}

// 속도 추정값 조회
bool MPU6050::getVelocityEstimation(float* vx, float* vy, float* vz) {
    if (!_initialized || !vx || !vy || !vz) {
        return false;
    }
     *vx = _estimated_velocity_x;
    *vy = _estimated_velocity_y;
    *vz = _estimated_velocity_z;
    return true;
}

// 속도 추정 리셋
void MPU6050::resetVelocityEstimation() {
    _first_velocity_calc = true;
    _estimated_velocity_x = 0.0f;
    _estimated_velocity_y = 0.0f;
    _estimated_velocity_z = 0.0f;
    _last_pitch = 0.0f;
    _last_roll = 0.0f;
    _last_yaw = 0.0f;
    _accum_pitch = 0.0f;
    _accum_roll = 0.0f;
    _accum_yaw = 0.0f;
    _sample_count = 0;
    _last_avg_time = 0;
}
