# MPU6050 6-Axis IMU Sensor Driver

ESP32용 MPU6050 센서 드라이버입니다.

## 기능

- **3축 가속도계**: ±2g/±4g/±8g/±16g 범위 선택 가능
- **3축 자이로스코프**: ±250°/s ~ ±2000°/s 범위 선택 가능
- **기울기 측정**: Pitch, Roll 각도 계산 (Complementary Filter 적용)
- **속도 추정**: 가속도 적분을 통한 속도 계산
- **온도 측정**: 내장 온도 센서 지원
- **캘리브레이션**: 자동 오프셋 보정 기능

## 하드웨어 연결

```
MPU6050    ESP32
VCC    →   3.3V
GND    →   GND
SCL    →   GPIO 22 (기본값)
SDA    →   GPIO 21 (기본값)
```

## 사용 예제

### 1. 기본 초기화 및 데이터 읽기

```cpp
#include "class/mpu6050/mpu6050.h"

MPU6050* pMPU6050 = nullptr;

void setup() {
    Serial.begin(115200);
    
    // MPU6050 객체 생성 (I2C 주소: 0x68)
    pMPU6050 = new MPU6050(0x68);
    
    // I2C 초기화 (I2C_NUM_0, SDA: GPIO21, SCL: GPIO22, 400kHz)
    if (!pMPU6050->begin(I2C_NUM_0, GPIO_NUM_21, GPIO_NUM_22, 400000)) {
        Serial.println("MPU6050 초기화 실패!");
        return;
    }
    
    // 센서 캘리브레이션 (센서를 평평하게 놓고 실행)
    Serial.println("캘리브레이션 시작... 센서를 움직이지 마세요!");
    pMPU6050->calibrate(1000);  // 1000개 샘플로 캘리브레이션
    
    Serial.println("MPU6050 준비 완료!");
}

void loop() {
    // 센서 데이터 업데이트
    if (pMPU6050->update()) {
        mpu6050_data_t data;
        mpu6050_orientation_t orientation;
        
        // 가속도/자이로 데이터 읽기
        if (pMPU6050->readData(&data)) {
            Serial.printf("Accel: X=%.2f Y=%.2f Z=%.2f m/s²\n", 
                          data.accel_x, data.accel_y, data.accel_z);
            Serial.printf("Gyro: X=%.2f Y=%.2f Z=%.2f °/s\n", 
                          data.gyro_x, data.gyro_y, data.gyro_z);
            Serial.printf("Temp: %.2f °C\n", data.temperature);
        }
        
        // 기울기 각도 읽기
        if (pMPU6050->getOrientation(&orientation)) {
            Serial.printf("Pitch: %.2f° Roll: %.2f° Yaw: %.2f°\n", 
                          orientation.pitch, orientation.roll, orientation.yaw);
        }
    }
    
    delay(100);  // 10Hz 업데이트
}
```

### 2. 기울기만 측정

```cpp
void loop() {
    if (pMPU6050->update()) {
        float pitch, roll;
        
        if (pMPU6050->getTilt(&pitch, &roll)) {
            Serial.printf("Pitch: %.1f°  Roll: %.1f°\n", pitch, roll);
            
            // 기울기 임계값 체크
            if (abs(pitch) > 30 || abs(roll) > 30) {
                Serial.println("⚠️ 경고: 기울기 과다!");
            }
        }
    }
    
    delay(50);
}
```

### 3. 속도 추정

```cpp
void loop() {
    if (pMPU6050->update()) {
        mpu6050_velocity_t velocity;
        
        if (pMPU6050->getVelocity(&velocity)) {
            Serial.printf("Velocity: X=%.2f Y=%.2f Z=%.2f m/s\n", 
                          velocity.velocity_x, velocity.velocity_y, velocity.velocity_z);
            
            // 속도 계산값 리셋 (정지 상태에서 호출)
            // pMPU6050->resetVelocity();
        }
    }
    
    delay(20);
}
```

### 4. 기존 I2C 버스 공유

```cpp
// I2C가 이미 초기화된 경우
void setup() {
    // 기존 I2C 초기화 코드...
    
    pMPU6050 = new MPU6050(0x68);
    
    // 이미 초기화된 I2C 포트 사용
    if (!pMPU6050->begin(I2C_NUM_0)) {
        Serial.println("MPU6050 초기화 실패!");
        return;
    }
    
    pMPU6050->calibrate();
}
```

### 5. 센서 범위 설정

```cpp
void setup() {
    pMPU6050 = new MPU6050();
    pMPU6050->begin(I2C_NUM_0, GPIO_NUM_21, GPIO_NUM_22);
    
    // 자이로 범위 설정: 0=±250°/s, 1=±500°/s, 2=±1000°/s, 3=±2000°/s
    pMPU6050->setGyroRange(1);  // ±500°/s
    
    // 가속도계 범위 설정: 0=±2g, 1=±4g, 2=±8g, 3=±16g
    pMPU6050->setAccelRange(0);  // ±2g (기본값)
    
    // 디지털 로우패스 필터: 0=260Hz, 1=184Hz, 2=94Hz, 3=44Hz, 4=21Hz, 5=10Hz, 6=5Hz
    pMPU6050->setDLPF(2);  // 94Hz
    
    // Complementary Filter 계수 (0.0~1.0, 기본값: 0.98)
    pMPU6050->setFilterAlpha(0.96);
    
    pMPU6050->calibrate();
}
```

## API 레퍼런스

### 초기화 함수

- `bool begin(i2c_port_t i2c_num, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq = 400000)`
  - I2C 포트를 새로 초기화하면서 센서 초기화
  
- `bool begin(i2c_port_t i2c_num)`
  - 이미 초기화된 I2C 포트 사용

- `bool calibrate(uint16_t samples = 1000)`
  - 센서 캘리브레이션 (센서를 평평하게 놓고 실행)

### 데이터 읽기 함수

- `bool update()`
  - 센서 데이터 읽고 기울기/속도 계산 (주기적으로 호출)

- `bool readData(mpu6050_data_t* data)`
  - 가공된 센서 데이터 읽기 (m/s², °/s, °C)

- `bool readRaw(mpu6050_raw_data_t* data)`
  - 원시 센서 데이터 읽기 (16비트 정수값)

- `bool getOrientation(mpu6050_orientation_t* orientation)`
  - 기울기 각도 읽기 (pitch, roll, yaw)

- `bool getTilt(float* pitch, float* roll)`
  - pitch, roll 각도만 읽기

- `bool getVelocity(mpu6050_velocity_t* velocity)`
  - 추정 속도 읽기 (m/s)

- `float getTemperature()`
  - 온도 읽기 (°C)

### 설정 함수

- `void setGyroRange(uint8_t range)`
  - 자이로 범위: 0=±250°/s, 1=±500°/s, 2=±1000°/s, 3=±2000°/s

- `void setAccelRange(uint8_t range)`
  - 가속도계 범위: 0=±2g, 1=±4g, 2=±8g, 3=±16g

- `void setDLPF(uint8_t bandwidth)`
  - 디지털 필터: 0~6 (높을수록 낮은 대역폭)

- `void setFilterAlpha(float alpha)`
  - Complementary Filter 계수 (0.0~1.0, 기본: 0.98)

- `void resetVelocity()`
  - 속도 적분값 리셋

### 유틸리티 함수

- `bool isConnected()`
  - 센서 연결 확인

## 주의사항

### 이동 실측 시리얼 로그

`src/inc/debug_config.h`의 `MOTION_DIAGNOSTICS`가 켜져 있으면 시리얼 모니터(115200 baud)에
`[MOTION_IMU]` 가속도(m/s², 중력 포함)와 각속도(deg/s), `[MOTION_RPM]` 0x5B8 좌우 RPM이
각각 최대 초당 5회 출력됩니다. `ms`는 부팅 후 경과 시간입니다. IMU 읽기 오류는
`read_error`로 표시하며, RPM 로그가 없으면 유효한 수신값이 없는 것입니다.
정차·진동·이동 조건별로 기록해 장착 축과 임계값을 결정하고, 시험 후 매크로를 주석 처리하세요.
이 로그는 비상정지를 수행하지 않으며 IMU만으로 등속 이동을 보장하여 감지할 수 없습니다.

1. **캘리브레이션**: 센서를 **평평하고 안정적인 곳**에 놓고 `calibrate()` 실행
2. **속도 추정**: 가속도 적분으로 계산하므로 **시간에 따라 오차 누적됨**
3. **Yaw 각도**: 자력계 없이는 드리프트 발생 (참고용)
4. **전원**: 3.3V 전원 사용 (5V 인가 시 손상 가능)

## 라이선스

MIT License
