# 클래스 구조 (현행)

이 문서는 현재 저장소의 `src/class` 폴더 기준으로 각 서브시스템의 역할과 핵심 파일을 요약합니다.

## 폴더 목록 (요약)

```
src/class/
├── lcd/               # smLCD: TFT 제어, 폰트, 백라이트
├── button/            # 버튼 스캔 + 이벤트 처리 (button.cpp/h)
├── led/               # 상태 LED (RemoteLED)
├── espnow/            # ESP-NOW 통신 래퍼 (RemoteESPNow)
├── espnowTask/        # ESP-NOW 관련 태스크 헬퍼
├── espCan/            # CAN(TWAI) 래퍼
├── pca9555_driver/    # PCA9555 I2C 확장입력 드라이버
├── taskManager/       # 태스크 및 UI 루프 실행기 (TaskManager)
├── ybRemocon/         # 리모컨 UI 및 화면 그리기 (ybRemocon)
├── ybSetting/         # 차량 설정(CAN) 로직
├── ybHub/             # 시스템 통합 허브
└── ros_bridge/        # ROS/microros 브리지
```

## 각 모듈 요약

- `lcd` (src/class/lcd)
    - 주요 파일: `smLCD.h`, `smLCD.cpp`, `font/`
    - 역할: Adafruit ILI9341 기반 TFT 초기화/제어, 한글/영문 렌더링, 백라이트 제어, `getTFT()` 제공

- `button` (src/class/button)
    - 주요 파일: `button.h`, `button.cpp`
    - 역할: 버튼 읽기/디바운스, 롱프레스/더블클릭, 이벤트 큐 제공

- `pca9555_driver` (src/class/pca9555_driver)
    - 주요 파일: `Pca9555Driver.h`, `Pca9555Driver.cpp`
    - 역할: PCA9555 I2C GPIO 확장칩 드라이버

- `espnow` (src/class/espnow)
    - 주요 파일: `RemoteESPNow.h`, `RemoteESPNow.cpp`
    - 역할: ESP-NOW 초기화, 송수신 API, 콜백 등록

- `espnowTask` (src/class/espnowTask)
    - 주요 파일: `EspNowTask.h`, `EspNowTask.cpp`
    - 역할: ESP-NOW 관련 장기 작업/상태 업데이트를 태스크로 분리

- `espCan` (src/class/espCan)
    - 주요 파일: `espCan.h`, `espCan.cpp`
    - 역할: TWAI(CAN) 초기화 및 송수신 래퍼

- `led` (src/class/led)
    - 주요 파일: `RemoteLED.h`, `RemoteLED.cpp`
    - 역할: 상태 LED 제어 및 표시 유틸리티

- `taskManager` (src/class/taskManager)
    - 주요 파일: `TaskManager.h`, `TaskManager.cpp`
    - 역할: FreeRTOS 태스크 생성/관리, UI 태스크(`uiTaskRunner`) 시작

- `ybRemocon` (src/class/ybRemocon)
    - 주요 파일: `ybRemocon.h`, `ybRemocon.cpp`
    - 역할: 메인 UI 그리기(`drawMainScreen()` 등), `tft` 포인터 사용 (주의: 초기화 시점 고려)

- `ybSetting` (src/class/ybSetting)
    - 주요 파일: `ybSetting.h`, `ybSetting.cpp`
    - 역할: 차량 설정 UI 및 CAN 연동 로직

- `ybHub` (src/class/ybHub)
    - 주요 파일: `ybHub.h`, `ybHub.cpp`
    - 역할: 서브시스템 간 데이터 중계/허브 로직

- `ros_bridge` (src/class/ros_bridge)
    - 주요 파일: `RosBridge.h`, `RosBridge.cpp`
    - 역할: microros/ROS 브리지 (필요 시 활성화)

## 초기화 순서 권장 (안정성)

1. `smLCD::begin()` — TFT + SPI 핀 매핑 먼저
2. PCA9555 초기화 (`Pca9555Driver::begin()`) — 버튼 입력 준비
3. `RemoteESPNow::begin()` — 통신 초기화
4. `TaskManager::start()` — UI 태스크 시작 (위 항목들이 준비된 후)

UI 코드가 TFT나 `tft` 포인터에 접근하기 전에 해당 자원이 초기화되었는지 검사하도록 방어 코드를 추가하는 것을 권장합니다.

## 변경/디버깅 히스토리 (간단)

- OTA 관련 LoadProhibited 패닉 추적 및 수정
- `tft` 널 초기화 및 `getTFT()`로 안전한 연결 추가
- `SPI.begin(...)`로 MOSI 핀 매핑을 명시적으로 설정
- 로컬 PlatformIO/Arduino 코어 재설치로 빌드 오류 해결
- `.clang-format`, `.vscode` 설정 추가

필요하면 각 모듈의 핵심 함수(예: `drawMainScreen`, `uiTaskRunner`)의 구현 위치로 더 자세한 링크를 추가해 드립니다.

```cpp
RemoteButton buttons;

void setup() {
    buttons.begin();
    buttons.setLongPressTime(1000);  // 1초 롱프레스
}

void loop() {
    buttons.scan();
    buttons.processEvents();  // 자동으로 이벤트 처리
}
```

### 버튼 핀 매핑 (PCA9555 I2C)
- I2C SDA: GPIO 21
- I2C SCL: GPIO 22
- PCA9555 주소: 0x20
- 버튼 0~11: IOI_0 ~ IOI_11 (12개)

## 💡 RemoteLED 클래스

### 주요 기능
```cpp
class RemoteLED {
public:
    void begin();
    void on();
    void off();
    void toggle();
    void blink(unsigned long onTime, unsigned long offTime);
    void blinkTimes(uint8_t count, unsigned long duration);
    void showSuccess();
    void showError();
    void update();
};
```

## 📡 RemoteESPNow 클래스

### 주요 기능
```cpp
class RemoteESPNow {
public:
    bool begin();
    void setReceiver(uint8_t* macAddress);
    void sendButtonPress(uint8_t buttonId);
    void sendButtonRelease(uint8_t buttonId);
    void sendButtonState(uint8_t buttonId, bool pressed);
    void setSendCallback(void (*callback)(bool));
    void setUpdateCallback(void (*callback)());
    void setReceiveCallback(void (*callback)(const uint8_t*, int));
    int getRSSI();
    void update();
};
```

## 🚗 YbCar 클래스

### 주요 기능
```cpp
class YbCar {
public:
    void begin(RemoteLCD* lcd, RemoteESPNow* espNow);
    void updateVehicleData(int speed, int direction, int battery, 
                          int motorTemp, int motorCurrent, int fetTemp);
    void updateDisplay();
    int getSpeed();
    int getDirection();
    int getBatteryLevel();
    int getMotorTemp();
    int getMotorCurrent();
    int getFetTemp();
    bool isConnected();
};
```

## ⚙️ YbCarDoctor 클래스

### 주요 기능
```cpp
class YbCarDoctor {
public:
    void begin(RemoteLCD* lcd, RemoteESPNow* espNow);
    void requestSettings();
    bool updateSettings(const VehicleSettings& settings);
    void handleSettingsMessage(const uint8_t* data, int len);
    void displaySettings();
    void displaySettingsMenu();
    
    // 16개 설정 항목 setter 함수들
    void setBatteryVoltage(int voltage);
    void setLimitCurrent(int current);
    void setLimitMotorTemp(int temp);
    // ... 등
};
```

### 차량 설정 구조
```cpp
struct VehicleSettings {
    int batteryVoltage;    // 48V (4800)
    int limitCurrent;      // 200A (20000)
    int limitMotorTemp;    // 90°C
    int limitFetTemp;      // 85°C
    int lowBattery;        // 23V (2300)
    int barityIm;          // 0=무한궤도, 1=바퀴
    int motor1Polarity;    // 0=정회전, 1=역회전
    int motor2Polarity;    // 0=정회전, 1=역회전
    int throttleOffset;    // 300
    int throttleInflec;    // 900
    int forward;           // 100%
    int backward;          // 80%
    int accel;             // 20
    int decel;             // 20
    int brakeDelay;        // 100
    int brakeRate;         // 10
};
```

## 🔧 main.cpp 통합

### 전체 흐름
```cpp
#include "class/lcd/RemoteLCD.h"
#include "class/button/RemoteButton.h"
#include "class/led/RemoteLED.h"
#include "class/espnow/RemoteESPNow.h"
#include "class/ybcar/YbCar.h"
#include "class/ybcarDoctor/YbCarDoctor.h"

RemoteLCD lcd;
RemoteButton buttons;
RemoteLED led;
RemoteESPNow espNow;
YbCar ybcar;
YbCarDoctor doctor;

void setup() {
    // LCD 초기화
    lcd.begin();
    lcd.drawMainScreen();
    
    // 버튼 초기화
    buttons.begin();
    buttons.setHandlers(&lcd, &espNow);
    
    // LED 초기화
    led.begin();
    led.blink(100, 100);
    
    // ESP-NOW 초기화
    espNow.begin();
    espNow.setReceiver(receiverAddress);
    espNow.setSendCallback(onSendComplete);
    espNow.setUpdateCallback(onStatusUpdate);
    espNow.setReceiveCallback(onDataReceived);
    
    // 차량 데이터 초기화
    ybcar.begin(&lcd, &espNow);
    
    // 차량 설정 초기화
    doctor.begin(&lcd, &espNow);
}

void loop() {
    buttons.scan();
    led.update();
    buttons.processEvents();
    espNow.update();
}
```

## 📐 설계 철학

### 1. 캡슐화
- LCD 관련 모든 기능은 `RemoteLCD` 클래스에
- 버튼 관련 모든 기능은 `RemoteButton` 클래스에
- main.cpp는 통합 로직만 담당

### 2. 직관적인 네이밍
- `RemoteLCD` - 리모컨의 LCD
- `RemoteButton` - 리모컨의 버튼
- 메서드 이름이 명확하게 (`showButtonStatus`, `drawMainScreen`)

### 3. 확장성
- 새로운 기능 추가가 쉬움
- 클래스 단위로 테스트 가능
- 다른 프로젝트에 재사용 가능

### 4. 폴더 구조
```
class/
├── lcd/           # LCD 관련 모든 파일
│   ├── RemoteLCD.h
│   └── RemoteLCD.cpp
├── button/        # 버튼 관련 모든 파일
│   ├── RemoteButton.h
│   └── RemoteButton.cpp
├── led/           # LED 관련
├── espnow/        # ESP-NOW 관련
├── ybcar/         # 차량 데이터 관련
└── ybcarDoctor/   # 차량 설정 관련
```

## 🔮 확장 가능한 기능

### LCD 클래스 확장
```cpp
// 메뉴 시스템 추가
void RemoteLCD::showMenu(MenuItem* items, uint8_t count);

// 그래프 그리기
void RemoteLCD::drawGraph(int* data, uint8_t count);

// 아이콘 표시
void RemoteLCD::drawIcon(Icon icon, uint16_t x, uint16_t y);
```

### 버튼 클래스 확장
```cpp
// 버튼 조합 지원
bool RemoteButton::areButtonsPressed(uint8_t btn1, uint8_t btn2);

// 제스처 인식
GestureType RemoteButton::detectGesture();

// 커스텀 이벤트
void RemoteButton::registerCustomEvent(CustomEventHandler handler);
```

## 📝 코딩 규칙

1. **클래스 이름**: PascalCase (예: `RemoteLCD`)
2. **메서드 이름**: camelCase (예: `showButtonStatus`)
3. **상수**: UPPER_CASE (예: `BUTTON_COUNT`)
4. **멤버 변수**: camelCase with prefix (예: `currentTextSize`)
5. **파일 이름**: 클래스 이름과 동일 (예: `RemoteLCD.h`, `RemoteLCD.cpp`)

## 📊 빌드 결과

- **RAM 사용량**: 13.6% (44,728/327,680 bytes)
- **Flash 사용량**: 60.8% (796,361/1,310,720 bytes)
- **빌드 시간**: ~7-30초
