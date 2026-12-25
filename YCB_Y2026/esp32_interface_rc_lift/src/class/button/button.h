#ifndef BUTTON_H
#define BUTTON_H

#include <Arduino.h>

#include "../../inc/typedef.h"
#include "../pca9555_driver/Pca9555Driver.h"
#include "I2C.h"

// 버튼 상태 구조체
struct ButtonState {
  uint8_t id;
  bool isPressed;
  bool wasPressed;
  unsigned long pressTime;
  unsigned long releaseTime;
  bool longPressHandled;
  unsigned long lastRepeatTime;
};

// 버튼 이벤트 타입
enum ButtonEvent {
  BUTTON_NONE = 0,
  BUTTON_PRESSED,
  BUTTON_RELEASED,
  BUTTON_LONG_PRESS,
  BUTTON_DOUBLE_CLICK
};

// 버튼 이벤트 정보
struct ButtonEventInfo {
  uint8_t buttonId;
  ButtonEvent event;
  unsigned long duration;
};


class button {
 public:
  button();
  button(I2C* i2c);
  ~button();

  // 초기화
  bool begin();
  // 초기화: PCA9555 expander 사용 (single-call initializer)
  bool begin(Pca9555Driver* expander);
  bool begin(i2c_port_t i2c_port, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz = 400000,
             uint8_t device_addr = 0x21);

  // 버튼 스캔
  void scan();
  bool getBrakeReleaseInputs(BUTTON_STATE& state);
  // (debugPrintExpanderStatus removed)

  // 버튼 상태 확인
  bool isButtonPressed(uint8_t buttonId);
  bool wasButtonJustPressed(uint8_t buttonId);
  bool wasButtonJustReleased(uint8_t buttonId);
  // 버튼이 실제로 눌린 시각(debounce 처리 후) 반환
  unsigned long getButtonPressTime(uint8_t buttonId);

  // 이벤트 처리
  bool hasEvent();
  ButtonEventInfo getEvent();

  // 핸들러 설정
  void setHandlers();

  // 버튼 이벤트 자동 처리
  void processEvents();

  // 설정
  void setDebounceTime(unsigned long ms);
  void setLongPressTime(unsigned long ms);
  void setDoubleClickTime(unsigned long ms);

  // 버튼 조합 확인
  bool areButtonsPressed(uint8_t btn1, uint8_t btn2, uint8_t btn3);
  void arbitrateInput(uint8_t isLocal, uint8_t buttonId,  bool pressed);
  // PCA9555 expander 접근
  Pca9555Driver* getExpander() const { return pExpander; }
  Pca9555Driver* getPca9555() const { return pExpander; }
  //BUTTON_STATE button_status;

 private:
  ButtonState buttons[BUTTON_COUNT];
  ButtonEventInfo eventQueue[20];
  uint8_t eventQueueHead;
  uint8_t eventQueueTail;

  // 타이밍 설정
  unsigned long debounceTime;
  unsigned long longPressTime;
  unsigned long doubleClickTime;

  // PCA9555 expander 핀 매핑 (PCA9555 핀 0..15)
  static const uint8_t EXP_PIN_BTN_SELECT = 0;  // IOI_0
  static const uint8_t EXP_PIN_BTN_DOWN = 1;    // IOI_1
  static const uint8_t EXP_PIN_BTN_RIGHT = 2;   // IOI_2
  static const uint8_t EXP_PIN_BTN_LEFT = 3;    // IOI_3
  static const uint8_t EXP_PIN_BTN_UP = 4;      // IOI_4
  // Additional expander pins for extended buttons
  static const uint8_t EXP_PIN_BTN_5 = 5;  // IOI_5
  static const uint8_t EXP_PIN_BTN_6 = 6;  // IOI_6
  static const uint8_t EXP_PIN_BTN_7 = 7;  // IOI_7
  static const uint8_t EXP_PIN_BTN_8 = 8;  // IOI_8
  static const uint8_t EXP_PIN_BTN_9 = 9;  // IOI_9

  uint8_t lastButtonState;

  // 핸들러 객체 포인터
  // RemoteLCD* pLcd;
  // RemoteESPNow* pEspNow;
  // RemoteCANCom* pCanCom;
  // I2C GPIO expander (optional)
  Pca9555Driver* pExpander = nullptr;
  // If RemoteButton created/owns the expander, keep pointer here for cleanup
  Pca9555Driver* ownedExpander = nullptr;
  // Cached expander port values (bit = 1 -> HIGH)
  uint16_t lastExpanderPorts;
  // Previous value to detect changes and reduce logging noise
  uint16_t prevExpanderPorts;
  // Scan counter and logging interval to throttle expander prints
  uint32_t scanCounter;
  uint16_t expanderLogInterval;
  bool fnrNeutralObserved;
  portMUX_TYPE brakeInputMux = portMUX_INITIALIZER_UNLOCKED;
  BUTTON_STATE brakeInputState = {};
  uint32_t brakeInputTime = 0;
  bool brakeInputValid = false;

  // 설정 모드 진입용
  unsigned long tripleButtonPressStart;
  bool settingsModeRequested;
  bool pairingModeRequested;    // set when combo held long enough for pairing (3s)
  bool selectPairingRequested;  // set when single SELECT held long enough (5s) for pairing

  // 내부 함수
  void addEvent(ButtonEventInfo event);
  bool readButton(uint8_t buttonId);
  void processButton(uint8_t buttonId);
  // Process button using already-read raw state (avoids extra I2C reads)
  void processButtonState(uint8_t buttonId, bool currentState);
  uint8_t getPinForButton(uint8_t buttonId);

  // 이벤트 핸들러
  void handleButtonPressed(uint8_t buttonId);
  void handleButtonReleased(uint8_t buttonId);
  void handleButtonLongPress(uint8_t buttonId);
  void checkSettingsModeCombo();
};

#endif  // BUTTON_H
