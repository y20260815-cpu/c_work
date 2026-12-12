#ifndef REMOTE_LED_H
#define REMOTE_LED_H

#include <Arduino.h>
#define LED_RED 27  // GPIO 27 (내장 LED)
#define LED_GREEN 14

class RemoteLED {
 public:
  RemoteLED();

  // 초기화
  // void begin();

  // LED 제어 (개별 색상)
  void onRed();
  void offRed();
  void toggleRed();
  void setRed(bool state);

  void onGreen();
  void offGreen();
  void toggleGreen();
  void setGreen(bool state);

  // 기존 단일-LED 호환용 (기본 RED에 적용)
  void on() { onRed(); }
  void off() { offRed(); }
  void toggle() { toggleRed(); }
  void set(bool state) { setRed(state); }

  // 깜빡임 (개별)
  void blinkRed(unsigned long duration = 100);
  void blinkGreen(unsigned long duration = 100);
  void blinkTimesRed(uint8_t times, unsigned long duration = 100);
  void blinkTimesGreen(uint8_t times, unsigned long duration = 100);

  // Compatibility: original methods that acted on the single (RED) LED
  void blink(unsigned long duration = 100);
  void blinkTimes(uint8_t times, unsigned long duration = 100);

  // 상태 표시 (편의 함수: success/error/transmit 등)
  void showSuccess();       // 예: green 2회
  void showError();         // 예: red 3회
  void showTransmitting();  // 예: green 1회

  // PWM 밝기 제어 (개별, 옵션)
  void setBrightnessRed(uint8_t brightness);    // 0-255
  void setBrightnessGreen(uint8_t brightness);  // 0-255
  void setBrightness(uint8_t brightness) { setBrightnessRed(brightness); }

  // 상태 확인
  bool isRedOn();
  bool isGreenOn();
  bool isOn();  // compatibility: any LED on

  // 자동 업데이트 (loop에서 호출)
  void update();

 private:
  struct LedState {
    bool currentState;
    bool blinkActive;
    uint8_t blinkCount;
    uint8_t blinkRemaining;
    unsigned long blinkDuration;
    unsigned long lastBlinkTime;
    uint8_t brightness;
  };

  LedState red;
  LedState green;

  void startBlink(LedState& led, uint8_t times, unsigned long duration);
};

#endif  // REMOTE_LED_H
