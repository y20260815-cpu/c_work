#ifndef BUZZER_H
#define BUZZER_H

#include <stdint.h>
#include <Arduino.h>
#include "../pca9555_driver/Pca9555Driver.h"
#include "I2C.h"
#include "esp_err.h"

/**
 * Buzzer Controller — event-driven / beepLoop-authoritative design
 *
 * 동작 원리:
 *   - alarm 소스는 beepOn(period) / beepOff() 로 "원하는 상태"만 세팅
 *   - beepLoop() 가 매 5ms 호출되어 _beepPeriod 확인 후 하드웨어를 제어
 *   - beepOff() 는 하드웨어를 직접 건드리지 않음 → race condition 없음
 *
 * 비프 주기: 100ms ON / (period - 100ms) OFF
 * duration  : UINT32_MAX → beepOff() 호출 전까지 무한 반복
 */
class Buzzer {
public:
  Buzzer();
  ~Buzzer();

  esp_err_t begin(Pca9555Driver* pca9555);

  // ── 비프 요청 API (alarm 태스크 / UI 태스크에서 호출) ────────────────────
  // period     : 1주기 (ms). 100ms ON + (period-100)ms OFF
  // durationMs : 울릴 총 시간. UINT32_MAX = beepOff() 호출 전까지 무한
  void beepOn (uint16_t period, uint32_t durationMs = UINT32_MAX);
  void beepOff();            // 요청 해제 — 하드웨어는 beepLoop()가 끔

  // ── 하드웨어 제어 (5ms 루프에서만 호출) ──────────────────────────────────
  void beepLoop();           // 유일한 hardware write 경로

  bool isActive()      const;
  bool isInitialized() const { return initialized_; }

private:
  void applyOutput_(bool on);

  Pca9555Driver* pca9555_;
  bool           initialized_;
  bool           buzzerState_;
  uint32_t       lastToggleTime_;

  // 비프 요청 (alarm 쪽에서 세팅, beepLoop 에서만 읽어 하드웨어 제어)
  volatile uint16_t _beepPeriod;  // 0 = 비프 없음
  volatile uint32_t _beepEndMs;   // UINT32_MAX = 무한, 0 = 즉시 종료

  static const uint8_t      BUZZER_PIN   = 10;
  static constexpr uint32_t BEEP_ON_TIME = 100;  // ms
};

// Global pointer
extern Buzzer* pBuzzer;

#endif  // BUZZER_H
