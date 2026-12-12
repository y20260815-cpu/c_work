// clang-format off
#include "buzzer.h"

static const char* TAG = "Buzzer";
static Buzzer _gBuzzer;
Buzzer* pBuzzer = &_gBuzzer;

Buzzer::Buzzer()
  : pca9555_(nullptr), initialized_(false), buzzerState_(false),
    lastToggleTime_(0), _beepPeriod(0), _beepEndMs(0) {}

Buzzer::~Buzzer() {}

esp_err_t Buzzer::begin(Pca9555Driver* pca9555) {
  if (!pca9555) {
    printf("%s: PCA9555 pointer is null\n", TAG);
    return ESP_ERR_INVALID_ARG;
  }
  if (!pca9555->isInitialized()) {
    printf("%s: PCA9555 not initialized\n", TAG);
    return ESP_ERR_INVALID_STATE;
  }
  pca9555_ = pca9555;

  esp_err_t err = pca9555_->setPinMode(BUZZER_PIN, false);
  if (err != ESP_OK) { printf("%s: setPinMode failed: %d\n", TAG, err); return err; }

  err = pca9555_->writePin(BUZZER_PIN, false);
  if (err != ESP_OK) { printf("%s: writePin failed: %d\n", TAG, err); return err; }

  initialized_    = true;
  buzzerState_    = false;
  lastToggleTime_ = millis();
  _beepPeriod     = 0;
  _beepEndMs      = 0;

  printf("%s: Initialized (pin %d)\n", TAG, BUZZER_PIN);
  return ESP_OK;
}

void Buzzer::applyOutput_(bool on) {
  if (!initialized_ || !pca9555_) return;
  pca9555_->writePin(BUZZER_PIN, on);
  buzzerState_ = on;
}

// ── 비프 요청 세팅 (alarm 태스크에서 호출) ───────────────────────────────────
void Buzzer::beepOn(uint16_t period, uint32_t durationMs) {
  if (period == 0) { beepOff(); return; }
  _beepPeriod = period;
  _beepEndMs  = (durationMs == UINT32_MAX) ? UINT32_MAX : (millis() + durationMs);
}

// ── 비프 요청 해제 (alarm 태스크에서 호출) ── 하드웨어는 건드리지 않음 ─────────
void Buzzer::beepOff() {
  _beepPeriod = 0;
  _beepEndMs  = 0;
}

// ── 하드웨어 제어 루프 (5ms 주기 ─ 유일한 hardware write 경로) ──────────────
void Buzzer::beepLoop() {
  if (!initialized_) return;

  uint32_t now    = millis();
  uint16_t period = _beepPeriod;   // volatile read (atomic on 32-bit MCU)
  bool     active = (period > 0) &&
                    (_beepEndMs == UINT32_MAX || now < _beepEndMs);

  if (!active) {
    // 비프 요청 없음 or timeout 만료 -> 하드웨어 OFF 보장
    if (buzzerState_) applyOutput_(false);
    return;
  }

  // 100ms ON / (period - 100ms) OFF 토글
  uint32_t elapsed = now - lastToggleTime_;
  uint32_t offTime = (period > BEEP_ON_TIME) ? (period - BEEP_ON_TIME) : BEEP_ON_TIME;
  if (buzzerState_) {
    if (elapsed >= BEEP_ON_TIME) { applyOutput_(false); lastToggleTime_ = now; }
  } else {
    if (elapsed >= offTime)      { applyOutput_(true);  lastToggleTime_ = now; }
  }
}

bool Buzzer::isActive() const {
  return (_beepPeriod > 0) &&
         (_beepEndMs == UINT32_MAX || millis() < _beepEndMs);
}
