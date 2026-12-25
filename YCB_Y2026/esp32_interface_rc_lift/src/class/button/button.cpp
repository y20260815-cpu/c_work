#include "button.h"
#include "../../inc/extern.h"
#include "../pca9555_driver/Pca9555Driver.h"
#include "../lcd/menu_setting/menu_setting.h"

static button _gButton;
button* pButton = &_gButton;

button::button() {
  debounceTime = 50;      // 50ms 디바운스
  longPressTime = 1000;   // 1초 롱프레스
  doubleClickTime = 300;  // 300ms 더블클릭

  eventQueueHead = 0;
  eventQueueTail = 0;
  lastButtonState = 0x3F;  // 5개 버튼 릴리스 상태 (풀업)

  pExpander = nullptr;
  lastExpanderPorts = 0xFFFF;
  prevExpanderPorts = 0xFFFF;
  scanCounter = 0;
  expanderLogInterval = 10;  // print once every 10 scans if unchanged
  fnrNeutralObserved = false;

  tripleButtonPressStart = 0;
  settingsModeRequested = false;
  pairingModeRequested = false;
  selectPairingRequested = false;

  // 버튼 상태 초기화
  for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
    buttons[i].id = i;
    buttons[i].isPressed = false;
    buttons[i].wasPressed = false;
    buttons[i].pressTime = 0;
    buttons[i].releaseTime = 0;
    buttons[i].longPressHandled = false;
    buttons[i].lastRepeatTime = 0;
  }
}

button::button(I2C* i2c) : button() {
  // Initialize PCA9555 expander with provided I2C instance
    if (i2c) {
    //button_status.u16=0;
    //Serial.printf("button: Creating PCA9555 with I2C (initialized=%d)\n", i2c->isInitialized());
    pExpander = new Pca9555Driver(0x21);
    ownedExpander = pExpander;
    esp_err_t ret = pExpander->begin(i2c, 0x21);
    if (ret == ESP_OK) {
      Serial.println("button: PCA9555 initialized via I2C");
    } else {
      Serial.printf("button: PCA9555 init failed with error: %s (will retry in background)\n",  esp_err_to_name(ret));
    }
  } else {   Serial.println("button: I2C instance is NULL!");
  }
}

button::~button() {
  if (ownedExpander) {
    if (ownedExpander->isInitialized())
      ownedExpander->end();
    delete ownedExpander;
    ownedExpander = nullptr;
  }
}

// bool RemoteButton::begin() {
//     printf("GPIO 버튼 핀 사용 안함 - PCA9555 expander 사용 권장\r\n");
//     return true;
// }

// 초기화: PCA9555 expander 사용
bool button::begin(Pca9555Driver* expander) {
  if (!expander)
    return false;
  if (!expander->isInitialized()) {
    printf("PCA9555 not initialized\r\n");
    return false;
  }
  // assign only after confirmed initialized
  pExpander = expander;

  // Configure PCA9555: IOI0..IOI9 (pins 0..9) as inputs, IOO0..IOO5 (pins 10..15) as outputs
  // 16-bit config: 1 = input, 0 = output. Bits 0..9 = 1 -> mask = 0x03FF
  uint16_t configMask = 0x03FF;
  if (pExpander->configurePorts(configMask) == ESP_OK) {
    Serial.printf("PCA9555: configured ports mask=0x%04X\r\n", (unsigned int)configMask);
  } else {
    Serial.printf("PCA9555: configurePorts failed mask=0x%04X\r\n", (unsigned int)configMask);
  }

  printf("PCA9555 버튼 초기화 완료 (expander)\r\n");
  printf("버튼 매핑 (expander):\r\n");
  printf("  SELECT: EXP %d\r\n", EXP_PIN_BTN_SELECT);
  printf("  DOWN: EXP %d\r\n", EXP_PIN_BTN_DOWN);
  printf("  RIGHT: EXP %d\r\n", EXP_PIN_BTN_RIGHT);
  printf("  LEFT: EXP %d\r\n", EXP_PIN_BTN_LEFT);
  printf("  UP: EXP %d\r\n", EXP_PIN_BTN_UP);

  return true;
}

// Single-call initializer: create and initialize PCA9555, then attach
bool button::begin(i2c_port_t i2c_port, gpio_num_t sda_pin, gpio_num_t scl_pin, uint32_t freq_hz,  uint8_t device_addr) {
  // if already have an expander assigned, refuse
  if (pExpander)   return false;

  Pca9555Driver* drv = new Pca9555Driver(device_addr);
  esp_err_t ret = drv->begin(i2c_port, sda_pin, scl_pin, freq_hz);
  if (ret != ESP_OK) {
    //Serial.printf("RemoteButton: PCA9555 begin failed: %d\r\n", (int)ret);
    delete drv;
    return false;
  }

  // Configure PCA9555: IOI0..IOI9 (pins 0..9) as inputs, IOO0..IOO5 (pins 10..15) as outputs
  uint16_t configMask = 0x03FF;  // bits 0..9 = inputs
  if (drv->configurePorts(configMask) == ESP_OK) {
    Serial.printf("PCA9555: OK configured ports mask=0x%04X\r\n", (unsigned int)configMask);
  } else {
    //Serial.printf("PCA9555: Fail configurePorts failed mask=0x%04X\r\n", (unsigned int)configMask);
  }
  // attach and take ownership
  ownedExpander = drv;
  pExpander = drv;

 // Serial.println("RemoteButton: PCA9555 initialized and attached (owned)");
  return true;
}


void button::scan() {
  // Debug: print scan timestamp and raw button states with concise expander status
  uint16_t _u16=0;
  unsigned long now = millis();
  pRelay->ADC_Read();  // adc read (pRelay는 항상 유효한 전역 인스턴스)
  if (pExpander) {
    if (pExpander->isInitialized()) {
       //Serial.printf("RemoteButton: scan @ %lu [EXP:ON]\r\n", now);
    }  
  } 
  // If expander present and initialized, read all ports once to avoid multiple I2C transactions
  if (pExpander && pExpander->isInitialized()) 
  {
    esp_err_t readResult = pExpander->readPorts(&lastExpanderPorts);
    if (readResult != ESP_OK) {
      printf("PCA9555: Failed to read ports: %s\r\n", esp_err_to_name(readResult));
      lastExpanderPorts = 0xFFFF;
    }
    scanCounter++;
    if (lastExpanderPorts != prevExpanderPorts || (scanCounter % expanderLogInterval) == 0) {
      // Serial.printf("RemoteButton: expander ports=0x%04X\r\n", (unsigned int)lastExpanderPorts);
      prevExpanderPorts = lastExpanderPorts;
    }

    // Process buttons using expander data
    _u16=0;
    for (uint8_t i = 0; i < BUTTON_COUNT; i++) {
      uint8_t pin = getPinForButton(i);
      bool bit = (lastExpanderPorts >> pin) & 0x1;
      bool raw = !bit;  // expander: LOW (0) = pressed
      bool prevBit = (prevExpanderPorts >> pin) & 0x1;
      if (bit != prevBit) {
        printf(" pExpander btn %d raw=%d (pin %d)\r\n", i, (int)raw, pin);
      }
      if (raw) _u16 |= (1<<i);
      processButtonState(i, raw);
    }
    if ((_u16 & 0x03u) == 0) {
      fnrNeutralObserved = true;
    }
    gVehicleStatus.fnrDriveStandby = !fnrNeutralObserved;
    // ── 스위치모드: 리매핑 불필요 ──────────────────────────────
    // BUTTON_STATE 비트가 IOI 포트에 직접 대응 (하드웨어 직접매핑)
    //   IOI_0(BTN_SELECT) → bit0 → ff        (전진 스위치)
    //   IOI_1(BTN_DOWN)   → bit1 → rr        (후진 스위치)
    //   IOI_2(BTN_RIGHT)  → bit2 → left      (좌회전 스위치)
    //   IOI_3(BTN_LEFT)   → bit3 → right     (우회전 스위치)
    //   IOI_4(BTN_UP)     → bit4 → emergency (비상정지 NC스위치: 눌림=정상=1, 열림=비상=0)
    //   IOI_6 → 전자브레이크 해제, IOI_7 → 설정
    // ─────────────────────────────────────────────────────────
    gVehicleStatus.button_status.u16=_u16;
    portENTER_CRITICAL(&brakeInputMux);
    brakeInputState.u16 = _u16;
    brakeInputTime = millis();
    brakeInputValid = (readResult == ESP_OK);
    portEXIT_CRITICAL(&brakeInputMux);
    //printf("button_status.u16=0x%04X\r\n",gVehicleStatus.button_status.u16);
  }
  // If PCA9555 not initialized, skip button scanning (retry task will initialize it)
  // 설정 모드 콤보 확인
  checkSettingsModeCombo();
}

bool button::getBrakeReleaseInputs(BUTTON_STATE& state) {
  portENTER_CRITICAL(&brakeInputMux);
  state = brakeInputState;
  const uint32_t sampledAt = brakeInputTime;
  const bool valid = brakeInputValid;
  portEXIT_CRITICAL(&brakeInputMux);
  return valid && (uint32_t)(millis() - sampledAt) <= 100U;
}

// Process button using already-read raw state (avoids extra I2C reads when using expander)
void button::processButtonState(uint8_t buttonId, bool currentState) {
  if (buttonId >= BUTTON_COUNT)    return;

  ButtonState& btn = buttons[buttonId];
  unsigned long now = millis();

  // Auto-repeat timing (ms)
  const unsigned long REPEAT_INITIAL_DELAY = 300;  // delay before first repeat
  const unsigned long REPEAT_INTERVAL = 100;       // interval between repeats

  // 이전 상태 저장
  btn.wasPressed = btn.isPressed;

  // 디바운싱
  if (currentState != btn.isPressed) {
    unsigned long timeSinceChange = btn.isPressed ? (now - btn.pressTime) : (now - btn.releaseTime);

    if (timeSinceChange >= debounceTime) {
      btn.isPressed = currentState;

      if (btn.isPressed) {
        // 버튼 눌림
        btn.pressTime = now;
        btn.longPressHandled = false;
        btn.lastRepeatTime = now;  // reset repeat timer
        // Emit BUTTON_PRESSED immediately so handlers can react to press.
        ButtonEventInfo pressEvent;
        pressEvent.buttonId = buttonId;
        pressEvent.duration = 0;
        pressEvent.event = BUTTON_PRESSED;
        addEvent(pressEvent);

      } else {
        // 버튼 릴리스
        btn.releaseTime = now;
        unsigned long pressDuration = now - btn.pressTime;

        ButtonEventInfo event;
        event.buttonId = buttonId;
        event.duration = pressDuration;

        // Do not emit a separate long-press event; always emit release
        // event on release. Auto-repeat while pressed is handled below.
        event.event = BUTTON_RELEASED;
        addEvent(event);
      }
    }
  }
  // Auto-repeat: while button held, emit repeated BUTTON_PRESSED events
  if (btn.isPressed && btn.wasPressed) {
    unsigned long held = now - btn.pressTime;
    if (held >= REPEAT_INITIAL_DELAY) {
      if ((now - btn.lastRepeatTime) >= REPEAT_INTERVAL) {
        ButtonEventInfo rep;
        rep.buttonId = buttonId;
        rep.event = BUTTON_PRESSED;
        rep.duration = held;
        addEvent(rep);
        btn.lastRepeatTime = now;
      }
    }
  }
  // 단독 SELECT 버튼을 계속 누르고 있을 때 5초 이상이면 페어링 모드 진입
  if (btn.isPressed && btn.wasPressed) {
    unsigned long held = now - btn.pressTime;
    if (buttonId == BTN_SELECT && held >= 5000 && !selectPairingRequested) {
      selectPairingRequested = true;
      printf("=== SELECT held >=5s (mode=%d) -> requesting pairing (while pressed) ===\r\n", (int)gVehicleStatus.mode);
      
      // ✅ 페어링은 무선 리모컨 모드에서만 허용 (유선 리모컨은 수신부이므로 제외)
      if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
        if (pTaskManager) {
          pTaskManager->notifyComboPairingEnter();
        }
      } else {
        printf("=== SELECT long-press ignored: pairing only available in RF_REMOCON mode ===\r\n");
      }
    }
  }
}

bool button::isButtonPressed(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT)  return false;
  return buttons[buttonId].isPressed;
}

bool button::wasButtonJustPressed(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT)   return false;

  ButtonState& btn = buttons[buttonId];
  bool result = btn.isPressed && !btn.wasPressed;
  return result;
}

bool button::wasButtonJustReleased(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT)  return false;

  ButtonState& btn = buttons[buttonId];
  bool result = !btn.isPressed && btn.wasPressed;

  return result;
}

unsigned long button::getButtonPressTime(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT) return 0;
  return buttons[buttonId].pressTime;
}

bool button::hasEvent() { return eventQueueHead != eventQueueTail; }

ButtonEventInfo button::getEvent() {
  ButtonEventInfo event = {0, BUTTON_NONE, 0};

  if (hasEvent()) {
    event = eventQueue[eventQueueHead];
    eventQueueHead = (eventQueueHead + 1) % 20;
  }

  return event;
}

void button::setDebounceTime(unsigned long ms) { debounceTime = ms; }
void button::setLongPressTime(unsigned long ms) { longPressTime = ms; }
void button::setDoubleClickTime(unsigned long ms) { doubleClickTime = ms; }

void button::addEvent(ButtonEventInfo event) {
  uint8_t nextTail = (eventQueueTail + 1) % 20;

  // 큐가 가득 차지 않았으면 추가
  if (nextTail != eventQueueHead) {
    eventQueue[eventQueueTail] = event;
    eventQueueTail = nextTail;
  }
}

bool button::readButton(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT)
    return false;
  uint8_t pin = getPinForButton(buttonId);
  // If using expander, read via I2C expander; LOW = pressed (assume same polarity)
  if (pExpander && pExpander->isInitialized()) {
    // Debug: log expander read to check I2C health
    // Serial.printf("RemoteButton: expander read pin %d\r\n", pin);
    bool val = pExpander->readPin(pin);
    // Serial.printf("RemoteButton: expander pin %d raw=%d => pressed=%d\r\n", pin, (int)val,
    // (int)!val);
    return !val;
  }

  // Fallback: direct GPIO
  return digitalRead(pin) == LOW;
}

uint8_t button::getPinForButton(uint8_t buttonId) {
  switch (buttonId) {
    case BTN_SELECT:  return pExpander ? EXP_PIN_BTN_SELECT : 0;
    case BTN_DOWN:    return pExpander ? EXP_PIN_BTN_DOWN : 0;
    case BTN_RIGHT:   return pExpander ? EXP_PIN_BTN_RIGHT : 0;
    case BTN_LEFT:    return pExpander ? EXP_PIN_BTN_LEFT : 0;
    case BTN_UP:      return pExpander ? EXP_PIN_BTN_UP : 0;
    case BTN_5:       return pExpander ? EXP_PIN_BTN_5 : 0;
    case BTN_6_BRAKE_RELEASE: return pExpander ? EXP_PIN_BTN_6 : 0;
    case BTN_7_SETUP:      return pExpander ? EXP_PIN_BTN_7 : 0;
    case BTN_8:       return pExpander ? EXP_PIN_BTN_8 : 0;
    case BTN_9:       return pExpander ? EXP_PIN_BTN_9 : 0;
    default:
      return 0;
  }
}

bool button::areButtonsPressed(uint8_t btn1, uint8_t btn2, uint8_t btn3) {
  if (pExpander) {
    uint8_t p1 = getPinForButton(btn1);
    uint8_t p2 = getPinForButton(btn2);
    uint8_t p3 = getPinForButton(btn3);
    bool b1 = !((lastExpanderPorts >> p1) & 0x1);
    bool b2 = !((lastExpanderPorts >> p2) & 0x1);
    bool b3 = !((lastExpanderPorts >> p3) & 0x1);
    return b1 && b2 && b3;
  }

  return readButton(btn1) && readButton(btn2) && readButton(btn3);
}

void button::checkSettingsModeCombo() {
  // SELECT + LEFT + RIGHT 동시 누름 확인
  // printf("checkSettingsModeCombo SELECT + LEFT + RIGHT 동시 누름 확인\r\n");
  if (areButtonsPressed(BTN_SELECT, BTN_LEFT, BTN_RIGHT)) {
    // printf("SELECT + LEFT + RIGHT 동시 누름 \r\n");
    if (tripleButtonPressStart == 0) {
      tripleButtonPressStart = millis();
      pairingModeRequested = false;
    } else {
      unsigned long d = millis() - tripleButtonPressStart;
      // Long hold -> pairing (3 seconds)
      if (d >= 3000 && !pairingModeRequested) {
        pairingModeRequested = true;
        settingsModeRequested = false;
        //printf("=== 페어링 콤보(3초) 감지 ===\r\n");
        // if (pTaskManager) {
        //   pTaskManager->notifyComboPairingEnter();
        // }
      } else if (d >= 500 && !settingsModeRequested && !pairingModeRequested) {
        // 0.5초 이상 눌림 -> 설정 모드 진입
        settingsModeRequested = true;
        printf("=== 설정 모드 콤보 감지 ===\r\n");
        // Route to TaskManager so mode change and UI update happen in UI task
        if (pTaskManager) {
          pTaskManager->notifyComboSettingsEnter();
        }
      }
    }
  } else {
    tripleButtonPressStart = 0;
    if (settingsModeRequested) {
      settingsModeRequested = false;
    }
    if (pairingModeRequested) {
      pairingModeRequested = false;
    }
    // Also reset single-select pairing request if combo no longer held
    selectPairingRequested = false;
  }
}

void button::processButton(uint8_t buttonId) {
  if (buttonId >= BUTTON_COUNT)
    return;

  ButtonState& btn = buttons[buttonId];
  bool currentState = readButton(buttonId);
  unsigned long now = millis();

  // 이전 상태 저장
  btn.wasPressed = btn.isPressed;

  // 디바운싱
  if (currentState != btn.isPressed) {
    unsigned long timeSinceChange = btn.isPressed ? (now - btn.pressTime) : (now - btn.releaseTime);

    if (timeSinceChange >= debounceTime) {
      btn.isPressed = currentState;

      if (btn.isPressed) {
        // 버튼 눌림
        btn.pressTime = now;

        ButtonEventInfo event;
        event.buttonId = buttonId;
        event.event = BUTTON_PRESSED;
        event.duration = 0;
        addEvent(event);

        // printf("버튼 %d 누림\r\n", buttonId);

      } else {
        // 버튼 릴리스
        btn.releaseTime = now;
        unsigned long pressDuration = now - btn.pressTime;

        ButtonEventInfo event;
        event.buttonId = buttonId;
        event.duration = pressDuration;

        // 롱프레스 확인
        if (pressDuration >= longPressTime) {
          event.event = BUTTON_LONG_PRESS;
          // printf("버튼 %d 롱프레스\r\n", buttonId);
        } else {
          event.event = BUTTON_RELEASED;
          printf("버튼 %d 릴리스\r\n", buttonId);
        }

        addEvent(event);
      }
    }
  }

  // 롱프레스 체크 (버튼이 계속 눌려있는 경우)
  if (btn.isPressed && btn.wasPressed) {
    unsigned long pressDuration = now - btn.pressTime;

    // 롱프레스 시간 도달 시 한번만 이벤트 발생 (기존 롱프레스 동작)
    if (pressDuration >= longPressTime && pressDuration < longPressTime + 100) {
      ButtonEventInfo event;
      event.buttonId = buttonId;
      event.event = BUTTON_LONG_PRESS;
      event.duration = pressDuration;
      addEvent(event);

      printf("버튼 %d 롱프레스 감지\r\n", buttonId);
    }

    // 단독 SELECT(정지) 버튼을 5초 이상 누르면 즉시 페어링 모드 진입
    if (buttonId == BTN_SELECT && pressDuration >= 5000 && !selectPairingRequested) {
      selectPairingRequested = true;
      printf("=== SELECT held >=5s (mode=%d) -> requesting pairing (while pressed) ===\r\n",
             (int)gVehicleStatus.mode);
      
      // ✅ 페어링은 무선 리모컨 모드에서만 허용 (유선 리모컨은 수신부이므로 제외)
      if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
        if (pTaskManager) {
          pTaskManager->notifyComboPairingEnter();
        }
      } else {
        printf("=== SELECT long-press ignored: pairing only available in RF_REMOCON mode ===\r\n");
      }
    }
  }
}

// 핸들러 설정
void button::setHandlers() {}

// 이벤트 자동 처리
void button::processEvents() {
  while (hasEvent()) {
    ButtonEventInfo event = getEvent();

    switch (event.event) {
      case BUTTON_PRESSED:
        handleButtonPressed(event.buttonId);
        //printf("BUTTON_PRESSED: %d\r\n", event.buttonId);
        break;

      case BUTTON_RELEASED:
        // Always perform normal release handling (update action/UI)
        handleButtonReleased(event.buttonId);
        selectPairingRequested = false;
        //printf("BUTTON_RELEASED: %d\r\n", event.buttonId);
        break;

      case BUTTON_LONG_PRESS:
        handleButtonLongPress(event.buttonId);
        //printf("BUTTON_LONG_PRESS: %d\r\n", event.buttonId);
        break;

      default:
        break;
    }
  }
}

// 버튼 눌림 처리
void button::handleButtonPressed(uint8_t buttonId) {
  //printf("버튼 %d 눌림 - 일반 동작 처리\r\n", buttonId);

  // ── 셋업 메뉴 활성 중: 메뉴 조작 버튼 라우팅 ────────────────
  // BTN_LEFT/RIGHT(Turn키)  → 값 변경
  // BTN_5(크루즈키) 단누름  → 다음 항목(커서 아래)
  // ※ FNR키(BTN_UP/BTN_DOWN) 제외: emergency NC · RR 스위치 → 메뉴 입력 불사용
  if (gCfg.flag_button_state.drawing_setup) {
    switch (buttonId) {
      case BTN_LEFT:
      case BTN_RIGHT:
        gMenuSetting.input_button(buttonId, true);
        return;
      case BTN_5:  // 크루즈키 단누름 → 메뉴 다운
        gMenuSetting.input_button(BTN_DOWN, true);
        return;
      default:
        break;    // SELECT, SETUP 등은 아래 일반 처리
    }
  }
  // ────────────────────────────────────────────────────────────

  switch (gVehicleStatus.mode) {
    case YBCAR_LINE_REMOCON:
    case YBCAR_RF_REMOCON:
      // 스위치 모드: SwitchNavi가 button_status 직접 처리 → gKeyAction 불필요
      break;
    case YBCAR_SELECT:
      pTaskManager->notifyButtonStatus(buttonId, true);
      break;
    default:
      break;
  }
}

// 버튼 릴리스 처리
void button::handleButtonReleased(uint8_t buttonId) {
  //printf("버튼 %d 릴리스 - 일반 동작 처리\r\n", buttonId);

  // ── 셋업 메뉴 활성 중: Turn 버튼 릴리스는 무시 ────────────
  // ※ FNR키(BTN_UP/BTN_DOWN) 제외: 메뉴에서 사용 안 함
  if (gCfg.flag_button_state.drawing_setup) {
    switch (buttonId) {
      case BTN_LEFT:
      case BTN_RIGHT:
        return;   // 차량 제어로 흘려보내지 않음
      default:
        break;
    }
  }
  // ────────────────────────────────────────────────────────────

  switch (gVehicleStatus.mode) {
    case YBCAR_LINE_REMOCON:
    case YBCAR_RF_REMOCON:
      // 스위치 모드: SwitchNavi가 button_status 직접 처리 → gKeyAction 불필요
      break;
    case YBCAR_SELECT:
      pTaskManager->notifyButtonStatus(buttonId, false);
      break;
    default:
      break;
  }
}

// 버튼 롱프레스 처리
void button::handleButtonLongPress(uint8_t buttonId) {
  printf("버튼 %d 롱프레스 - 특수 기능 실행\r\n", buttonId);
  // Route long-press handling to TaskManager (UI task) so display/update happens
  //   if (pTaskManager) {
  //     pTaskManager->notifyButtonLongPress(buttonId);
  //   }
  switch (gVehicleStatus.mode) {
    case YBCAR_LINE_REMOCON:
    case YBCAR_RF_REMOCON:
      break;
    case YBCAR_SELECT:
      pTaskManager->notifyButtonLongPress(buttonId);
      break;
    default:
      break;
  }
}

// arbitrateInput: RF 리모컨(isLocal==0) 경로에서만 gKeyAction 설정
// 로컬 스위치 모드는 SwitchNavi::resolveAction()이 button_status를 직접 처리
void button::arbitrateInput(uint8_t isLocal, uint8_t buttonId, bool pressed)
{
  if (isLocal != 0) return;  // 로컬 스위치 모드: SwitchNavi에서 처리

  // RF 리모컨 경로
  BUTTON_STATE bs = gVehicleStatus.button_status;
  if (bs.ff == 0 && bs.rr == 0) {
    gKeyAction = pressed ? (KEY_ACTION)buttonId : MKEY_STOP;
  }
}
