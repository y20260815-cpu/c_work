// clang-format off
#include "TaskManager.h"
#include <Preferences.h>
#include <esp_system.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "../../inc/extern.h"
#include "../lcd/menu_setting/menu_setting.h"
#include "../lcd/main_menu/main_menu.h"   // ← gMainDisplay

static TaskManager _gTaskManager;
TaskManager* pTaskManager = &_gTaskManager;

// Fixed area for pairing messages moved to smLCD.h as #defines to make it available globally

TaskManager::TaskManager() {}
TaskManager::~TaskManager() {}

void TaskManager::pause() {
  _paused = true;
  Serial.println("TaskManager: paused (UI updates suspended)");
}

void TaskManager::resume() {
  _paused = false;
  Serial.println("TaskManager: resumed (UI updates enabled)");
}

bool TaskManager::isPaused() const { return _paused; }

void TaskManager::begin(smLCD* lcd, RemoteLED* led, button* button, class RemoteESPNow* espnow,
                        class espCan* cancom) {
  _lcd = lcd;
  _led = led;
  _button = button;
  _espnow = espnow;
  _cancom = cancom;

  // update globals used across the codebase
  pLCD = lcd;
  pButton = button;
  pCAN = cancom;

  // MenuSetting 에 LCD 포인터 주입
  gMenuSetting.setLCD(lcd);

  // MainDisplayDriver 에 LCD 포인터 주입
  gMainDisplay.setLCD(lcd);

  pTaskManager = this;
}

bool TaskManager::start() {
  BaseType_t rUi = xTaskCreatePinnedToCore(uiTaskRunner, "uiTask", 8192, this, 1, &_uiTaskHandle, 1);
  BaseType_t rCan = xTaskCreatePinnedToCore(canTaskRunner, "canTask", 4096, this, 2, &_canTaskHandle, 1);
  Serial.printf("TaskManager::start() ui=%d can=%d pdPASS=%d\r\n", (int)rUi, (int)rCan, (int)pdPASS);
  return (rUi == pdPASS) && (rCan == pdPASS);
}

void TaskManager::canTaskRunner(void* pv) {
  TaskManager* self = static_cast<TaskManager*>(pv);
  if (!self) vTaskDelete(NULL);

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(20);  // Jerk Ramp/CAN 명령 50Hz

  while (true) {
    vTaskDelayUntil(&lastWake, period);

    // OTA/일시정지 중에는 송신 중단
    if (otaInProgress || self->_paused) continue;

    // 유선 리모컨 모드에서만 주기 제어 송신
    if (gVehicleStatus.mode != YBCAR_LINE_REMOCON) continue;

    // 센서/알람 처리 + CAN 명령 송신을 UI 렌더링과 분리
    gAlarmMan.sensorUpdate();
    if (pCAN) pCAN->CAN_PUT_CommandEvt();
  }
}

void TaskManager::notifyButtonStatus(uint8_t buttonId, bool pressed) {
  printf("#@##########  %s: Button %d status: %s\r\n", __func__, buttonId, pressed ? "Pressed" : "Released");

  if (_menuActive) {
    if (pressed && (buttonId == BTN_UP || buttonId == BTN_DOWN)) 
    {
      handleMenuButton(buttonId, pressed); return;
    }

    if (buttonId == BTN_SELECT) {
      if (pressed) {
        _selectPressTime = millis();
        unsigned long now = millis();
        if (_lastSelectTime != 0 && (now - _lastSelectTime) <= 1500) {
          _selectCount = (_selectCount < 255) ? (_selectCount + 1) : 1;
        } else {
          _selectCount = 1;
        }
        _lastSelectTime = now;

        if (_selectCount >= 5) {
          switch (_menuIndex) {
            case 0: gVehicleStatus.mode = YBCAR_LINE_REMOCON; break;
            case 1:
            default:
              gVehicleStatus.mode = YBCAR_RF_REMOCON;
              break;
          }

          Preferences prefs;
          prefs.begin("ybcar", false);
          prefs.putUChar("mode", (uint8_t)gVehicleStatus.mode);
          prefs.end();

          if (pLCD) {
            const char* msg = "";
            uint16_t col = LCD_TEXT;
            switch (gVehicleStatus.mode) {
              case YBCAR_LINE_REMOCON:
                msg = "유선리모컨 선택";
                col = LCD_WARNING;
                break;
              case YBCAR_RF_REMOCON:
              default:
                msg = "무선리모컨 선택";
                col = LCD_WARNING;
                break;
            }
            int w = pLCD->draw16Length(msg, 2);
            int x = (SCREEN_WIDTH - w) / 2;
            if (x < 0)
              x = 0;
            pLCD->draw16String(x, 280, col, LCD_BG, msg, 2, 0);
            vTaskDelay(pdMS_TO_TICKS(600));
          }

          _selectCount = 0;
          _lastSelectTime = 0;
          _menuActive = false;
          vTaskDelay(pdMS_TO_TICKS(200));
          esp_restart();
          return;
        }
      } else {
        _selectPressTime = 0;
        return;
      }
    }

    return;
  }

  // Global SELECT x5 -> emergency ACTION_BISANG
  if (buttonId == BTN_SELECT && pressed) {
    unsigned long now = millis();
    if (_lastSelectTime != 0 && (now - _lastSelectTime) <= 1500) {
      _selectCount = (_selectCount < 255) ? (_selectCount + 1) : 1;
    } else {
      _selectCount = 1;
    }
    _lastSelectTime = now;

    if (_selectCount >= 5) {
      if (gVehicleStatus.vehicleStatus.vehicleAction != ACTION_BISANG) {
        gVehicleStatus.vehicleStatus.vehicleAction = ACTION_BISANG;
        if (gVehicleStatus.mode == YBCAR_LINE_REMOCON || gVehicleStatus.mode == YBCAR_RF_REMOCON) {
          gMainDisplay.showVehicleDirection(gVehicleStatus.vehicleStatus.vehicleAction);
        }
      }
      _selectCount = 0;
      _lastSelectTime = 0;
      return;
    }
  } else {
    _selectCount = 0;
    _lastSelectTime = 0;

    switch (gVehicleStatus.mode) {
      case YBCAR_LINE_REMOCON:
      case YBCAR_RF_REMOCON:
        break;
      default:   break;
    }
  }
}

void TaskManager::showModeSelectionMenu() {
  if (!pLCD) return;
  static int lastDrawnIndex = -1;
  YBCAR_MODE prevMode = gVehicleStatus.mode;
  if (!_menuActive) {
    switch (prevMode) {
      case YBCAR_LINE_REMOCON: _menuIndex = 0; break;
      case YBCAR_RF_REMOCON: _menuIndex = 1; break;
      default: _menuIndex = 0;  break;
    }
    _menuActive = true;
   //  gVehicleStatus.mode = YBCAR_SELECT;
    lastDrawnIndex = -1;
  }

  const char* items[2] = {"유선리모컨", "무선리모컨"};
  const uint8_t itemScale = 2;
  if (lastDrawnIndex == -1) {
    pLCD->clear();
    int titleW = pLCD->draw16Length("모드 선택", 2);
    int titleX = (SCREEN_WIDTH - titleW) / 2;
    if (titleX < 0)
      titleX = 0;
    pLCD->draw16String(titleX, 20, LCD_ACCENT, LCD_BG, "모드 선택", 2, 0);

    for (uint8_t i = 0; i < 2; ++i) {
      int w = pLCD->draw16Length(items[i], itemScale);
      int x = (SCREEN_WIDTH - w) / 2;
      if (x < 0)
        x = 0;
      uint16_t y = 70 + i * 50;
      uint16_t color = (i == _menuIndex) ? LCD_WARNING : LCD_TEXT;
      pLCD->draw16String(x, y, color, LCD_BG, items[i], itemScale, 0);
    }
    lastDrawnIndex = _menuIndex;
    return;
  }

  if (lastDrawnIndex == _menuIndex)
    return;

  if (lastDrawnIndex >= 0 && lastDrawnIndex < 2) {
    int w = pLCD->draw16Length(items[lastDrawnIndex], itemScale);
    int x = (SCREEN_WIDTH - w) / 2;
    if (x < 0)
      x = 0;
    uint16_t y = 70 + lastDrawnIndex * 50;
    pLCD->draw16String(x, y, LCD_TEXT, LCD_BG, items[lastDrawnIndex], itemScale, 0);
  }

  if (_menuIndex >= 0 && _menuIndex < 2) {
    int w = pLCD->draw16Length(items[_menuIndex], itemScale);
    int x = (SCREEN_WIDTH - w) / 2;
    if (x < 0)
      x = 0;
    uint16_t y = 70 + _menuIndex * 50;
    pLCD->draw16String(x, y, LCD_WARNING, LCD_BG, items[_menuIndex], itemScale, 0);
  }

  lastDrawnIndex = _menuIndex;
}

void TaskManager::handleMenuButton(uint8_t buttonId, bool pressed) {
  if (!pressed)  return;
  if (buttonId == BTN_UP) {
    if (_menuIndex == 0)
      _menuIndex = 1;
    else
      _menuIndex--;
    showModeSelectionMenu();
    return;
  } else if (buttonId == BTN_DOWN) {
    _menuIndex = (_menuIndex + 1) % 2;
    showModeSelectionMenu();
    return;
  }
}

void TaskManager::notifyButtonLongPress(uint8_t buttonId) {
  printf("#@# %s: Button %d long-press\r\n", __func__, buttonId);
  if (pLCD) {
    int w = pLCD->draw16Length("롱프레스!", 1);
    int x = (SCREEN_WIDTH - w) / 2;
    if (x < 0)
      x = 0;
    pLCD->draw16String(x, 170, 0xF800, LCD_BG, "롱프레스!", 1, 0);
    vTaskDelay(pdMS_TO_TICKS(500));
  }
}

void TaskManager::notifyComboSettingsEnter() {
  printf("=== SELECT+LEFT+RIGHT 콤보키 감지 - SELECT 모드로 전환 후 재시작 ===\r\n");
  
  // SELECT 모드로 변경
  gVehicleStatus.mode = YBCAR_SELECT;
  
  // Preferences에 SELECT 모드 저장
  Preferences prefs;
  prefs.begin("ybcar", false);
  prefs.putUChar("mode", (uint8_t)YBCAR_SELECT);
  prefs.end();
  
  if (pLCD) {
    pLCD->clear();
    const char* msg1 = "선택모드로";
    const char* msg2 = "전환합니다...";
    
    int w1 = pLCD->draw16Length(msg1, 2);
    int w2 = pLCD->draw16Length(msg2, 2);
    int x1 = (SCREEN_WIDTH - w1) / 2;
    int x2 = (SCREEN_WIDTH - w2) / 2;
    if (x1 < 0) x1 = 0;
    if (x2 < 0) x2 = 0;
    
    pLCD->draw16String(x1, (SCREEN_HEIGHT / 2) - 40, LCD_WARNING, LCD_BG, msg1, 2, 0);
    pLCD->draw16String(x2, (SCREEN_HEIGHT / 2) + 0, LCD_ACCENT, LCD_BG, msg2, 2, 0);
  }
  // LED 피드백
  if (pLED)  pLED->blinkTimesGreen(3, 100);
  vTaskDelay(pdMS_TO_TICKS(1500));
  // 시스템 재시작
  printf("재시작 중...\r\n");
  esp_restart();
}

void TaskManager::Check_PairingEnter() {
#ifdef OTA_WIFI_ONLY
  return;
#else
  // if (pEspNow && pYbRemocon) {
  bool pairing = pEspNow->isPairingActive();
  if (pairing) {
    // countdown (no LCD update)
  } else {
    // pairing stopped
  }
  //  }
#endif
}

void TaskManager::notifyComboPairingEnter() {
#ifdef OTA_WIFI_ONLY
  Serial.println("ESP-NOW pairing disabled in OTA WiFi-only build");
  return;
#else
  // User requested pairing via combo key (3s hold)
  Serial.println("Combo pairing requested: starting broadcast pairing...");
  // If pairing is already active, do not start again — show short notice and return
  if (!pEspNow || !pEspNow->isInitialized()) {
    Serial.println("ESP-NOW not initialized - cannot start pairing");
    return;
  }

  if (pLCD) {
    const char* msg = "페어링:";
    pLCD->fillRect(PAIRING_AREA_X, PAIRING_AREA_Y, PAIRING_AREA_W, PAIRING_AREA_H, LCD_BG);
    pLCD->draw16String(PAIRING_AREA_X, PAIRING_AREA_Y, LCD_WARNING, LCD_BG, msg, 1, 0);
  }
  pLED->blinkTimesRed(10, 50);
  pEspNow->startPairing(PAIRING_TIMEOUT_SEC * 1000);
#endif
}

// ─── 배터리 정보 업데이트 (EMA 필터 + 전압→SOC 선형 변환) ──────────────
// 200ms 주기로 호출됨. v_now(CAN raw) → v_display(EMA) → soc_percent 계산.
static void updateBatteryInfo() {
  MAIN_BATTERY_INFO& b = gMainBatteryInfo;
  if (b.v_now < 1.0f) return;  // CAN 수신 전

  // EMA 필터 (α=0.1: 200ms 주기 → 약 2초 평균)
  if (b.v_display < 1.0f) {
    b.v_display = b.v_now;         // 첫 수신: 즉시 반영
  } else {
    b.v_display = 0.1f * b.v_now + 0.9f * b.v_display;
  }

  // SOC 선형 보간 (정격전압 기준)
  float v_ref = (gCfg.batt_voltage > 1.0f) ? gCfg.batt_voltage : 24.0f;
  const float v_full  = v_ref * 1.05f;   // 100% 기준 (예: 24V → 25.2V)
  const float v_empty = v_ref * 0.85f;   // 0%  기준 (예: 24V → 20.4V)

  float soc = (b.v_display - v_empty) / (v_full - v_empty) * 100.0f;
  if (soc < 0.0f)   soc = 0.0f;
  if (soc > 100.0f) soc = 100.0f;

  b.soc_percent   = soc;
  b.remain_time_h = soc / 100.0f * b.full_runtime_h;
  b.need_charge   = (soc < 20.0f);
}

void TaskManager::uiTaskRunner(void* pv) {
  TaskManager* self = static_cast<TaskManager*>(pv);
  if (!self) vTaskDelete(NULL);
  static unsigned long lastUiHeartbeat = 0;

  const TickType_t smallDelay = pdMS_TO_TICKS(5);

  // 기존 accumMs 누적 방식은 vTaskDelay/작업시간에 따라 드리프트가 생길 수 있어
  // millis() 기반 스케줄링으로 변경한다.
  uint32_t last50Ms = millis();
  uint32_t last100Ms = last50Ms;
  uint32_t last200Ms = last50Ms;
  uint32_t last1000Ms = last50Ms;

  // Test: send ESP-NOW button sequence every 1 second for diagnostics (SELECT, UP, DOWN, LEFT, RIGHT)
  static bool testEspNowSequence = true;  // enable/disable the test sender
  static unsigned long testLastMs = 0;
  static uint8_t testIndex = 0;
  static const uint8_t testKeys[] = {BTN_SELECT, BTN_UP, BTN_DOWN, BTN_LEFT, BTN_RIGHT};
  const size_t testKeyCount = sizeof(testKeys) / sizeof(testKeys[0]);
  // Track last known pairing state and remaining seconds to avoid spamming logs
  static bool lastPairingState = false;
  static int lastPairingSec = -1;
  
  /*------------*/
  /*    task 시작   */
  printf("#@#(1) UI Task: Initial mode=%d\r\n", gVehicleStatus.mode);
  switch (gVehicleStatus.mode) {
    case YBCAR_SELECT:
      // SELECT 모드: 모드 선택 메뉴 표시
      printf("SELECT 모드 시작 - 모드 선택 메뉴 표시\r\n");
      self->showModeSelectionMenu();
      break;
    case YBCAR_LINE_REMOCON:
      gMainDisplay.drawMainScreen();
    #ifndef OTA_WIFI_ONLY
      gMainDisplay.update();
      if (pEspNow && pEspNow->isInitialized()) pEspNow->sendVehicle();
    #else
      gMainDisplay.update();
    #endif
      if (pRelay) pRelay->updateFromIoSignal(gIoSignal);
      break;
    case YBCAR_RF_REMOCON:
      gMainDisplay.drawMainScreen();
      break;
    default:
      break;
  }
  YBCAR_MODE lastMode = gVehicleStatus.mode;

  while (true) {
    // Pause UI updates if OTA in progress or TaskManager explicitly paused
    if (otaInProgress || self->_paused) { vTaskDelay(smallDelay);  continue; }

    pButton->scan();
    pButton->processEvents();
    if (pCAN) pCAN->update();

    const uint32_t nowMs = millis();
    // 🎵 Buzzer 제어: 매 루프마다 호출 (~5ms 주기) - 연속음 지원
    // 설정 메뉴 활성 중에는 부저 루프 스킵 (설정 진입 시 한 번만 울리고 종료됨)
    if (pBuzzer && !otaInProgress && gVehicleStatus.mode == YBCAR_LINE_REMOCON
        && !gCfg.flag_button_state.drawing_setup) {
      static uint32_t beepCallCount = 0;
      beepCallCount++;
      // 매 200번째 호출마다 상태 출력 (약 1초마다)
      if (beepCallCount % 200 == 0) {   printf("[TaskMgr] beepLoop() called @5ms (count=%u, active=%d)\n",   beepCallCount, pBuzzer->isActive());    }
      pBuzzer->beepLoop();
    }

    // 100ms 주기: 버튼/설정 메뉴 등 UI 보조 처리
    if ((nowMs - last100Ms) >= 100) {
      // 누락된 tick이 있으면 따라잡되(드리프트 방지), 과도한 루프 반복은 피하기 위해 1회만 처리
      last100Ms += 100;
      if (!otaInProgress && gVehicleStatus.mode == YBCAR_LINE_REMOCON) {
        // 페이지2 버튼 상태(TURN/FNR) 즉시 갱신 (200ms 루프보다 빠르게 반영)
        if (!gCfg.flag_button_state.drawing_setup) gMainDisplay.updateButtonDisplay();

        // ── 설정 메뉴 진입/종료 및 조이스틱 입력 처리 ─────────────────
        {
          static bool prevSetupBtn      = false;
          static bool prevSetupActive   = false;
          static uint32_t setupBtnPressMs = 0;  // SETUP 버튼이 눌린 시작 시각
          static bool setupLongBeepDone = false; // 롱프레스 비프 중복 방지
          static bool setupIgnoreRelease = false; // 롱프레스 진입 후 같은 press의 릴리즈 무시
          static const uint32_t setupEnterLongPressMs = 1000;  // 설정 진입 long-press 기준

          // RAW 상태 대신 디바운스 처리된 상태 사용 → 버튼 바운스로 인한 오인식 방지
          bool curSetupBtn = pButton->isButtonPressed(BTN_7_SETUP);

          // 눌림 엣지 - 100ms 루프 틱이 아닌 실제 버튼 눌림 시각 사용 (롱프레스 오측정 방지)
          if (curSetupBtn && !prevSetupBtn) {
            setupBtnPressMs  = pButton->getButtonPressTime(BTN_7_SETUP);
            setupLongBeepDone = false;
            setupIgnoreRelease = false;
          }

          // 누른 채로 임계시간 도달 → 비프 + 즉시 진입 (릴리즈 대기 없음)
          // 스위치 모드: FNR 중립 확인 (전진/후진 중 진입 차단)
          bool fnrNeutral = (gVehicleStatus.button_status.ff == 0 && gVehicleStatus.button_status.rr == 0);
          if (curSetupBtn && !setupLongBeepDone && !gCfg.flag_button_state.drawing_setup
              && gVehicleStatus.button_status.emergency  // 비상정지 중 진입 차단
              && fnrNeutral) {                           // 스위치모드: FNR 중립 필수
            if ((nowMs - setupBtnPressMs) >= setupEnterLongPressMs) {
              if (pBuzzer) {
                pBuzzer->beepOn(1000, 200);         // 200ms one-shot 비프
              }
              setupLongBeepDone = true;
              // ── long-press 확정: 즉시 설정 메뉴 진입 ──
              printf("[Setup] SETUP long-press → 설정 메뉴 즉시 진입\r\n");
              gCfg.flag_button_state.drawing_setup = 1;
              setupIgnoreRelease = true; // 이 press의 릴리즈는 종료로 처리하지 않음
              setupBtnPressMs = nowMs;   // 공장초기화 5초 카운트를 진입 시점부터 재시작
              gMenuSetting.enter();
            }
          }

          // 릴리즈 엣지
          bool setupBtnRelease = (!curSetupBtn && prevSetupBtn);
          prevSetupBtn = curSetupBtn;

          // 설정 메뉴 활성 중: 5초 long-press 감지를 메뉴에 통보
          if (gCfg.flag_button_state.drawing_setup) {
            uint32_t heldMs = curSetupBtn ? (nowMs - setupBtnPressMs) : 0;
            gMenuSetting.notifySetupBtnHeld(heldMs);
          }

          if (setupBtnRelease) {
            uint32_t pressDurationMs = nowMs - setupBtnPressMs;
            if (!gCfg.flag_button_state.drawing_setup) {
              // long-press는 위에서 이미 처리됨 → 여기는 short-press만
              if (pressDurationMs < setupEnterLongPressMs) {
                // ── short-press: 페이지 1→2→1 순환 ──
                int nextPage = (gMainDisplay.getPage() % 2) + 1;
                printf("[Setup] SETUP short-press(%lu ms) → 페이지 %d\r\n",
                       (unsigned long)pressDurationMs, nextPage);
                gMainDisplay.setPage(nextPage);
                gMainDisplay.drawMainScreen();
              }
            } else {
              if (setupIgnoreRelease) {
                // 롱프레스로 진입한 같은 press의 릴리즈 → 무시
                setupIgnoreRelease = false;
                printf("[Setup] 진입 릴리즈 무시 (같은 press)\r\n");
              } else {
                // ── 설정 메뉴 종료 → EEPROM 저장 ──
                printf("[Setup] SETUP 버튼 릴리즈 → 설정 메뉴 종료 (EEPROM 저장)\r\n");
                gMenuSetting.saveSettings();
                gCfg.flag_button_state.drawing_setup = 0;
              }
            }
          }

          if (gCfg.flag_button_state.drawing_setup) {
            // 스위치 모드: 아날로그 입력으로 메뉴 조작 안 함
          } else {
            if (prevSetupActive) {
              printf("[Setup] 설정 메뉴 종료 → 메인 화면 복원\r\n");
              gMainDisplay.drawMainScreen();
            }
          }
          prevSetupActive = gCfg.flag_button_state.drawing_setup;
        }
        // ──────────────────────────────────────────────────────────────
      }
    }

    // 200ms 주기: UI 업데이트 및 기타 작업
    if ((nowMs - last200Ms) >= 200) {
      last200Ms += 200;

      if (!otaInProgress) {
        updateBatteryInfo();
        unsigned long now = 0;
        switch (gVehicleStatus.mode) {
          case YBCAR_SELECT:
            // SELECT 모드: 아무 작업도 하지 않음 (메뉴 표시는 초기화 시 한 번만)
            // UP/DOWN/SELECT 버튼 처리는 notifyButtonStatus에서 처리됨
            break;
          case YBCAR_LINE_REMOCON:
#ifndef OTA_WIFI_ONLY
            if (pEspNow && pEspNow->isInitialized()) pEspNow->sendVehicle();
#endif
            if (gCfg.flag_button_state.drawing_setup) {
              // ── 셋업 페이지 활성 중: 메뉴 화면 갱신 ──────────
              gMenuSetting.Drawing_setup_menu();
            } 
            else 
            {
              // ── 일반 주행 화면 갱신 ──────────────────────────
              gMainDisplay.update();
              if (pRelay) pRelay->updateFromIoSignal(gIoSignal);
            }
            break;
          case YBCAR_RF_REMOCON:
            now = millis();
            gMainDisplay.update();
#ifndef OTA_WIFI_ONLY
            if (pEspNow && pEspNow->isInitialized()) self->Check_PairingEnter();
            
            if (pEspNow && pEspNow->isInitialized() && pEspNow->hasReceiver()) {
              uint8_t state = (gVehicleStatus.vehicleStatus.vehicleAction == ACTION_STOP) ? 0 : 1;
              pEspNow->SendRFButton(state);
            }
#endif
            
            break;
          default:  
            break;
        }
      }
    }

    // (선택) 1000ms 주기 작업이 있다면 여기서 처리
    if ((nowMs - last1000Ms) >= 1000) {
      last1000Ms += 1000;
      // ...existing code (if any)...
    }

    if (pLED) pLED->update();  // LED 비동기 깜빡임 구동
    vTaskDelay(smallDelay);
  }
}
