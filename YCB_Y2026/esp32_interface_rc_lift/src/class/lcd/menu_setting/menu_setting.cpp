// clang-format off
#include "menu_setting.h"
#include "../smLCD.h"
#include "../../../inc/extern.h"
#include "../../espCan/speed_display.h"
#include "../../espCan/fnr_drive_lock.h"
#include <Preferences.h>
#include <math.h>

// ── 레이아웃 상수 (X2 글자, 5항목/페이지, 마지막 페이지 나머지) ──
// 화면: 240 x 320
// 타이틀 바:  0 ~  31 (32px)
// 구분선:    32px
// 항목 영역: 34 ~ 303  (5항목 × 54px = 270px)
// 하단 힌트: 304 ~ 319 (16px)

#define SETUP_SCREEN_W    240
#define SETUP_SCREEN_H    320

#define TITLE_H           32
#define TITLE_BG          LCD_TRACK
#define DIVIDER_Y         (TITLE_H)

#define LIST_TOP_Y     44//34
#define ITEM_H            52    // 5항목 × 54 = 270px

// ── 레이블 & 값: 같은 y 라인 ────────────────────────────────
#define ITEM_LABEL_X      12
#define ITEM_TEXT_Y_OFF   8                  // 레이블/값 공통 y 오프셋
#define ITEM_VAL_X        160                // 값 출력 X 고정 위치

// ── 프로그레스 바 ────────────────────────────────────────────
#define ITEM_BAR_Y_OFF    38
#define ITEM_BAR_X        ITEM_VAL_X                          // 값 출력 X와 동일 시작
#define ITEM_BAR_END_X    230                                 // 바 끝 X 고정
#define ITEM_BAR_W        (ITEM_BAR_END_X - ITEM_BAR_X)      // 70px
#define ITEM_BAR_H         4

#define HINT_Y            304//320-16  
#define PAGIND_X         170

// ── Default 값 ──────────────────────────────────────────────
#define DEF_BATT_VOLTAGE   24.0f
#define DEF_MAX_FET_TEMP   85.0f
#define DEF_MAX_MOTOR_TEMP 85.0f
#define DEF_MAX_CURRENT    60.0f
#define DEF_DEADBAND       0.10f
#define DEF_EXPO           2.8f
#define DEF_ACCEL_RATE     0.5f
#define DEF_DECEL_RATE     0.5f
#define DEF_SPIN_HOLD_MS   200
#define DEF_PIVOTE_ANGLE   70.0f
#define DEF_OBST_STOP      0.3f
#define DEF_OBST_SLOW      1.0f
#define DEF_WHEEL_DIA      0.25f
#define DEF_GEAR_RATIO     10.0f
#define DEF_VELOCITY_K     0.5f
#define DEF_BRAKE_DELAY    300.0f
#define DEF_TILT_ALARM     15.0f
#define DEF_TILT_ALARM_EN  1       // 기울기 경보 기본 ON
#define DEF_REVERSE_BUZZER_EN 1
#define DEF_PITCH_OFFSET   0.0f
#define DEF_ROLL_OFFSET    0.0f
#define DEF_MOTOR1_REVERSE 1.0f
#define DEF_MOTOR2_REVERSE 1.0f  // 차동구동: 우측모터 기본 역방향
#define DEF_DRIVE_TRIM      1.0f  // 방향 트림 기본값 (속도변화없음)
#define DEF_MOTOR_SWAP     0.0f  // 모터 좌우 교체 기본값 (정상)
#define DEF_BATT_WARN_SOC  20.0f  // 배터리 경고 SOC 기준 (%)
#define DEF_BATT_WARN_DUR  30.0f  // 배터리 경고 지속 확인 시간 (sec)
#define DEF_MOTOR_MIN_PWM  20.0f  // 모터 최소 구동 PWM 오프셋 (%)
// ── 바퀴 파라미터 (RPM → km/h 변환) ─────────────────────────
// velocity(km/h) = selected_rpm * π * WHEEL_DIAMETER_M / GEAR_RATIO * 60 / 1000
#define WHEEL_DIAMETER_M  0.25f   // 바퀴 지름 (m) — 필요 시 조정
#define GEAR_RATIO        10.0f   // 감속비 — 필요 시 조정
// ── EEPROM namespace ─────────────────────────────────────────
static const char* NVS_NS = "drvcfg";
static float remotePairActionDummy = 0.0f;

// ── 전역 인스턴스 ─────────────────────────────────────────────
MenuSetting gMenuSetting;
float MenuSetting::_imuZeroDummy = 0.0f;

// ─────────────────────────────────────────────────────────────
MenuSetting::MenuSetting()
  : _lcd(nullptr), _itemIndex(0), _pageTopIdx(0), _dirty(false),
    _initDone(false), _lastInputMs(0), _lastBtnMs(0), _resetNotified(false),
    _resetHeldStartMs(0)
    {}

void MenuSetting::setLCD(smLCD* lcd) { _lcd = lcd; }

void MenuSetting::enter() {
  _initItems();      // ← 먼저 항목 테이블 초기화 (pValue null 방지)
  _itemIndex   = 0;
  _pageTopIdx  = 0;
  _dirty       = false;
  _initDone    = false;
  _lastInputMs = 0;
  _lastBtnMs   = 0;
  _resetNotified    = false;
  _resetHeldStartMs = 0;  // 진입 시 공장초기화 타이머 리셋
}

// ── 항목 테이블 초기화 ──────────────────────────────────────
void MenuSetting::_initItems() {
  //                label        min    max    step   pValue                         isInt  hideVal  labelAlt
  _items[ 0] = {"사용전압",   12.0f, 60.0f, 12.0f,  &gCfg.batt_voltage,            false, false,  nullptr};
  _items[ 1] = {"주행장금",    0.0f,120.0f, 10.0f,  nullptr,                       false, false,  nullptr, &gCfg.driveLockMinutes};
  _items[ 2] = {"후진경보 ON", 0.0f,  1.0f,  1.0f, (float*)&gCfg.reverseBuzzerEnable, true, true, "후진경보 OFF"};
  _items[ 3] = {"경사각도",    1.0f, 45.0f,  1.0f,  &gCfg.tiltAlarm,               false, false,  nullptr};
  _items[ 4] = {"경사경보 ON", 0.0f,  1.0f,  1.0f, (float*)&gCfg.tiltAlarmEnable,  true,  true,   "경사경보 OFF"};
  _items[ 5] = {"P보정",   -180.0f,180.0f,  1.0f,  &gCfg.pitchOffset,              false, false,  nullptr};
  _items[ 6] = {"R보정",   -180.0f,180.0f,  1.0f,  &gCfg.rollOffset,               false, false,  nullptr};
  _items[ 7] = {"FET온도",   60.0f,120.0f,  5.0f,  &gCfg.MaxFetTemp,              false, false,  nullptr};
  _items[ 8] = {"모터온도",  60.0f,120.0f,  5.0f,  &gCfg.MaxMotorTemp,            false, false,  nullptr};
  _items[ 9] = {"전류",      50.0f,200.0f,  5.0f,  &gCfg.MaxCurrent,              false, false,  nullptr};
  _items[10] = {"Expo",       1.0f,  4.0f,  0.1f,  &gCfg.expo,                    false, false,  nullptr};
  _items[11] = {"엑셀(sec)",  0.1f,  5.0f,  0.1f,  &gCfg.accelRate,               false, false,  nullptr};
  _items[12] = {"디셀(sec)",  0.1f,  5.0f,  0.1f,  &gCfg.decelRate,               false, false,  nullptr};
  _items[13] = {"회전(ms)", 200.0f,3000.0f,100.0f, (float*)&gCfg.spinHoldMs,       true,  false,  nullptr};
  _items[14] = {"장애정지",   0.1f,  1.0f, 0.05f,  &gCfg.obstacleStopDist,         false, false,  nullptr};
  _items[15] = {"장애경고",   0.5f,  3.0f,  0.1f,  &gCfg.obstacleSlowDist,         false, false,  nullptr};
  _items[16] = {"속도상수",   0.1f,  5.0f, 0.01f,  &gCfg.velocity_K,              false, false,  nullptr};
  _items[17] = {"제동지연",   0.0f,1000.0f,50.0f,  &gCfg.brekeDelay,              false, false,  nullptr};
  _items[18] = {"모터1 역방향",0.0f, 1.0f,  1.0f, (float*)&gCfg.motor1_reverse,    true,  true,   "모터1 정방향"};
  _items[19] = {"모터2 역방향",0.0f, 1.0f,  1.0f, (float*)&gCfg.motor2_reverse,    true,  true,   "모터2 정방향"};
  _items[20] = {"조향Trim",   -1.0f, 1.0f,  0.1f,  &gCfg.driveTrim,               false, false,  nullptr};
  _items[21] = {"좌우반전",   0.0f,  1.0f,  1.0f, (float*)&gCfg.motorSwap,         true,  true,   "좌우정상"};
  _items[22] = {"충전경고",   5.0f, 50.0f,  1.0f,  &gCfg.battWarnSoc,             false, false,  nullptr};
  _items[23] = {"충전지속",  10.0f,120.0f, 10.0f,  &gCfg.battWarnDuration,         false, false,  nullptr};
  _items[24] = {"볼륨옵셋",   5.0f, 50.0f,  1.0f,  &gCfg.motorMinPwm,             false, false,  nullptr};
  _items[25] = {"IMU영점",    0.0f,  0.0f,  0.0f,  &_imuZeroDummy,                 false, true,   nullptr};
  _items[26] = {"Tag 등록",   0.0f,  1.0f,  1.0f,  &remotePairActionDummy,         false, false,  nullptr};
  _items[27] = {"속도표시",   0.0f,  2.0f,  1.0f,  nullptr,                       false, false,  nullptr, &gCfg.speedDisplaySource};
}

// ── 값 증감 헬퍼 ─────────────────────────────────────────────
void MenuSetting::_changeValue(int dir) {
  SetupItemDef& it = _items[_itemIndex];

  if (it.pValue == &remotePairActionDummy) {
#ifndef OTA_WIFI_ONLY
    if (pEspNow && pEspNow->startTagRemotePairing()) {
      _lastTagPairStatus = pEspNow->getTagRemotePairStatus();
      _dirty = true;
    } else {
      printf("[MenuSetting] Tag remote registration could not start\r\n");
    }
#else
    printf("[MenuSetting] Tag remote registration unavailable in OTA WiFi-only build\r\n");
#endif
    return;
  }

  // ── IMU 자동 영점 액션 ──────────────────────────────────────
  if (it.pValue == &_imuZeroDummy) {
    // 현재 표시값(= raw + 기존보정) 을 그대로 빼면 raw 를 0으로 만들 수 있음
    gCfg.pitchOffset -= gSensorData.imu.pitch;
    gCfg.rollOffset  -= gSensorData.imu.roll;
    saveSettings();
    printf("[MenuSetting] IMU 자동영점 완료: P보정=%.0f R보정=%.0f\r\n",
           gCfg.pitchOffset, gCfg.rollOffset);
    // 피드백: P보정 항목(index 3)으로 커서 이동해 결과 확인 가능하도록 표시 갱신
    _drawFull();
    return;
  }

  float delta = it.step * (float)dir;

  if (it.pByteValue) {
    int newVal = (int)*it.pByteValue + (int)delta;
    if (newVal < (int)it.minVal) newVal = (int)it.minVal;
    if (newVal > (int)it.maxVal) newVal = (int)it.maxVal;
    *it.pByteValue = (uint8_t)newVal;
  } else if (it.isInt) {
    if (it.maxVal <= 1.0f) {
      uint8_t* pU8 = (uint8_t*)it.pValue;
      int newVal = (int)*pU8 + (int)delta;
      if (newVal < (int)it.minVal) newVal = (int)it.minVal;
      if (newVal > (int)it.maxVal) newVal = (int)it.maxVal;
      *pU8 = (uint8_t)newVal;
    } else {
      uint16_t* pInt = (uint16_t*)it.pValue;
      float newVal = (float)*pInt + delta;
      if (newVal < it.minVal) newVal = it.minVal;
      if (newVal > it.maxVal) newVal = it.maxVal;
      *pInt = (uint16_t)newVal;
    }
  } else {
    float newVal = *it.pValue + delta;
    if (it.pValue == &gCfg.velocity_K) newVal = roundf(newVal * 100.0f) / 100.0f;
    if (newVal < it.minVal) newVal = it.minVal;
    if (newVal > it.maxVal) newVal = it.maxVal;
    *it.pValue = newVal;
  }

  // hideVal 항목(모터방향)은 레이블이 바뀌므로 즉시 해당 항목만 재그리기
  if (it.hideVal) {
    int listPos = _itemIndex - _pageTopIdx;
    _drawItem(listPos, true);
  } else {
    _drawItemValOnly(_itemIndex - _pageTopIdx);
  }
}

// ── 값 포맷 헬퍼 (중복 제거용 내부 함수) ────────────────────
static void _formatVal(const SetupItemDef& it, float val, char* buf, size_t sz) {
  if (it.pByteValue == &gCfg.driveLockMinutes) {
    if (val == 0) snprintf(buf, sz, "없음");
    else snprintf(buf, sz, "%d분", (int)val);
  } else if (it.pByteValue == &gCfg.speedDisplaySource) {
    const char* label = val == SpeedDisplay::M2 ? "M2"
                      : val == SpeedDisplay::Average ? "평균" : "M1";
    snprintf(buf, sz, "%s", label);
  } else if (it.isInt) {
    snprintf(buf, sz, "%d", (int)val);
  } else if (it.pValue == &remotePairActionDummy) {
#ifndef OTA_WIFI_ONLY
    if (!pEspNow) {
      snprintf(buf, sz, "--");
    } else {
      switch (pEspNow->getTagRemotePairStatus()) {
        case RemoteESPNow::TAG_PAIR_WAITING:    snprintf(buf, sz, "대기"); break;
        case RemoteESPNow::TAG_PAIR_REGISTERED: snprintf(buf, sz, "완료"); break;
        case RemoteESPNow::TAG_PAIR_TIMEOUT:    snprintf(buf, sz, "실패"); break;
        default:                                snprintf(buf, sz, "시작"); break;
      }
    }
#else
    snprintf(buf, sz, "--");
#endif
  } else if (&gCfg.batt_voltage == it.pValue) {
    snprintf(buf, sz, "%.0fV", val);
  } else if (&gCfg.MaxFetTemp   == it.pValue ||
             &gCfg.MaxMotorTemp == it.pValue ||
             &gCfg.MaxCurrent   == it.pValue) {
    snprintf(buf, sz, "%.0f", val);
  } else if (&gCfg.tiltAlarm == it.pValue) {
    snprintf(buf, sz, "%02d", (int)val);
  } else if (&gCfg.pitchOffset == it.pValue ||
             &gCfg.rollOffset  == it.pValue) {
    // 피치/롤 보정 → 정수 표시
    snprintf(buf, sz, "%d", (int)val);
  } else if (&gCfg.velocity_K == it.pValue) {
    snprintf(buf, sz, "%.2f", val);
  } else if (&gCfg.driveTrim   == it.pValue ||
             &gCfg.accelRate   == it.pValue ||
             &gCfg.decelRate   == it.pValue) {
    // 트림/엑셀/디셀 → 소수점 1자리
    snprintf(buf, sz, "%.1f", val);
  } else if (&gCfg.battWarnSoc == it.pValue) {
    // 배터리경고 SOC → 정수 + % 단위
    snprintf(buf, sz, "%.0f%%", val);
  } else if (&gCfg.battWarnDuration == it.pValue) {
    // 배터리경고 지속시간 → 정수 + s 단위
    snprintf(buf, sz, "%.0fs", val);
  } else if (&gCfg.motorMinPwm == it.pValue) {
    // 모터 최소 PWM 오프셋 → 정수 + % 단위
    snprintf(buf, sz, "%d%%", (int)val);
  } else if (it.step >= 1.0f) {
    // step이 1 이상 → 정수 표시 (제동지연, 엑셀, 디셀, 회전ms 등)
    snprintf(buf, sz, "%d", (int)val);
  } else {
    snprintf(buf, sz, "%.2f", val);
  }
}

// ── 프로그레스 바 그리기 헬퍼 ────────────────────────────────
// 배경(회색, Full range) 먼저 그리고 그 위에 CYAN으로 현재값 표시
static void _drawProgressBar(smLCD* lcd, int barY, float val,
                              float minVal, float maxVal, bool selected) {
  (void)selected;
  const uint16_t BAR_DARK_GRAY = 0x4208;
  const uint16_t BAR_LIGHT_GREEN = 0x9EF3;
  // ① 전체 범위는 어두운 회색
  lcd->fillRect(ITEM_BAR_X, barY, ITEM_BAR_W, ITEM_BAR_H, BAR_DARK_GRAY);
  // ② 현재값 비율은 연한 녹색
  float ratio = (maxVal > minVal) ? (val - minVal) / (maxVal - minVal) : 0.0f;
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  int fillW = (int)(ITEM_BAR_W * ratio);
  if (fillW > 0)
    lcd->fillRect(ITEM_BAR_X, barY, fillW, ITEM_BAR_H, BAR_LIGHT_GREEN);
}

static void _drawItemFocus(smLCD* lcd, int y, bool selected) {
  if (!lcd) return;
  Adafruit_ILI9341* tft = lcd->getTFT();
  if (!tft) return;
  const uint16_t FOCUS_ORANGE = 0xFD40;
  const uint16_t color = selected ? FOCUS_ORANGE : LCD_BG;
  for (int inset = 0; inset < 4; inset++) {
    tft->drawRect(inset, y + inset,
                  SETUP_SCREEN_W - inset * 2,
                  ITEM_H - 1 - inset * 2, color);
  }
}

// ── 항목 1개 그리기 ──────────────────────────────────────────
void MenuSetting::_drawItem(int listPos, bool selected) {
  if (!_lcd) return;
  int idx = _pageTopIdx + listPos;
  if (idx >= ITEM_COUNT) {
    _lcd->fillRect(0, LIST_TOP_Y + listPos * ITEM_H, SETUP_SCREEN_W, ITEM_H, LCD_BG);
    return;
  }
  const SetupItemDef& it = _items[idx];
  int y = LIST_TOP_Y + listPos * ITEM_H;

  const uint16_t itemBg = LCD_BG;
  const uint16_t itemText = LCD_TEXT;
  const uint16_t itemValue = LCD_WARNING;
  _lcd->fillRect(0, y, SETUP_SCREEN_W, ITEM_H - 1, itemBg);

  // ── ③ 레이블 결정 ─────────────────────────────────────────
  const char* displayLabel = it.label;
  if (it.hideVal && it.labelAlt != nullptr) {
    uint8_t val8 = *(uint8_t*)it.pValue;
    if (val8 == 0) displayLabel = it.labelAlt;
  }
  _lcd->draw16String(ITEM_LABEL_X, y + ITEM_TEXT_Y_OFF, itemText, itemBg, displayLabel, 2, 0);

  // ── hideVal 항목(모터방향)은 값/바 표시 안 함 ────────
  if (it.hideVal) {
    _drawItemFocus(_lcd, y, selected);
    return;
  }

  // ── ④ 값 계산 ─────────────────────────────────────────────
  float val;
  if (it.pByteValue) {
    val = (float)*it.pByteValue;
  } else if (it.isInt) {
    if (it.maxVal <= 1.0f) val = (float)(*(uint8_t*)it.pValue);
    else                   val = (float)(*(uint16_t*)it.pValue);
  } else {
    val = *it.pValue;
  }

  // ── ⑤ 값 문자열 포맷 ─────────────────────────────────────
  char vbuf[24];
  _formatVal(it, val, vbuf, sizeof(vbuf));

  // ── ⑥ 값 출력 ────────────────────────────────────────────
  const int valueX = it.pByteValue == &gCfg.driveLockMinutes ? ITEM_VAL_X - 4 : ITEM_VAL_X;
  _lcd->fillRect(valueX, y + ITEM_TEXT_Y_OFF,
                 SETUP_SCREEN_W - valueX, 16, itemBg);
  _lcd->draw16String(valueX, y + ITEM_TEXT_Y_OFF, itemValue, itemBg, vbuf, 2, 0);

  // ── ⑦ 프로그레스 바 ──────────────────────────────────────
  const int barY = y + ITEM_BAR_Y_OFF + (it.pByteValue == &gCfg.driveLockMinutes ? 4 : 0);
  _drawProgressBar(_lcd, barY, val, it.minVal, it.maxVal, selected);
  _drawItemFocus(_lcd, y, selected);
}

// ── 값/바 영역만 갱신 (레이블은 건드리지 않음) ───────────────
void MenuSetting::_drawItemValOnly(int listPos) {
  if (!_lcd) return;
  int idx = _pageTopIdx + listPos;
  if (idx >= ITEM_COUNT) return;
  const SetupItemDef& it = _items[idx];

  // hideVal 항목은 _changeValue에서 직접 처리되므로 여기서는 스킵
  if (it.hideVal) return;

  int y = LIST_TOP_Y + listPos * ITEM_H;
  const uint16_t itemBg = LCD_BG;
  const uint16_t itemValue = LCD_WARNING;

  // ── 값 계산 ────────────────────────────────────────────────
  float val;
  if (it.pByteValue) {
    val = (float)*it.pByteValue;
  } else if (it.isInt) {
    if (it.maxVal <= 1.0f) val = (float)(*(uint8_t*)it.pValue);
    else                   val = (float)(*(uint16_t*)it.pValue);
  } else {
    val = *it.pValue;
  }

  // ── 값 포맷 & 출력 ────────────────────────────────────────
  char vbuf[24];
  _formatVal(it, val, vbuf, sizeof(vbuf));
  const int valueX = it.pByteValue == &gCfg.driveLockMinutes ? ITEM_VAL_X - 4 : ITEM_VAL_X;
  _lcd->fillRect(valueX, y + ITEM_TEXT_Y_OFF,
                 SETUP_SCREEN_W - valueX - 4, it.pByteValue ? 32 : 16, itemBg);
  _lcd->draw16String(valueX, y + ITEM_TEXT_Y_OFF, itemValue, itemBg, vbuf, 2, 0);

  // ── 프로그레스 바 갱신 ─────────────────────────────────────
  const int barY = y + ITEM_BAR_Y_OFF + (it.pByteValue == &gCfg.driveLockMinutes ? 4 : 0);
  _drawProgressBar(_lcd, barY, val, it.minVal, it.maxVal, false);
}

// ── 구분선 그리기 ─────────────────────────────────────────────
static void _drawHLine(smLCD* lcd, int y) {
  if (!lcd) return;
  Adafruit_ILI9341* tft = lcd->getTFT();
  if (tft) tft->drawFastHLine(0, y, 240, (uint16_t)0x2945);
}

// ── 현재 페이지 실제 항목 수 (마지막 페이지는 나머지만) ──────
static inline int _pageItemCount(int pageTopIdx) {
  int remaining = MenuSetting::ITEM_COUNT - pageTopIdx;
  return (remaining < MenuSetting::ITEMS_PER_PAGE) ? remaining : MenuSetting::ITEMS_PER_PAGE;
}

// ── 전체 화면 초기 그리기 (현재 페이지) ─────────────────────
void MenuSetting::_drawFull() {
  if (!_lcd) return;
  _initItems();
  _lcd->clear();

  // 타이틀 바
  _lcd->fillRect(0, 0, SETUP_SCREEN_W, TITLE_H, TITLE_BG);
  int page = _pageTopIdx / ITEMS_PER_PAGE;
  const char* titles[] = {"System Config", "Tilt/Temp", "Drive Params", "Wheel/Obstacle", "Battery Warn", "Remote"};
  _lcd->draw16String(6, 8, LCD_TEXT, TITLE_BG, titles[page < 6 ? page : 5], 1, 0);
  _drawPageIndicator();
  _drawHLine(_lcd, DIVIDER_Y);

  int itemsThisPage = _pageItemCount(_pageTopIdx);

  // 실제 항목 그리기
  for (int pos = 0; pos < itemsThisPage; pos++)
    _drawItem(pos, (_pageTopIdx + pos) == _itemIndex);

  // 남은 빈 슬롯 지우기 (마지막 페이지)
  for (int pos = itemsThisPage; pos < ITEMS_PER_PAGE; pos++)
    _lcd->fillRect(0, LIST_TOP_Y + pos * ITEM_H, SETUP_SCREEN_W, ITEM_H, LCD_BG);

  // 항목 사이 구분선
  for (int pos = 1; pos < itemsThisPage; pos++) {
    int hy = LIST_TOP_Y + pos * ITEM_H - 1;
    if (hy < HINT_Y - 2) _drawHLine(_lcd, hy);
  }

  // 하단 힌트
  _drawHLine(_lcd, HINT_Y - 1);
  _lcd->fillRect(0, HINT_Y, SETUP_SCREEN_W, SETUP_SCREEN_H - HINT_Y, LCD_BG);
  _lcd->draw16String(10, HINT_Y + 2, LCD_MUTED, LCD_BG, "(SEL)저장 (5초)공장초기화", 1, 0);

  _initDone = true;
}

// ── 주기적 갱신 ───────────────────────────────────────────────
void MenuSetting::Drawing_setup_menu() {
  if (!_lcd) return;
  if (!_initDone) { _drawFull(); return; }
#ifndef OTA_WIFI_ONLY
  if (pEspNow) {
    const uint8_t pairStatus = (uint8_t)pEspNow->getTagRemotePairStatus();
    if (pairStatus != _lastTagPairStatus) {
      _lastTagPairStatus = pairStatus;
      _dirty = true;
    }
  }
#endif
  if (_dirty) {
    _dirty = false;
    int itemsThisPage = _pageItemCount(_pageTopIdx);
    for (int pos = 0; pos < itemsThisPage; pos++)
      _drawItemValOnly(pos);  // 레이블 유지, 값/바만 갱신
  }
}

// ── SETUP 버튼 long-press 감지 ───────────────────────────────
void MenuSetting::notifySetupBtnHeld(uint32_t held_ms) {
  if (held_ms == 0) {
    // 버튼 떼어짐 → 타이머 리셋 (다음 press부터 새로 5초 카운트)
    _resetHeldStartMs = 0;
    _resetNotified    = false;
    return;
  }
  if (_resetNotified) return;

  // 버튼이 처음 눌린 순간을 내부에서 직접 기록
  // (TaskManager의 setupBtnPressMs에 의존하지 않으므로 PCA9555 순간 오류에 강함)
  if (_resetHeldStartMs == 0) {
    _resetHeldStartMs = (uint32_t)millis();
  }

  uint32_t continuousHeldMs = (uint32_t)millis() - _resetHeldStartMs;
  if (continuousHeldMs >= 5000) {
    _resetNotified = true;
    printf("[MenuSetting] SETUP 5s long-press → default 복원\r\n");
    resetToDefaults();
    // 커서를 페이지 1로 복귀하여 리셋 후 화면이 깔끔하게 보이도록
    _itemIndex  = 0;
    _pageTopIdx = 0;
    if (_lcd) {
      _drawFull();  // 즉시 설정메뉴 재그리기 (200ms 타이머 대기 없음)
      _lcd->fillRect(20, 120, 200, 50, (uint16_t)0xF800);
      _lcd->draw16String(24, 133, WHITE, (uint16_t)0xF800, "Defaults!", 2, 0);
    }
    _initDone = true;  // _drawFull() 이미 완료, 중복 재그리기 방지
  }
}

// ── 버튼 직접 입력 ─────────────────────────────────────────────
void MenuSetting::input_button(uint8_t buttonId, bool pressed) {
  if (!pressed) return;
  if (!_initDone) return;

  uint32_t now = (uint32_t)millis();
  if ((now - _lastBtnMs) < 250) return;
  _lastBtnMs = now;

  switch (buttonId) {
    case BTN_UP:                          // FNR-전진키 → 이전 항목
      _moveCursor(-1);
      printf("[MenuSetting] BTN_UP  → prev item[%d]\r\n", _itemIndex);
      break;
    case BTN_DOWN:                        // FNR-후진키 → 다음 항목
      _moveCursor(+1);
      printf("[MenuSetting] BTN_DN  → next item[%d]\r\n", _itemIndex);
      break;
    case BTN_LEFT:                        // TURN-좌키 → 값 감소
      _changeValue(-1);
      printf("[MenuSetting] BTN_LEFT → item[%d] value -\r\n", _itemIndex);
      break;
    case BTN_RIGHT:                       // TURN-우키 → 값 증가
      _changeValue(+1);
      printf("[MenuSetting] BTN_RIGHT → item[%d] value +\r\n", _itemIndex);
      break;
    default:
      break;
  }
}

// ── 조이스틱 입력 ─────────────────────────────────────────────
void MenuSetting::setup_menu_input(float joy_x, float joy_y, bool setup_btn_pressed) {
  (void)setup_btn_pressed;

  uint32_t now = (uint32_t)millis();
  if ((now - _lastInputMs) < 250) return;

  const float DB = 0.70f;
  bool xLeft  = (joy_x < -DB);
  bool xRight = (joy_x >  DB);
  bool yUp    = (joy_y >  DB);
  bool yDown  = (joy_y < -DB);

  if (!xLeft && !xRight && !yUp && !yDown) return;
  _lastInputMs = now;

  if (xRight)     _changeValue(+1);
  else if (xLeft) _changeValue(-1);

  if (yUp)        _moveCursor(-1);
  else if (yDown) _moveCursor(+1);
}

// ── EEPROM 저장 ───────────────────────────────────────────────
void MenuSetting::saveSettings() {
  Preferences prefs;
  prefs.begin(NVS_NS, false);
  prefs.putFloat("battVolt",   gCfg.batt_voltage);
  const bool driveLockSaved = prefs.putUChar("driveLockMin", gCfg.driveLockMinutes) == sizeof(gCfg.driveLockMinutes);
  if (!driveLockSaved) printf("[MenuSetting] ERROR: failed to save drive lock timeout\r\n");
  prefs.putFloat("maxFetT",    gCfg.MaxFetTemp);
  prefs.putFloat("maxMotT",    gCfg.MaxMotorTemp);
  prefs.putFloat("maxCurr",    gCfg.MaxCurrent);
  prefs.putFloat("expo",       gCfg.expo);
  prefs.putFloat("accelRate",  gCfg.accelRate);
  prefs.putFloat("decelRate",  gCfg.decelRate);
  prefs.putFloat("spinTorque", gCfg.spinTorqueLimit);
  prefs.putFloat("obstStop",   gCfg.obstacleStopDist);
  prefs.putFloat("obstSlow",   gCfg.obstacleSlowDist);
  prefs.putFloat("velocityK",  gCfg.velocity_K);
  const bool speedSourceSaved = prefs.putUChar("speedSource", gCfg.speedDisplaySource) == sizeof(gCfg.speedDisplaySource);
  if (!speedSourceSaved) printf("[MenuSetting] ERROR: failed to save speed source\r\n");
  prefs.putFloat("brkDelay",   gCfg.brekeDelay);
  prefs.putFloat("pitchAlm",   gCfg.tiltAlarm);
  prefs.putFloat("rollAlm",    gCfg.tiltAlarm);
  prefs.putUChar("tiltAlmEn",  gCfg.tiltAlarmEnable);
  prefs.putUChar("revBuzzEn",  gCfg.reverseBuzzerEnable);
  prefs.putFloat("pitchOfs",   gCfg.pitchOffset);
  prefs.putFloat("rollOfs",    gCfg.rollOffset);
  prefs.putUChar("mot1rev",    gCfg.motor1_reverse);
  prefs.putUChar("mot2rev",    gCfg.motor2_reverse);
  prefs.putFloat("drvTrim",    gCfg.driveTrim);
  prefs.putUChar("motSwap",    gCfg.motorSwap);
  prefs.putFloat("battWarnSoc", gCfg.battWarnSoc);
  prefs.putFloat("battWarnDur", gCfg.battWarnDuration);
  prefs.putFloat("motMinPwm",   gCfg.motorMinPwm);
  prefs.end();
  if (speedSourceSaved && driveLockSaved) printf("[MenuSetting] 설정 저장 완료\r\n");
}

// ── EEPROM 로드 ───────────────────────────────────────────────
void MenuSetting::loadSettings() {
  Preferences prefs;
  prefs.begin(NVS_NS, true);  // read-only
  if (!prefs.isKey("expo")) {
    prefs.end();
    printf("[MenuSetting] EEPROM 저장값 없음 → 기본값으로 초기화 후 저장\r\n");
    resetToDefaults();  // 첫 부팅 시 모든 필드를 기본값으로 설정 후 NVS 저장
    return;
  }
  gCfg.batt_voltage     = prefs.getFloat("battVolt",    DEF_BATT_VOLTAGE);
  gCfg.driveLockMinutes = prefs.getUChar("driveLockMin", 0);
  if (!FnrDriveLock::validMinutes(gCfg.driveLockMinutes)) {
    printf("[MenuSetting] invalid drive lock timeout %u; disabled\r\n", (unsigned)gCfg.driveLockMinutes);
    gCfg.driveLockMinutes = 0;
  }
  gCfg.MaxFetTemp       = prefs.getFloat("maxFetT",     DEF_MAX_FET_TEMP);
  gCfg.MaxMotorTemp     = prefs.getFloat("maxMotT",     DEF_MAX_MOTOR_TEMP);
  gCfg.MaxCurrent       = prefs.getFloat("maxCurr",     DEF_MAX_CURRENT);
  gCfg.expo             = prefs.getFloat("expo",        DEF_EXPO);
  gCfg.accelRate        = prefs.getFloat("accelRate",   DEF_ACCEL_RATE);
  gCfg.decelRate        = prefs.getFloat("decelRate",   DEF_DECEL_RATE);
  gCfg.spinHoldMs       = prefs.getUShort("spinHoldMs", (uint16_t)DEF_SPIN_HOLD_MS);
  gCfg.obstacleStopDist = prefs.getFloat("obstStop",    DEF_OBST_STOP);
  gCfg.obstacleSlowDist = prefs.getFloat("obstSlow",    DEF_OBST_SLOW);
  gCfg.velocity_K       = prefs.getFloat("velocityK",   DEF_VELOCITY_K);
  gCfg.speedDisplaySource = prefs.getUChar("speedSource", SpeedDisplay::M1);
  if (!SpeedDisplay::isValid(gCfg.speedDisplaySource)) {
    printf("[MenuSetting] invalid speed source %u; using M1\r\n", (unsigned)gCfg.speedDisplaySource);
    gCfg.speedDisplaySource = SpeedDisplay::M1;
  }
  gCfg.brekeDelay       = prefs.getFloat("brkDelay",    DEF_BRAKE_DELAY);
  gCfg.tiltAlarm        = prefs.getFloat("rollAlm",     DEF_TILT_ALARM);
  gCfg.tiltAlarmEnable  = prefs.getUChar("tiltAlmEn",   (uint8_t)DEF_TILT_ALARM_EN);
  gCfg.reverseBuzzerEnable = prefs.getUChar("revBuzzEn", (uint8_t)DEF_REVERSE_BUZZER_EN);
  gCfg.pitchOffset      = prefs.getFloat("pitchOfs",    DEF_PITCH_OFFSET);
  gCfg.rollOffset       = prefs.getFloat("rollOfs",     DEF_ROLL_OFFSET);
  gCfg.motor1_reverse   = prefs.getUChar("mot1rev",     (uint8_t)DEF_MOTOR1_REVERSE);
  gCfg.motor2_reverse   = prefs.getUChar("mot2rev",     (uint8_t)DEF_MOTOR2_REVERSE);
  gCfg.driveTrim        = prefs.getFloat("drvTrim",     DEF_DRIVE_TRIM);
  gCfg.motorSwap        = prefs.getUChar("motSwap",     (uint8_t)DEF_MOTOR_SWAP);
  gCfg.battWarnSoc      = prefs.getFloat("battWarnSoc", DEF_BATT_WARN_SOC);
  gCfg.battWarnDuration = prefs.getFloat("battWarnDur", DEF_BATT_WARN_DUR);
  gCfg.motorMinPwm      = prefs.getFloat("motMinPwm",   DEF_MOTOR_MIN_PWM);
  prefs.end();
  printf("[MenuSetting] 설정 로드 완료\r\n");
}

// ── 기본값 복원 ───────────────────────────────────────────────
void MenuSetting::resetToDefaults() {
  gCfg.batt_voltage     = DEF_BATT_VOLTAGE;
  gCfg.driveLockMinutes = 0;
  gCfg.MaxFetTemp       = DEF_MAX_FET_TEMP;
  gCfg.MaxMotorTemp     = DEF_MAX_MOTOR_TEMP;
  gCfg.MaxCurrent       = DEF_MAX_CURRENT;
  gCfg.expo             = DEF_EXPO;
  gCfg.accelRate        = DEF_ACCEL_RATE;
  gCfg.decelRate        = DEF_DECEL_RATE;
  gCfg.spinHoldMs       = DEF_SPIN_HOLD_MS;
  gCfg.obstacleStopDist = DEF_OBST_STOP;
  gCfg.obstacleSlowDist = DEF_OBST_SLOW;
  gCfg.velocity_K       = DEF_VELOCITY_K;
  gCfg.speedDisplaySource = SpeedDisplay::M1;
  gCfg.brekeDelay       = DEF_BRAKE_DELAY;
  gCfg.tiltAlarm        = DEF_TILT_ALARM;
  gCfg.tiltAlarmEnable  = (uint8_t)DEF_TILT_ALARM_EN;
  gCfg.reverseBuzzerEnable = (uint8_t)DEF_REVERSE_BUZZER_EN;
  gCfg.pitchOffset      = DEF_PITCH_OFFSET;
  gCfg.rollOffset       = DEF_ROLL_OFFSET;
  gCfg.motor1_reverse   = (uint8_t)DEF_MOTOR1_REVERSE;
  gCfg.motor2_reverse   = (uint8_t)DEF_MOTOR2_REVERSE;
  gCfg.driveTrim        = DEF_DRIVE_TRIM;
  gCfg.motorSwap        = (uint8_t)DEF_MOTOR_SWAP;
  gCfg.battWarnSoc      = DEF_BATT_WARN_SOC;
  gCfg.battWarnDuration = DEF_BATT_WARN_DUR;
  gCfg.motorMinPwm      = DEF_MOTOR_MIN_PWM;
  // 누적 주행시간 초기화 (전역변수 + NVS)
  gSpeedInfo.totalDriveTimeSec = 0;
  {
    Preferences prefs;
    prefs.begin("ybcar", false);
    prefs.putUInt("driveSec", 0);
    prefs.end();
  }
  printf("[MenuSetting] 누적 주행시간 초기화 완료\r\n");

  saveSettings();  // 기본값을 NVS에 즉시 저장
  _dirty   = true;
  _initDone = false;  // 전체 재그리기
  printf("[MenuSetting] 기본값 복원 완료\r\n");
}

// ── 페이지 인디케이터 (우상단 "1/3" 형식) ────────────────────
void MenuSetting::_drawPageIndicator() {
  if (!_lcd) return;
  int totalPages = (ITEM_COUNT + ITEMS_PER_PAGE - 1) / ITEMS_PER_PAGE;
  int curPage    = (_pageTopIdx / ITEMS_PER_PAGE) + 1;
  char buf[8];
  snprintf(buf, sizeof(buf), "%d/%d", curPage, totalPages);
  // 타이틀 바 우측에 표시 (배경색 TITLE_BG)
  _lcd->fillRect(PAGIND_X, 8, SETUP_SCREEN_W - PAGIND_X, 16, TITLE_BG);
  _lcd->draw16String(PAGIND_X, 8, LCD_TEXT, TITLE_BG, buf, 1, 0);
}

// ── 커서 이동 (항목 선택 이동 + 페이지 자동 전환) ────────────
void MenuSetting::_moveCursor(int dir) {
  int prev = _itemIndex;
  _itemIndex += dir;
  if (_itemIndex < 0)           _itemIndex = ITEM_COUNT - 1;  // 처음에서 위 → 마지막으로
  if (_itemIndex >= ITEM_COUNT) _itemIndex = 0;               // 마지막에서 아래 → 처음으로
  if (_itemIndex == prev) return;

  int prevPage = prev        / ITEMS_PER_PAGE;
  int newPage  = _itemIndex  / ITEMS_PER_PAGE;

  if (newPage != prevPage) {
    // 페이지가 바뀌면 전체 재그리기
    _pageTopIdx = newPage * ITEMS_PER_PAGE;
    _drawFull();
  } else {
    // 같은 페이지 내 → 이전 행과 선택한 행만 갱신
    int prevPos = prev       - _pageTopIdx;
    int newPos  = _itemIndex - _pageTopIdx;
    _drawItemFocus(_lcd, LIST_TOP_Y + prevPos * ITEM_H, false);
    _drawItemFocus(_lcd, LIST_TOP_Y + newPos  * ITEM_H, true);
  }
}
