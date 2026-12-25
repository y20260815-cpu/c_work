// clang-format off
#include "main_menu.h"
#include "../smLCD.h"
#include "../../../inc/extern.h"
#include <math.h>

// ── 센서 페이지 시트 좌표 ────────────────────────────────────
#define P2_TABLE_X       4
#define P2_TABLE_Y       28
#define P2_TABLE_W       232
#define P2_TABLE_H       280
#define P2_TABLE_ROW_H   28
#define P2_ROW_Y(row)    (P2_TABLE_Y + (row) * P2_TABLE_ROW_H + 6)
#define P2_LEFT_LABEL_X  6
#define P2_LEFT_VALUE_X  58
#define P2_RIGHT_LABEL_X 122
#define P2_RIGHT_VALUE_X 174
#define P2_VALUE_W       62
#define P2_ADC_LEFT_VALUE_X  28
#define P2_ADC_RIGHT_VALUE_X 144
#define P2_ADC_VALUE_W       90
#define P2_LIMIT_VALUE_X     42
#define P2_LIMIT_VALUE_W     76

// ── 주행시간 행 픽셀 좌표 ─────────────────────────────────────
// ASCII 숫자 2자리 = 8px/char×2 = 16px,  한글 1자 = 16px,  2자 = 32px
// 레이아웃 (PAIRING_AREA_X=10 기준, 총 234px → 240px 화면에 적합)
//   [YY:16][년:16][MO:16][개월:32][DD:16][일:16][HH:16][시간:32][MM:16][분:16][SS:16][초:16]
#define DT_Y      PAIRING_AREA_Y1
#define DT_NW     16                        // 숫자 2자리 폭 (px)
#define DT_X_YY   PAIRING_AREA_X           // 년    숫자 X (=10)
#define DT_X_LYY  (DT_X_YY  + DT_NW)      // "년"  레이블 X (+16 → 26)
#define DT_X_MO   (DT_X_LYY + 16)          // 개월  숫자 X (+32 → 42)
#define DT_X_LMO  (DT_X_MO  + DT_NW)      // "개월" 레이블 X (+48 → 58)
#define DT_X_DD   (DT_X_LMO + 32)          // 일    숫자 X (+90)
#define DT_X_LDD  (DT_X_DD  + DT_NW)      // "일"  레이블 X (+106)
#define DT_X_HH   (DT_X_LDD + 16)          // 시간  숫자 X (+122)
#define DT_X_LHH  (DT_X_HH  + DT_NW)      // "시간" 레이블 X (+138)
#define DT_X_MM   (DT_X_LHH + 32)          // 분    숫자 X (+170)
#define DT_X_LMM  (DT_X_MM  + DT_NW)      // "분"  레이블 X (+186)
#define DT_X_SS   (DT_X_LMM + 16)          // 초    숫자 X (+202)
#define DT_X_LSS  (DT_X_SS  + DT_NW)      // "초"  레이블 X (+218)

// ── 전역 인스턴스 ─────────────────────────────────────────────
MainDisplayDriver gMainDisplay;

// ─────────────────────────────────────────────────────────────
MainDisplayDriver::MainDisplayDriver() {}

void MainDisplayDriver::setLCD(smLCD* lcd) {
  _lcd = lcd;
  _tft = lcd ? lcd->getTFT() : nullptr;
}

// ============================================================
// drawMainScreen()  ← YbRemocon::drawMainScreen() 에서 이관
// ============================================================
void MainDisplayDriver::setPage(int page) {
  _currentPage = page;
}

void MainDisplayDriver::drawMainScreen() {
  if (!_lcd || !_tft) return;
  printf("#@# Drawing main screen mode=%d\r\n", gVehicleStatus.mode);

  // 페이지 전환 시 캐시 초기화 → update() 에서 전체 강제 갱신
  _lastDirAction    = (VEHICLE_ACTION)0xFF;
  _lastFnrDriveStandby = false;
  _lastSpeed        = -99.9f;
  _lastPitch        = -99.9f;
  _lastRoll         = -99.9f;
  _lastVoltage      = -1.0f;
  _lastMotorTemp    = (int16_t)0x8000;
  _lastFetTemp      = (int16_t)0x8000;
  _lastMotorCurrent = (int16_t)0x8000;
  _lastRpm1         = (int16_t)0x8000;
  _lastRpm2         = (int16_t)0x8000;
  _lastLeftPwm      = (int16_t)0x8000;
  _lastRightPwm     = (int16_t)0x8000;
  _lastVolLimit     = 0xFF;
  _sensorSheetInitialized = false;
  _lastFnrBits      = 0xFF;
  _lastVol1         = -99.0f;
  _lastVol2         = -99.0f;
  _lastLmDisp       = -1.0f;
  _lastCruse        = 0xFF;
  _lastObstacleDist = -99.0f;
  _lastEmergency    = 0xFF;
  _lastBrekeDelay   = -99.0f;
  _lastAccelRate    = -99.0f;
  _lastDecelRate    = -99.0f;
  _lastAlarmKey = 0xFF;             // 페이지 전환 시 오버레이 재평가 강제
  _lastLiftBits = 0xFF;
  _lastConnectionIcon = _lastObstacleIcon = _lastTiltIcon = 0xFF;
  _lastSprayIcon = _lastBrakeIcon = 0xFF;
  _lastBatteryIcon = -1;
  // 배터리 리드로 타이머 리셋 → 페이지 전환 시 즉시 한 번 그림
  _battLastDrawMs = 0;
  _lastFilledSegs = -1;   // 화면 클리어 후 게이지 전체 리드로우 강제
  _lastBatterySocDisplay = -1;
  _lastBatteryRemainTenths = -1;
  _batteryTextLabelsDrawn = false;
  _batteryVoltageLabelsDrawn = false;
  _lastBatteryVoltageTenths = -1;

  _lcd->clear();

  if (_currentPage == 2) {
    // ── 페이지 2: 센서정보 시트 ────────────────────────────
    int titleW = _lcd->draw16Length("[ 센서정보 ]", 1);
    _lcd->draw16String((SCREEN_WIDTH - titleW) / 2, 5, LCD_MUTED, LCD_BG, "[ 센서정보 ]", 1, 0);
    _tft->drawFastHLine(0, 24, SCREEN_WIDTH, LCD_MUTED);
    _updateSensorSheet();
    return;
  }

  // ── 페이지 1: 주행 화면 (방향·속도·배터리·하단 아이콘) ───────────────
  if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
    _lcd->drawWirelessIcon(10, 10, LCD_ACCENT, 1);
  }

  showVehicleDirection((VEHICLE_ACTION)gVehicleStatus.vehicleStatus.vehicleAction);

  // ── Rev + 컴파일 날짜 (우측 상단, 구분선 바로 위) ────────────
  {
    // __DATE__ = "Mmm DD YYYY"  (예: "Apr  8 2026")
    const char* _cd = __DATE__;
    const char* _mo = "JanFebMarAprMayJunJulAugSepOctNovDec";
    uint8_t _mon = 0;
    for (uint8_t i = 0; i < 12; i++) {
      if (strncmp(_cd, _mo + i * 3, 3) == 0) { _mon = i + 1; break; }
    }
    int _day = atoi(_cd + 4);
    char _revStr[8], _dateStr[6];
    snprintf(_revStr,  sizeof(_revStr),  "R%d.%d", REV_NUM / 10, REV_NUM % 10);
    snprintf(_dateStr, sizeof(_dateStr), "%02d/%02d", _mon, _day);
    _tft->setTextSize(1);
    _tft->setTextColor(LCD_TEXT, LCD_BG);
    _tft->setCursor(SCREEN_WIDTH - (int)strlen(_revStr)  * 6 - 2, 40);
    _tft->print(_revStr);
    _tft->setCursor(SCREEN_WIDTH - (int)strlen(_dateStr) * 6 - 2, 50);
    _tft->print(_dateStr);
  }

  _tft->drawFastHLine(0, 60, SCREEN_WIDTH, LCD_MUTED);

  int speedLabelW = _lcd->draw16Length("속도 (Km/h)", 1);
  int speedLabelX = (SCREEN_WIDTH - speedLabelW) / 2 + 16;
  _lcd->draw16String(speedLabelX, 68, LCD_TEXT, LCD_BG, "속도 (Km/h)", 1, 0);
  showVehicleSpeed(0);

  // 리미트 볼륨 아날로그 계기판은 update()에서 갱신
  _tft->fillRect(0, 166, SCREEN_WIDTH, 4, LCD_BG);
  drawProgressBar(10, 206, 220, 36);
  _drawDriveTimeLabels();   // 레이블(CYAN) 고정, 숫자는 _updateTongsin()에서만 갱신
}

// ============================================================
// update()  ← YbRemocon::update_lcd() 에서 호출
// ============================================================
void MainDisplayDriver::update() {
  if (!_lcd) return;

  // ── 현재 값 읽기 ────────────────────────────────────────
  const VEHICLE_ACTION curAction  = (VEHICLE_ACTION)gVehicleStatus.vehicleStatus.vehicleAction;
  const float          curSpeed   = gSpeedInfo.velocity;
  const float          curPitch   = gSensorData.imu.pitch;
  const float          curRoll    = gSensorData.imu.roll;
  // v_display: BatteryInfo_update()에서 EMA 필터 적용값 (첫 부팅 0 → 첫 CAN수신 시 즉시 초기화)
  // v_display 미확보(첫 부팅) 구간에는 v_now raw 폴백
  const float curVoltage = (gMainBatteryInfo.v_display > 1.0f)
                         ? gMainBatteryInfo.v_display
                         : gMainBatteryInfo.v_now;

  // ── 배터리 리드로우 정책 ─────────────────────────────────
  // 1) 유효/무효 상태 변경(예: 0V -> 실제 전압) 시 즉시 갱신
  // 2) 큰 변화(0.2V 이상) 시 즉시 갱신
  bool   _battRedraw   = false;
  float  _battAvgV     = curVoltage;
  const bool curValid  = (curVoltage >= 1.0f);
  const bool lastValid = (_lastVoltage >= 1.0f);
  if (curValid != lastValid) {
    _battRedraw = true;
  } else if (curValid && lastValid && fabsf(curVoltage - _lastVoltage) >= 0.2f) {
    _battRedraw = true;
  }
  const int16_t curBatterySocDisplay = (int16_t)gMainBatteryInfo.soc_percent;
  const int16_t curBatteryRemainTenths =
      (int16_t)(gMainBatteryInfo.remain_time_h * 10.0f + 0.5f);
  if (curBatterySocDisplay != _lastBatterySocDisplay ||
      curBatteryRemainTenths != _lastBatteryRemainTenths) {
    _battRedraw = true;
  }
  const int16_t curBatteryVoltageTenths =
      curValid ? (int16_t)(curVoltage * 10.0f + 0.5f) : -1;
  if (curBatteryVoltageTenths != _lastBatteryVoltageTenths) {
    _battRedraw = true;
  }
  // ─────────────────────────────────────────────────────────

  const int16_t      curMotTemp = (int16_t)gVehicleStatus.vehicleStatus.motor_temperature;
  const int16_t      curFetTemp = (int16_t)gVehicleStatus.vehicleStatus.fet_temperature;
  const int16_t      curCurrent = (int16_t)gVehicleStatus.vehicleStatus.main_current;
  const int16_t      curRpm1    = gSpeedInfo.rpm1;
  const int16_t      curRpm2    = gSpeedInfo.rpm2;
  const int16_t      curLeftPwm  = gSpeedInfo.leftMotorPwm;
  const int16_t      curRightPwm = gSpeedInfo.rightMotorPwm;
   printf("#@# MainDisplayDriver::update() action=%d speed=%.1f pitch=%.1f roll=%.1f volt=%.1f motTemp=%d fetTemp=%d current=%d\r\n",
          curAction, curSpeed, curPitch, curRoll, curVoltage, curMotTemp, curFetTemp, curCurrent);

  // ── IO 릴레이 신호 (항상 갱신) ─────────────────────────────
  {
    unsigned long blinkNow = millis();
    if (blinkNow - _lastBlinkMs >= TURN_SIGNAL_BLINK_MS) {
      _lastBlinkMs = blinkNow;
      _arrowBlink  = !_arrowBlink;
    }
    const bool tiltHazard = (gSystemFlag.tilt != 0);  // 기울기 경보 → 비상등(양쪽 동시)
    const BUTTON_STATE buttons = gVehicleStatus.button_status;
    const bool neutral = !buttons.ff && !buttons.rr;
    const bool leftOn  = tiltHazard || (neutral && (buttons.left  || curAction == ACTION_TURN_LEFT_FF  || curAction == ACTION_TURN_LEFT_RR));
    const bool rightOn = tiltHazard || (neutral && (buttons.right || curAction == ACTION_TURN_RIGHT_FF || curAction == ACTION_TURN_RIGHT_RR));
    // 깜박 시작 순간(rising edge) → 반드시 ON 상태로 강제
    if ((leftOn && !_lastLeftOn) || (rightOn && !_lastRightOn)) {
      _arrowBlink  = true;
      _lastBlinkMs = blinkNow;
    }
    _lastLeftOn  = leftOn;
    _lastRightOn = rightOn;
    gIoSignal.leftSignal  = (leftOn  && _arrowBlink) ? 1 : 0;
    gIoSignal.rightSignal = (rightOn && _arrowBlink) ? 1 : 0;
    gIoSignal.lightSignal = 0;                                   // IOO_4(ODRELAY): 미연동
    gIoSignal.motorBrake  = gSystemFlag.emb ? 1 : 0;            // IOO_3(RELAY4): emb=1 → ON
  }

  if (_currentPage == 2) {
    // ── 페이지 2: 센서 수치 갱신 ─────────────────────────────
    _updateSensorSheet();
    if (curMotTemp != _lastMotorTemp)    { _updateMotorTemp(curMotTemp);    _lastMotorTemp    = curMotTemp;    }
    if (curFetTemp != _lastFetTemp)      { _updateFetTemp(curFetTemp);      _lastFetTemp      = curFetTemp;    }
    if (curCurrent != _lastMotorCurrent) { _updateMotorCurrent(curCurrent); _lastMotorCurrent = curCurrent;    }
    if (_battRedraw)                     { _updateBattery(_battAvgV);        _lastVoltage      = _battAvgV;     }
    if (curPitch   != _lastPitch)        { _updatePitch(curPitch);          _lastPitch        = curPitch;      }
    if (curRoll    != _lastRoll)         { _updateRoll(curRoll);            _lastRoll         = curRoll;       }
    if (curRpm1 != _lastRpm1 || curRpm2 != _lastRpm2) { _updateRpm(curRpm1, curRpm2); _lastRpm1 = curRpm1; _lastRpm2 = curRpm2; }
    if (curLeftPwm != _lastLeftPwm || curRightPwm != _lastRightPwm) { _updatePwm(curLeftPwm, curRightPwm); _lastLeftPwm = curLeftPwm; _lastRightPwm = curRightPwm; }
  } else {
    // ── 페이지 1: 방향·속도·배터리 갱신 ─────────────────────
    _updateAlarmOverlay();              // 경보 오버레이 (기울기/하드웨어/저전압/비상정지)
    _updateDirection(curAction);
    if (_lastAlarmKey == 0) {           // 경보 오버레이 중에는 속도 영역 갱신 안 함
      if (curSpeed != _lastSpeed)   { _updateSpeed(curSpeed);     _lastSpeed   = curSpeed;   }
      _updateLiftIndicator();
    }
    if (_battRedraw)                { _updateBattery(_battAvgV);  _lastVoltage = _battAvgV;  }
    if (_lastAlarmKey == 0) {
      uint8_t curPct = (uint8_t)fminf(fmaxf(gSpeedInfo.volumeLimit * 100.0f + 0.5f, 0.0f), 100.0f);
      if (curPct != _lastVolLimit) { _updateVolLimit(curPct); _lastVolLimit = curPct; }
    }
  }

  // 통신 상태 + 하단 경고 아이콘 (페이지 1만)
  if (_currentPage == 1) _updateTongsin();
}

// ============================================================
// ── public 래퍼 함수 ─────────────────────────────────────────
// ============================================================
void MainDisplayDriver::showVehicleDirection(VEHICLE_ACTION action) { _updateDirection(action); }
void MainDisplayDriver::showVehicleSpeed    (float speed)           { _updateSpeed(speed); }
void MainDisplayDriver::showVehiclePitch    (float pitch)           { _updatePitch(pitch); }
void MainDisplayDriver::showVehicleRoll     (float roll)            { _updateRoll(roll); }
void MainDisplayDriver::showVehicleBattery  (float voltage)         { _updateBattery(voltage); }
void MainDisplayDriver::showMotorTemp       (int16_t temp)          { _updateMotorTemp(temp); }
void MainDisplayDriver::showFetTemp         (int16_t temp)          { _updateFetTemp(temp); }
void MainDisplayDriver::showMotorCurrent    (int16_t current)       { _updateMotorCurrent(current); }
void MainDisplayDriver::showTongsinStatus   ()                      { _updateTongsin(); }
void MainDisplayDriver::updateButtonDisplay  ()                      { if (_currentPage == 2) _updateSensorSheet(); }
void MainDisplayDriver::showWarning()                      { _updateWarningIcons(); }

void MainDisplayDriver::drawProgressBar(uint16_t x, uint16_t y, uint16_t w, uint16_t h) {
  if (!_lcd || !_tft) return;
  float pct = gMainBatteryInfo.soc_percent;
  if (pct < 0.0f)   pct = 0.0f;
  if (pct > 100.0f) pct = 100.0f;

  const uint16_t BATT_PASTEL_GREEN = 0x9EF3;  // 밝은 파스텔 녹색
  uint16_t fillColor = (pct > 60.0f) ? BATT_PASTEL_GREEN
                     : (pct > 30.0f) ? (uint16_t)LCD_WARNING
                                      : (uint16_t)LCD_ERROR;
  uint16_t textColor = (pct > 60.0f) ? (uint16_t)LCD_OK : fillColor;

  // ── 배터리 레이블과 2배 크기 전압 표시 ──────────────────
  const int labelY = (int)y - 20;
  const int voltageY = (int)y - 36;
  char vbuf[16];
  const float v_show = (gMainBatteryInfo.v_display > 1.0f) ? gMainBatteryInfo.v_display : gMainBatteryInfo.v_now;
  if (v_show >= 1.0f) {
    snprintf(vbuf, sizeof(vbuf), "%.1f", v_show);
  } else {
    snprintf(vbuf, sizeof(vbuf), "--.-");
  }
  const int voltageUnitX = SCREEN_WIDTH - 22;
  const int voltageValueAreaX = 106;
  const int voltageValueAreaW = voltageUnitX - voltageValueAreaX;
  const int voltageWidth = _lcd->draw16Length(vbuf, 2);
  if (!_batteryVoltageLabelsDrawn) {
    _lcd->draw16String((int)x, labelY, LCD_MUTED, LCD_BG, "배터리", 1, 0);
    _lcd->draw16String(voltageUnitX, voltageY, LCD_TEXT, LCD_BG, "V", 2, 0);
    _batteryVoltageLabelsDrawn = true;
  }
  _tft->fillRect(voltageValueAreaX, voltageY, voltageValueAreaW, 32, LCD_BG);
  _lcd->draw16String(voltageUnitX - voltageWidth, voltageY, LCD_TEXT, LCD_BG, vbuf, 2, 0);
  _lastBatteryVoltageTenths = (v_show >= 1.0f)
                            ? (int16_t)(v_show * 10.0f + 0.5f)
                            : -1;

  // ── 세그먼트 게이지 ───────────────────────────────────────
  const int      numSegs    = 10;
  const int      segW       = 21;
  const int      segGap     = 1;
  const uint16_t emptyColor = LCD_TRACK;
  int filledSegs = (int)((pct / 100.0f) * numSegs + 0.5f);
  if (filledSegs > numSegs) filledSegs = numSegs;

  // 전체 리드로우는 최초 표시/페이지 전환 때만 한다.
  const bool fullRedraw = (_lastFilledSegs < 0);
  if (fullRedraw) {
    _tft->fillRect((int)x - 2, (int)y - 2, (int)w + 4, (int)h + 4, LCD_MUTED);
  }

  for (int i = 0; i < numSegs; i++) {
    const bool wasFilled = i < _lastFilledSegs;
    const bool isFilled = i < filledSegs;
    const bool colorChanged = wasFilled && isFilled && (_lastFillColor != fillColor);
    if (fullRedraw || wasFilled != isFilled || colorChanged) {
      int sx = (int)x + i * (segW + segGap);
      uint16_t c = isFilled ? fillColor : emptyColor;
      _tft->fillRect(sx, (int)y, segW, (int)h, c);
    }
  }
  _lastFilledSegs = (int8_t)filledSegs;
  _lastFillColor  = fillColor;

  // ── 하단 텍스트 (공간이 있을 때만) ──────────────────────
  int textY = (int)y + (int)h + 4;
  if (textY + 16 <= PAIRING_AREA_Y1) {
    char pctBuf[8];
    char remainBuf[16];
    snprintf(pctBuf, sizeof(pctBuf), "%d", (int)pct);
    snprintf(remainBuf, sizeof(remainBuf), "%.1fh", gMainBatteryInfo.remain_time_h);
    const int pctValueX = (SCREEN_WIDTH - 136) / 2;
    const int pctValueW = 24;
    const int percentUnitX = pctValueX + pctValueW;
    const int remainLabelX = percentUnitX + 16;
    const int remainValueX = remainLabelX + 48;
    const int remainValueW = 48;
    const int pctWidth = _lcd->draw16Length(pctBuf, 1);

    if (!_batteryTextLabelsDrawn) {
      _tft->fillRect(0, textY, SCREEN_WIDTH, 18, LCD_BG);
      _lcd->draw16String(percentUnitX, textY, textColor, LCD_BG, "%", 1, 0);
      _lcd->draw16String(remainLabelX, textY, textColor, LCD_BG, "잔량:", 1, 0);
      _batteryTextLabelsDrawn = true;
    }

    _tft->fillRect(pctValueX, textY, pctValueW, 16, LCD_BG);
    _tft->fillRect(remainValueX, textY, remainValueW, 16, LCD_BG);
    _lcd->draw16String(pctValueX + pctValueW - pctWidth, textY, textColor, LCD_BG, pctBuf, 1, 0);
    _lcd->draw16String(remainValueX, textY, textColor, LCD_BG, remainBuf, 1, 0);
  }

  printf("drawProgressBar voltage[%.1f] soc[%.1f]\r\n", gMainBatteryInfo.v_now, pct);
}

// ============================================================
// ── 방향 표시 ───────────────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateDirection(VEHICLE_ACTION action) {
  if (!_lcd || !_tft) return;

  const bool fnrDriveStandby = gVehicleStatus.fnrDriveStandby || gVehicleStatus.fnrTimedStandby;
  // 텍스트 라벨 : action 이 바뀔 때만 다시 그린다
  if (action != _lastDirAction || fnrDriveStandby != _lastFnrDriveStandby) {
    _lastDirAction = action;
    _lastFnrDriveStandby = fnrDriveStandby;

    const char* label;
    uint16_t    color;
    uint8_t     fnrIcon = 0;  // 0=없음, 1=정지, 2=전진, 3=후진
    if (fnrDriveStandby) {
      label = "주행대기";
      color = LCD_WARNING;
    } else {
      switch (action) {
        case ACTION_STOP:          label = "정지"; fnrIcon = 1; color = LCD_WARNING; break;
        case ACTION_JENJIN:
        case ACTION_TURN_LEFT_FF:
        case ACTION_TURN_RIGHT_FF: label = "전진"; fnrIcon = 2; color = LCD_OK; break;
        case ACTION_HUJIN:
        case ACTION_TURN_LEFT_RR:
        case ACTION_TURN_RIGHT_RR: label = "후진"; fnrIcon = 3; color = LCD_ERROR; break;
        case ACTION_FF_SPIN:       label = "SPIN";     color = LCD_ACCENT;   break;
        case ACTION_RR_SPIN:       label = "SPIN";     color = LCD_ERROR;    break;
        case ACTION_BISANG:        label = "비상정지"; color = LCD_ERROR;    break;
        default:                   label = "";         color = LCD_BG;  break;
      }
    }
    int labelW = _lcd->draw16Length(label, 2);
    const int iconW = fnrIcon ? 24 : 0;
    const int iconGap = fnrIcon ? 8 : 0;
    const int totalW = iconW + iconGap + labelW;
    const int groupX = (SCREEN_WIDTH - totalW) / 2;
    const int labelX = groupX + iconW + iconGap;
    const int textY = 10;
    const int textCenterY = textY + 16;  // 16px 글꼴 × 2배의 세로 중심

    _tft->fillRect(30, 6, 180, 48, LCD_BG);
    if (fnrIcon == 1) {
      _tft->fillCircle(groupX + 12, textCenterY, 12, color);
    } else if (fnrIcon == 2) {
      _tft->fillTriangle(groupX + 12, textCenterY - 12,
                         groupX,      textCenterY + 12,
                         groupX + 24, textCenterY + 12, color);
    } else if (fnrIcon == 3) {
      _tft->fillTriangle(groupX,      textCenterY - 12,
                         groupX + 24, textCenterY - 12,
                         groupX + 12, textCenterY + 12, color);
    }
    _lcd->draw16String(labelX, textY, color, LCD_BG, label, 2, 0);
  }

#if 0
  // 화살표 아이콘 (매 호출마다 갱신 – 점멸 처리 포함)
  const int arrowX  = 200, arrowY = 10, arrowSz = 40;
  const int cx = arrowX + arrowSz / 2;
  const int cy = arrowY + arrowSz / 2;
  _tft->fillRect(arrowX, arrowY, arrowSz, arrowSz, LCD_BG);

  float angle = gSpeedInfo.angle_deg;
  switch (action) {
    case ACTION_STOP:
      _tft->fillCircle(cx, cy, 8, LCD_WARNING);
      break;
    case ACTION_JENJIN:
    case ACTION_TURN_LEFT_FF:
    case ACTION_TURN_RIGHT_FF:
      _drawDirectionArrow(cx, cy, angle, LCD_OK);
      break;
    case ACTION_HUJIN:
    case ACTION_TURN_LEFT_RR:
    case ACTION_TURN_RIGHT_RR:
      _drawDirectionArrow(cx, cy, angle, LCD_ERROR);
      break;
    case ACTION_FF_SPIN:
      _drawSpinIcon(cx, cy, true,  LCD_ACCENT);
      break;
    case ACTION_RR_SPIN:
      _drawSpinIcon(cx, cy, false, LCD_ACCENT);
      break;
    case ACTION_BISANG:
      _tft->drawLine(arrowX+5, arrowY+5, arrowX+arrowSz-5, arrowY+arrowSz-5, LCD_ERROR);
      _tft->drawLine(arrowX+arrowSz-5, arrowY+5, arrowX+5, arrowY+arrowSz-5, LCD_ERROR);
      _tft->drawLine(arrowX+6, arrowY+5, arrowX+arrowSz-4, arrowY+arrowSz-5, LCD_ERROR);
      _tft->drawLine(arrowX+arrowSz-4, arrowY+5, arrowX+6, arrowY+arrowSz-5, LCD_ERROR);
      break;
    default: break;
  }
#endif
}

void MainDisplayDriver::_updateLiftIndicator() {
  const uint8_t bits = gVehicleStatus.liftCommandBits;
  if (bits == _lastLiftBits) return;
  _lastLiftBits = bits;

  const uint16_t liftActiveColor = 0xFD40;
  const uint16_t upColor = (bits & 1u) ? liftActiveColor : LCD_MUTED;
  const uint16_t downColor = (bits & 2u) ? liftActiveColor : LCD_MUTED;
  _tft->fillRect(190, 94, 50, 64, LCD_BG);
  _tft->fillTriangle(200, 96, 191, 111, 209, 111, upColor);
  _tft->fillTriangle(191, 137, 209, 137, 200, 152, downColor);
  _lcd->draw16String(216, 101, upColor, LCD_BG, "상", 1, 0);
  _lcd->draw16String(216, 140, downColor, LCD_BG, "하", 1, 0);
}

// ============================================================
// ── 속도 / Pitch / Roll ──────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateSpeed(float speed) {
  if (!_lcd || !_tft) return;
  // 7세그먼트 속도 숫자를 화면 가로 중앙에 배치한다.
  _lcd->draw_speed_decimal(speed, 60, 106, 3, LCD_OK, LCD_BG);
}

void MainDisplayDriver::_updatePitch(float pitch) {
  if (!_lcd || !_tft) return;
  char buf[16];
  snprintf(buf, sizeof(buf), "%+03d", (int)pitch);
  _tft->fillRect(P2_LEFT_VALUE_X, P2_ROW_Y(2), P2_VALUE_W, 16, LCD_BG);
  _lcd->draw16String(P2_LEFT_VALUE_X, P2_ROW_Y(2), LCD_ACCENT, LCD_BG, buf, 1, 0);
}

void MainDisplayDriver::_updateRoll(float roll) {
  if (!_lcd || !_tft) return;
  char buf[16];
  snprintf(buf, sizeof(buf), "%+03d", (int)roll);
  _tft->fillRect(P2_RIGHT_VALUE_X, P2_ROW_Y(2), P2_VALUE_W, 16, LCD_BG);
  _lcd->draw16String(P2_RIGHT_VALUE_X, P2_ROW_Y(2), LCD_TEXT, LCD_BG, buf, 1, 0);
}

// ============================================================
// ── 배터리 프로그레스 바 ─────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateBattery(float voltage) {
  if (_currentPage == 1) {
    drawProgressBar(10, 206, 220, 36);
    _battLastDrawMs = millis();
  } else if (_currentPage == 2) {
    // 센서 시트의 전압 셀
    if (!_lcd) return;
    char buf[12];
    if (voltage >= 1.0f) {
      snprintf(buf, sizeof(buf), "%.1fV", voltage);
    } else {
      snprintf(buf, sizeof(buf), "--.-V");
    }
    _tft->fillRect(P2_LEFT_VALUE_X, P2_ROW_Y(1), P2_VALUE_W, 16, LCD_BG);
    uint16_t color = (voltage < 1.0f)  ? (uint16_t)LCD_MUTED
                   : (voltage < 44.0f) ? (uint16_t)LCD_ERROR
                   : (voltage < 46.0f) ? (uint16_t)LCD_WARNING
                                       : (uint16_t)LCD_OK;
    _lcd->draw16String(P2_LEFT_VALUE_X, P2_ROW_Y(1), color, LCD_BG, buf, 1, 0);
    _battLastDrawMs = millis();
  }
  _lastBatteryVoltageTenths = (voltage >= 1.0f)
                            ? (int16_t)(voltage * 10.0f + 0.5f)
                            : -1;
  _lastBatterySocDisplay = (int16_t)gMainBatteryInfo.soc_percent;
  _lastBatteryRemainTenths =
      (int16_t)(gMainBatteryInfo.remain_time_h * 10.0f + 0.5f);
}

void MainDisplayDriver::_updateVolLimit(uint8_t pct) {
  if (!_tft) return;
  const uint16_t color = (uint16_t)LCD_ERROR;

  // 계기판 전체를 현재 위치에서 왼쪽으로 10px 이동한다.
  const int cx = 46;
  const int cy = 135;
  const int radius = 36;
  const float pi = (float)M_PI;
  const bool redrawGauge = (_lastVolLimit == 0xFF);

  if (redrawGauge) {
    // 최초 표시 또는 화면 복구 때만 고정 계기판을 다시 그린다.
    _tft->fillRect(0, 92, 94, 82, LCD_BG);

    for (int degree = 90; degree < 270; degree += 5) {
      const float a1 = degree * pi / 180.0f;
      const float a2 = (degree + 5) * pi / 180.0f;
      const int x1 = cx + (int)(radius * cosf(a1));
      const int y1 = cy - (int)(radius * sinf(a1));
      const int x2 = cx + (int)(radius * cosf(a2));
      const int y2 = cy - (int)(radius * sinf(a2));
      _tft->drawLine(x1,     y1, x2,     y2, LCD_MUTED);
      _tft->drawLine(x1 + 1, y1, x2 + 1, y2, LCD_MUTED);
    }

    for (int degree = 90; degree <= 270; degree += 30) {
      const float angle = degree * pi / 180.0f;
      const int outerX = cx + (int)(radius * cosf(angle));
      const int outerY = cy - (int)(radius * sinf(angle));
      const int innerRadius = (degree == 90 || degree == 180 || degree == 270) ? radius - 8 : radius - 5;
      const int innerX = cx + (int)(innerRadius * cosf(angle));
      const int innerY = cy - (int)(innerRadius * sinf(angle));
      _tft->drawLine(outerX,     outerY, innerX,     innerY, LCD_TEXT);
      _tft->drawLine(outerX + 1, outerY, innerX + 1, innerY, LCD_TEXT);
    }
  }

  const int needleRadius = radius - 10;
  auto drawNeedle = [&](uint8_t value, uint16_t needleColor) {
    const float angle = (270.0f - 1.8f * value) * pi / 180.0f;
    const int needleX = cx + (int)(needleRadius * cosf(angle));
    const int needleY = cy - (int)(needleRadius * sinf(angle));
    _tft->drawLine(cx,     cy,     needleX,     needleY,     needleColor);
    _tft->drawLine(cx - 1, cy,     needleX - 1, needleY,     needleColor);
    _tft->drawLine(cx + 1, cy,     needleX + 1, needleY,     needleColor);
    _tft->drawLine(cx,     cy - 1, needleX,     needleY - 1, needleColor);
    _tft->drawLine(cx,     cy + 1, needleX,     needleY + 1, needleColor);
  };

  // 값 변경 시 이전 바늘만 지우고 새 바늘을 그린다.
  if (!redrawGauge) {
    drawNeedle(_lastVolLimit, LCD_BG);
    _tft->fillCircle(cx, cy, 4, LCD_BG);
  }
  drawNeedle(pct, color);
  _tft->fillCircle(cx, cy, 4, LCD_TEXT);

  // 계기판 중앙 상단에 현재 리미트 값을 검정색 2자리 7세그먼트로 표시한다.
  // 표시 범위는 00~99이며 실제 100%도 99%로 제한한다.
  const uint8_t displayPct = (pct > 99) ? 99 : pct;
  _tft->fillRect(cx - 26, 68, 56, 18, LCD_BG);
  // 동일한 7세그먼트를 1px 겹쳐 그려 크기는 유지하고 획만 굵게 한다.
  _lcd->draw7Number(displayPct, 25, 68, 1, LCD_TEXT, LCD_BG, 2, 0);
  _lcd->draw7Number(displayPct, 26, 68, 1, LCD_TEXT, LCD_BG, 2, 0);
  _lcd->draw7Number(displayPct, 25, 69, 1, LCD_TEXT, LCD_BG, 2, 0);
  _tft->setTextSize(2);
  _tft->setTextColor(LCD_TEXT, LCD_BG);
  _tft->setCursor(55, 68);
  _tft->print("%");
  _tft->setTextSize(1);

  if (redrawGauge) {
    // 투명 배경으로 1px 겹쳐 그려 글자를 굵게 표시한다.
    _tft->setTextColor(LCD_TEXT);
    auto drawBoldLabel = [&](int x, int y, const char* text) {
      _tft->setCursor(x, y);
      _tft->print(text);
      _tft->setCursor(x + 1, y);
      _tft->print(text);
    };
    // 인덱스 문자는 호와 눈금 바깥쪽에 배치하여 겹침을 방지한다.
    drawBoldLabel(52, 95,  "MAX");
    drawBoldLabel(52, 159, "0");
  }
}

// ============================================================
// ── 온도 / 전류 ──────────────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateMotorTemp(int16_t temp) {
  if (!_lcd || !_tft) return;
  char buf[12];
  snprintf(buf, sizeof(buf), "%d°C", temp);
  _tft->fillRect(P2_LEFT_VALUE_X, P2_ROW_Y(0), P2_VALUE_W, 16, LCD_BG);
  uint16_t color = (temp > 80) ? (uint16_t)LCD_ERROR : (temp > 70) ? (uint16_t)LCD_WARNING : (uint16_t)LCD_OK;
  _lcd->draw16String(P2_LEFT_VALUE_X, P2_ROW_Y(0), color, LCD_BG, buf, 1, 0);
}

void MainDisplayDriver::_updateFetTemp(int16_t temp) {
  if (!_lcd || !_tft) return;
  char buf[12];
  snprintf(buf, sizeof(buf), "%d°C", temp);
  _tft->fillRect(P2_RIGHT_VALUE_X, P2_ROW_Y(0), P2_VALUE_W, 16, LCD_BG);
  uint16_t color = (temp > 80) ? (uint16_t)LCD_ERROR : (temp > 70) ? (uint16_t)LCD_WARNING : (uint16_t)LCD_OK;
  _lcd->draw16String(P2_RIGHT_VALUE_X, P2_ROW_Y(0), color, LCD_BG, buf, 1, 0);
}

void MainDisplayDriver::_updateMotorCurrent(int16_t current) {
  if (!_lcd || !_tft) return;
  char buf[16];
  snprintf(buf, sizeof(buf), "%.1fA", current / 100.0f);
  _tft->fillRect(P2_RIGHT_VALUE_X, P2_ROW_Y(1), P2_VALUE_W, 16, LCD_BG);
  _lcd->draw16String(P2_RIGHT_VALUE_X, P2_ROW_Y(1), LCD_ACCENT, LCD_BG, buf, 1, 0);
}

void MainDisplayDriver::_updateRpm(int16_t rpm1, int16_t rpm2) {
  if (!_lcd || !_tft) return;
  char b1[8], b2[8];
  snprintf(b1, sizeof(b1), "%d", rpm1);
  snprintf(b2, sizeof(b2), "%d", rpm2);
  _tft->fillRect(P2_LEFT_VALUE_X, P2_ROW_Y(8), P2_VALUE_W, 16, LCD_BG);
  _tft->fillRect(P2_RIGHT_VALUE_X, P2_ROW_Y(8), P2_VALUE_W, 16, LCD_BG);
  _lcd->draw16String(P2_LEFT_VALUE_X, P2_ROW_Y(8), LCD_TEXT, LCD_BG, b1, 1, 0);
  _lcd->draw16String(P2_RIGHT_VALUE_X, P2_ROW_Y(8), LCD_TEXT, LCD_BG, b2, 1, 0);
}

void MainDisplayDriver::_updatePwm(int16_t lpwm, int16_t rpwm) {
  if (!_lcd || !_tft) return;
  char b1[8], b2[8];
  snprintf(b1, sizeof(b1), "%d", lpwm);
  snprintf(b2, sizeof(b2), "%d", rpwm);
  _tft->fillRect(P2_LEFT_VALUE_X, P2_ROW_Y(9), P2_VALUE_W, 16, LCD_BG);
  _tft->fillRect(P2_RIGHT_VALUE_X, P2_ROW_Y(9), P2_VALUE_W, 16, LCD_BG);
  _lcd->draw16String(P2_LEFT_VALUE_X, P2_ROW_Y(9), LCD_WARNING, LCD_BG, b1, 1, 0);
  _lcd->draw16String(P2_RIGHT_VALUE_X, P2_ROW_Y(9), LCD_WARNING, LCD_BG, b2, 1, 0);
}

void MainDisplayDriver::_updateSensorSheet() {
  if (!_lcd || !_tft) return;

  auto drawValue = [&](int x, int row, uint16_t color, const char* value) {
    const int valueY = P2_ROW_Y(row);
    _tft->fillRect(x, valueY, P2_VALUE_W, 16, LCD_BG);
    _lcd->draw16String(x, valueY, color, LCD_BG, value, 1, 0);
  };

  if (!_sensorSheetInitialized) {
    static const char* leftLabels[] = {
      "모터", "전압", "Pitch", "장애물", "V1", "제한", "클루즈", "가속", "RPM-L", "PWM-L"
    };
    static const char* rightLabels[] = {
      "FET", "전류", "Roll", "FNR", "V2", "비상", "제동", "감속", "RPM-R", "PWM-R"
    };

    _tft->fillRect(P2_TABLE_X, P2_TABLE_Y, P2_TABLE_W, P2_TABLE_H, LCD_BG);
    _tft->drawRect(P2_TABLE_X, P2_TABLE_Y, P2_TABLE_W, P2_TABLE_H, LCD_MUTED);
    for (int row = 1; row < 10; row++) {
      _tft->drawFastHLine(P2_TABLE_X, P2_TABLE_Y + row * P2_TABLE_ROW_H,
                          P2_TABLE_W, LCD_MUTED);
    }
    const int adcRowY = P2_TABLE_Y + 4 * P2_TABLE_ROW_H;
    const int lowerRowsY = adcRowY + P2_TABLE_ROW_H;
    _tft->drawFastVLine(P2_TABLE_X + 52, P2_TABLE_Y, adcRowY - P2_TABLE_Y, LCD_MUTED);
    _tft->drawFastVLine(P2_TABLE_X + 52, lowerRowsY + P2_TABLE_ROW_H,
                        P2_TABLE_Y + P2_TABLE_H - lowerRowsY - P2_TABLE_ROW_H, LCD_MUTED);
    _tft->drawFastVLine(P2_TABLE_X + 116, P2_TABLE_Y, P2_TABLE_H, LCD_MUTED);
    _tft->drawFastVLine(P2_TABLE_X + 168, P2_TABLE_Y, adcRowY - P2_TABLE_Y, LCD_MUTED);
    _tft->drawFastVLine(P2_TABLE_X + 168, lowerRowsY, P2_TABLE_Y + P2_TABLE_H - lowerRowsY, LCD_MUTED);
    _tft->drawFastVLine(P2_ADC_LEFT_VALUE_X - 2, adcRowY, P2_TABLE_ROW_H, LCD_MUTED);
    _tft->drawFastVLine(P2_ADC_RIGHT_VALUE_X - 2, adcRowY, P2_TABLE_ROW_H, LCD_MUTED);
    _tft->drawFastVLine(P2_LIMIT_VALUE_X - 2, lowerRowsY, P2_TABLE_ROW_H, LCD_MUTED);

    for (int row = 0; row < 10; row++) {
      const int labelY = P2_ROW_Y(row);
      _lcd->draw16String(P2_LEFT_LABEL_X, labelY, LCD_MUTED, LCD_BG, leftLabels[row], 1, 0);
      _lcd->draw16String(P2_RIGHT_LABEL_X, labelY, LCD_MUTED, LCD_BG, rightLabels[row], 1, 0);
      if (row != 4) {
        if (row != 5) drawValue(P2_LEFT_VALUE_X, row, LCD_TEXT, "--");
        drawValue(P2_RIGHT_VALUE_X, row, LCD_TEXT, "--");
      }
    }

    _sensorSheetInitialized = true;
    _lastFnrBits = 0xFF;
    _lastObstacleDist = -99.0f;
    _lastVol1 = -99.0f;
    _lastVol2 = -99.0f;
    _lastAdcRaw1 = 0xFFFF;
    _lastAdcRaw2 = 0xFFFF;
    _lastAdcRaw3 = 0xFFFF;
    _lastLmDisp = -1.0f;
    _lastEmergency = 0xFF;
    _lastCruse = 0xFF;
    _lastBrekeDelay = -99.0f;
    _lastAccelRate = -99.0f;
    _lastDecelRate = -99.0f;
  }

  const float curDist = pObstacle ? pObstacle->getDistance() : -1.0f;
  if (fabsf(curDist - _lastObstacleDist) > 0.01f) {
    char buf[12];
    if (curDist < 0.0f) snprintf(buf, sizeof(buf), "--");
    else snprintf(buf, sizeof(buf), "%.2fm", curDist);
    drawValue(P2_LEFT_VALUE_X, 3, LCD_TEXT, buf);
    _lastObstacleDist = curDist;
  }

  const VEHICLE_ACTION action =
      (VEHICLE_ACTION)gVehicleStatus.vehicleStatus.vehicleAction;
  const char* fnrText = "중립";
  uint16_t fnrColor = LCD_MUTED;
  uint8_t fnrBits = 0;
  switch (action) {
    case ACTION_JENJIN:
    case ACTION_TURN_LEFT_FF:
    case ACTION_TURN_RIGHT_FF:
      fnrText = "전진";
      fnrColor = LCD_OK;
      fnrBits = 1;
      break;
    case ACTION_HUJIN:
    case ACTION_TURN_LEFT_RR:
    case ACTION_TURN_RIGHT_RR:
      fnrText = "후진";
      fnrColor = LCD_ERROR;
      fnrBits = 2;
      break;
    default:
      break;
  }
  if (fnrBits != _lastFnrBits) {
    drawValue(P2_RIGHT_VALUE_X, 3, fnrColor, fnrText);
    _lastFnrBits = fnrBits;
  }

  char buf[16];
  const float curVol1 = gSpeedInfo.throttle1;
  const float curVol2 = gSpeedInfo.throttle2;
  const float curLimit = gSpeedInfo.volumeLimit;
  const bool adcValid = pRelay && pRelay->adc_samples_valid;
  const uint16_t raw1 = adcValid ? pRelay->adc_raw1 : 0xFFFF;
  const uint16_t raw2 = adcValid ? pRelay->adc_raw2 : 0xFFFF;
  const uint16_t raw3 = adcValid ? pRelay->adc_raw3 : 0xFFFF;
  if (fabsf(curVol1 - _lastVol1) > 0.004f || raw1 != _lastAdcRaw1) {
    if (adcValid) snprintf(buf, sizeof(buf), "%.2f/%04u", curVol1, (unsigned)raw1);
    else snprintf(buf, sizeof(buf), "%.2f/----", curVol1);
    _tft->fillRect(P2_ADC_LEFT_VALUE_X, P2_ROW_Y(4), P2_ADC_VALUE_W, 16, LCD_BG);
    _lcd->draw16String(P2_ADC_LEFT_VALUE_X, P2_ROW_Y(4), LCD_ACCENT, LCD_BG, buf, 1, 0);
    _lastVol1 = curVol1;
    _lastAdcRaw1 = raw1;
  }
  if (fabsf(curVol2 - _lastVol2) > 0.004f || raw2 != _lastAdcRaw2) {
    if (adcValid) snprintf(buf, sizeof(buf), "%.2f/%04u", curVol2, (unsigned)raw2);
    else snprintf(buf, sizeof(buf), "%.2f/----", curVol2);
    _tft->fillRect(P2_ADC_RIGHT_VALUE_X, P2_ROW_Y(4), P2_ADC_VALUE_W, 16, LCD_BG);
    _lcd->draw16String(P2_ADC_RIGHT_VALUE_X, P2_ROW_Y(4), LCD_ACCENT, LCD_BG, buf, 1, 0);
    _lastVol2 = curVol2;
    _lastAdcRaw2 = raw2;
  }
  if (fabsf(curLimit - _lastLmDisp) > 0.004f || raw3 != _lastAdcRaw3) {
    if (adcValid) snprintf(buf, sizeof(buf), "%.2f/%04u", curLimit, (unsigned)raw3);
    else snprintf(buf, sizeof(buf), "%.2f/----", curLimit);
    _tft->fillRect(P2_LIMIT_VALUE_X, P2_ROW_Y(5), P2_LIMIT_VALUE_W, 16, LCD_BG);
    _lcd->draw16String(P2_LIMIT_VALUE_X, P2_ROW_Y(5), LCD_WARNING, LCD_BG, buf, 1, 0);
    _lastLmDisp = curLimit;
    _lastAdcRaw3 = raw3;
  }

  const uint8_t emergency = gVehicleStatus.button_status.emergency ? 0 : 1;
  const uint8_t cruise = gVehicleStatus.button_status.cruse ? 1 : 0;
  if (emergency != _lastEmergency) {
    drawValue(P2_RIGHT_VALUE_X, 5, emergency ? LCD_ERROR : LCD_MUTED,
              emergency ? "ON" : "--");
    _lastEmergency = emergency;
  }
  if (cruise != _lastCruse) {
    drawValue(P2_LEFT_VALUE_X, 6, cruise ? LCD_OK : LCD_MUTED,
              cruise ? "ON" : "--");
    _lastCruse = cruise;
  }

  const float brakeDelay = gCfg.brekeDelay;
  const float accelRate = gCfg.accelRate;
  const float decelRate = gCfg.decelRate;
  if (fabsf(brakeDelay - _lastBrekeDelay) > 0.5f) {
    snprintf(buf, sizeof(buf), "%03d", (int)brakeDelay);
    drawValue(P2_RIGHT_VALUE_X, 6, LCD_TEXT, buf);
    _lastBrekeDelay = brakeDelay;
  }
  if (fabsf(accelRate - _lastAccelRate) > 0.001f) {
    snprintf(buf, sizeof(buf), "%.2f", accelRate);
    drawValue(P2_LEFT_VALUE_X, 7, LCD_TEXT, buf);
    _lastAccelRate = accelRate;
  }
  if (fabsf(decelRate - _lastDecelRate) > 0.001f) {
    snprintf(buf, sizeof(buf), "%.2f", decelRate);
    drawValue(P2_RIGHT_VALUE_X, 7, LCD_TEXT, buf);
    _lastDecelRate = decelRate;
  }
}

// ============================================================
// ============================================================
// ── 주행시간 레이블: 한 번만 그림 (drawMainScreen Page1 호출) ──
// ============================================================
void MainDisplayDriver::_drawDriveTimeLabels() {
  if (!_lcd) return;
  _lcd->fillRect(0, DT_Y, SCREEN_WIDTH, PAIRING_AREA_H, LCD_BG);
  _lcd->draw16String(DT_X_LYY, DT_Y, LCD_TEXT, LCD_BG, "년",  1, 0);
  _lcd->draw16String(DT_X_LMO, DT_Y, LCD_TEXT, LCD_BG, "개월", 1, 0);
  _lcd->draw16String(DT_X_LDD, DT_Y, LCD_TEXT, LCD_BG, "일",  1, 0);
  _lcd->draw16String(DT_X_LHH, DT_Y, LCD_TEXT, LCD_BG, "시간", 1, 0);
  _lcd->draw16String(DT_X_LMM, DT_Y, LCD_TEXT, LCD_BG, "분",  1, 0);
  _lcd->draw16String(DT_X_LSS, DT_Y, LCD_TEXT, LCD_BG, "초",  1, 0);
  _lastDriveTimeSec = 0xFFFFFFFF;  // 다음 _updateTongsin()에서 숫자 강제 갱신
}

// ============================================================
// ── 누적 주행시간 표시 ────────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateTongsin() {
  if (!_lcd) return;

  // 값이 바뀐 경우에만 숫자 영역만 갱신 (레이블은 drawMainScreen에서 고정)
  if (gSpeedInfo.totalDriveTimeSec != _lastDriveTimeSec) {
    _lastDriveTimeSec = gSpeedInfo.totalDriveTimeSec;

    uint32_t t  = _lastDriveTimeSec;
    uint32_t ss = t % 60;   t /= 60;
    uint32_t mm = t % 60;   t /= 60;
    uint32_t hh = t % 24;   t /= 24;
    uint32_t dd = t % 30;   t /= 30;   // 1개월=30일 근사
    uint32_t mo = t % 12;   t /= 12;
    uint32_t yy = t;

    char num[4];
    auto drawNum = [&](int x, uint32_t v) {
      snprintf(num, sizeof(num), "%02lu", (unsigned long)v);
      _lcd->fillRect(x, DT_Y, DT_NW, PAIRING_AREA_H, LCD_BG);
      _lcd->draw16String(x, DT_Y, LCD_ACCENT, LCD_BG, num, 1, 0);
    };
    drawNum(DT_X_YY, yy);
    drawNum(DT_X_MO, mo);
    drawNum(DT_X_DD, dd);
    drawNum(DT_X_HH, hh);
    drawNum(DT_X_MM, mm);
    drawNum(DT_X_SS, ss);
  }

  // 경고 아이콘 행
  _updateWarningIcons();
}

// ============================================================
// ── 경고 아이콘 ──────────────────────────────────────────────
// ============================================================
void MainDisplayDriver::_updateWarningIcons() {
  if (!_lcd || !_tft) return;

  // 1 초 점멸 타이머
  unsigned long now = millis();
  if (now - _lastToggleMs >= 1000) {
    _lastToggleMs = now;
    _blinkState   = !_blinkState;
  }

  const RemoteESPNow::RemoteControlSnapshot remote =
      pEspNow ? pEspNow->getRemoteControlSnapshot() : RemoteESPNow::RemoteControlSnapshot{};
  const bool   connected = remote.legacyFresh || remote.tagFresh;
  const int    connX = 25,  spaceX = 36;
  const int    obsX  = connX  + spaceX;
  const int    tiltX = obsX   + spaceX;
  const int    sprayX= tiltX  + spaceX;
  const int    brakeX= sprayX + spaceX;
  const int    batX  = SCREEN_WIDTH - 50;
  const int    iconY = 270;

  const uint8_t obstacle = gSystemFlag.obstacle != 0;
  const uint8_t tilt = gSystemFlag.tilt != 0;
  const uint8_t spray = gSystemFlag.spray != 0;
  const uint8_t brake = gSystemFlag.emb != 0;
  if (_lastConnectionIcon != connected) {
    _lcd->drawConnectionIcon(connX, iconY - 20, connected);
    _lastConnectionIcon = connected;
  }
  if (_lastObstacleIcon != obstacle) {
    _lcd->drawObstacleIcon(obsX, iconY, obstacle);
    _lastObstacleIcon = obstacle;
  }
  if (_lastTiltIcon != tilt) {
    _lcd->drawTiltIcon(tiltX, iconY, tilt);
    _lastTiltIcon = tilt;
  }
  if (_lastSprayIcon != spray) {
    _lcd->drawSprayIcon(sprayX, iconY + 34, spray);
    _lastSprayIcon = spray;
  }
  if (_lastBrakeIcon != brake) {
    _lcd->drawBrakeICON(brakeX, iconY, brake);
    _lastBrakeIcon = brake;
  }

  const bool needCharge = gMainBatteryInfo.need_charge;
  const bool chargeWarn = needCharge && _blinkState;
  const float soc = fminf(100.0f, fmaxf(0.0f, gMainBatteryInfo.soc_percent));
  const int8_t batteryIcon = needCharge ? (chargeWarn ? 24 : 23)
                                        : (int8_t)(22 * (soc / 100.0f));
  if (_lastBatteryIcon != batteryIcon) {
    _lcd->drawBatteryIcon(batX, iconY, soc, needCharge, chargeWarn);
    _lastBatteryIcon = batteryIcon;
  }
}

// ============================================================
// ── 방향 화살표 헬퍼 ─────────────────────────────────────────
// ============================================================
void MainDisplayDriver::_drawDirectionArrow(int cx, int cy, float angleDeg, uint16_t color) {
  if (!_tft) return;
  const float rad  = angleDeg * (float)M_PI / 180.0f;
  const int   len  = 15;

  int tipX  = cx + (int)(len * sinf(rad));
  int tipY  = cy - (int)(len * cosf(rad));

  float wing = len * 0.5f;
  int lx = cx + (int)(wing * sinf(rad + 2.4f));
  int ly = cy - (int)(wing * cosf(rad + 2.4f));
  int rx = cx + (int)(wing * sinf(rad - 2.4f));
  int ry = cy - (int)(wing * cosf(rad - 2.4f));

  _tft->fillTriangle(tipX, tipY, lx, ly, rx, ry, color);

  int tailX = cx - (int)(len * 0.4f * sinf(rad));
  int tailY = cy + (int)(len * 0.4f * cosf(rad));
  _tft->drawLine(cx,   cy,   tailX,   tailY,   color);
  _tft->drawLine(cx+1, cy,   tailX+1, tailY,   color);
  _tft->drawLine(cx,   cy+1, tailX,   tailY+1, color);
}

void MainDisplayDriver::_drawSpinIcon(int cx, int cy, bool ccw, uint16_t color) {
  if (!_tft) return;
  const int r = 15;
  for (int a = 0; a < 270; a += 10) {
    float r1 = a       * (float)M_PI / 180.0f;
    float r2 = (a+10)  * (float)M_PI / 180.0f;
    _tft->drawLine(cx + (int)(r*cosf(r1)), cy + (int)(r*sinf(r1)),
                   cx + (int)(r*cosf(r2)), cy + (int)(r*sinf(r2)), color);
  }
  float arrowRad = (ccw ? 270 : 90) * (float)M_PI / 180.0f;
  int   ax = cx + (int)(r * cosf(arrowRad));
  int   ay = cy + (int)(r * sinf(arrowRad));
  float d  = ccw ? 1.0f : -1.0f;
  _tft->fillTriangle(ax, ay,
    ax + (int)(6*cosf(arrowRad + d*0.5f)), ay + (int)(6*sinf(arrowRad + d*0.5f)),
    ax + (int)(6*cosf(arrowRad - d*0.5f)), ay + (int)(6*sinf(arrowRad - d*0.5f)), color);
  _tft->drawCircle(cx, cy, 4, color);
}

// ============================================================
// ── 하드웨어 경보 오버레이 (페이지 1 전용) ─────────────────────
//
//  경보 박스 위치: x=5, y=66, w=230, h=98
//  (속도 표시 영역 y=70~162 을 덮음)
//
//  표시 조건: gVehicleStatus.vehicleStatus.{fet/motor/main_current}
//            이 gCfg.{MaxFetTemp/MaxMotorTemp/MaxCurrent} 초과 시
//
//  해제 시: 박스 지우고 속도 레이블 복구 + _lastSpeed 리셋
// ============================================================
void MainDisplayDriver::_updateAlarmOverlay() {
  if (!_lcd || !_tft) return;

  const VEHICLE_STATUS& vs = gVehicleStatus.vehicleStatus;
  const bool fetOver   = ((float)vs.fet_temperature   > gCfg.MaxFetTemp);
  const bool motorOver = ((float)vs.motor_temperature > gCfg.MaxMotorTemp);
  const bool currOver  = ((float)vs.main_current      > gCfg.MaxCurrent);
  const bool hwAlarm   = fetOver || motorOver || currOver;
  const uint8_t tilt   = gSystemFlag.tilt;   // 0=정상, 1=피치, 2=롤
  const bool voltAlarm = gAlarmMan.isVoltAlarm();
  const bool buttonEmergency = (gVehicleStatus.button_status.emergency == 0);
  const bool vcuEmergency = (gSystemFlag.bisang != 0);
  const bool emgStop = buttonEmergency || vcuEmergency;
  // 비상정지 시작 순간의 최초 발생 원인을 해제 시까지 유지한다.
  // 같은 갱신 주기에 동시에 감지되면 LOCAL을 우선 기록한다.
  if (!emgStop) {
    _emergencyFirstSource = 0;
  } else if (_emergencyFirstSource == 0) {
    _emergencyFirstSource = buttonEmergency ? 1 : 2;
  }
  // VCU EMB 오류 플래그 (CAN 수신 emb_error 비트)
  const bool embError  = (gSystemFlag.emb_error != 0);

  // 상태 키: bit0=hwAlarm, bit1-2=tilt level, bit3=voltAlarm, bit4=emgStop, bit5=embError
  const uint8_t key = (hwAlarm   ? 1u  : 0u)
                    | ((uint8_t)(tilt & 0x03u) << 1)
                    | (voltAlarm  ? 8u  : 0u)
                    | (emgStop    ? 16u : 0u)
                    | (embError   ? 32u : 0u)
                    | (buttonEmergency ? 64u : 0u)
                    | (vcuEmergency ? 128u : 0u);

  if (key == _lastAlarmKey) return;   // 상태 변화 없으면 리드로 안 함
  _lastAlarmKey = key;

  // 오버레이 박스 상수
  const int OX = 5, OY = 66, OW = 230, OH = 98;
  const uint16_t BG_HW   = 0x8000;   // 진한 빨강 (HW경보)
  const uint16_t BG_TILT = 0x000D;   // 진한 파랑 (기울기경보)
  const uint16_t ORG     = 0xFD40;   // 주황 테두리
  const uint16_t TILT_FG = 0x07FF;   // 시안 (기울기 텍스트)

  if (key == 0) {
    // ── 경보 해제: 속도 영역 복구 ───────────────────────────
    _tft->fillRect(OX, OY, OW, OH, LCD_BG);
    const char* speedLabel = "속도 (Km/h)";
    int slw = _lcd->draw16Length(speedLabel, 1);
    _lcd->draw16String((SCREEN_WIDTH - slw) / 2 + 16, 68, LCD_TEXT, LCD_BG, speedLabel, 1, 0);
    _lastSpeed = -99.9f;   // 캐시 리셋 → 이번 update()에서 즉시 재그리기
    _lastVolLimit = 0xFF;   // 경보 오버레이에 가려졌던 계기판을 다시 그리도록 함
    _lastLiftBits = 0xFF;
    return;
  }

  // ── 경보 배경·테두리 ─────────────────────────────────────
  const uint16_t BG = (hwAlarm || emgStop || embError) ? BG_HW : BG_TILT;
  _tft->fillRect(0, 82, OX, 84, LCD_BG);
  _tft->fillRect(OX, OY, OW, OH, BG);
  _tft->drawRect(OX,   OY,   OW,   OH,   LCD_ERROR);
  _tft->drawRect(OX+1, OY+1, OW-2, OH-2, ORG);

  // ── Line 1: 헤더 ────────────────────────────────────────
  const int alarmTypes = (hwAlarm ? 1 : 0) + (tilt ? 1 : 0) + (voltAlarm ? 1 : 0) + (emgStop ? 1 : 0) + (embError ? 1 : 0);
  const char* hdr = (alarmTypes > 1)  ? "!! 복합 경보 !!"
                  : embError           ? "!! 전자브레이크 오류 !!"
                  : emgStop           ? "!! 비상정지 !!"
                  : hwAlarm            ? "!! 하드웨어 경보 !!"
                  : voltAlarm          ? "!! 저전압 경보 !!"
                                       : "!! 기울기 경보 !!";
  int hw = _lcd->draw16Length(hdr, 1);
  _lcd->draw16String((SCREEN_WIDTH - hw) / 2, OY + 6, YELLOW, BG, hdr, 1, 0);

  // ── Line 2: 경보 유형 ────────────────────────────────────
  char typeStr[48] = "";
  if (tilt == 1)    snprintf(typeStr, sizeof(typeStr), " 전후 과경사");
  else if (tilt==2) snprintf(typeStr, sizeof(typeStr), "좌우 과경사");
  if (embError) {
    if (tilt) strncat(typeStr, " + ", sizeof(typeStr) - strlen(typeStr) - 1);
    strncat(typeStr, "전자브레이크 오류", sizeof(typeStr) - strlen(typeStr) - 1);
  }
  if (emgStop) {
    if (tilt || embError) strncat(typeStr, " + ", sizeof(typeStr) - strlen(typeStr) - 1);
    const char* emergencySource = (_emergencyFirstSource == 1)
                                ? "비상정지 최초: LOCAL"
                                : "비상정지 최초: VCU";
    strncat(typeStr, emergencySource, sizeof(typeStr) - strlen(typeStr) - 1);
  }
  if (voltAlarm) {
    if (tilt || emgStop || embError) strncat(typeStr, " + ", sizeof(typeStr) - strlen(typeStr) - 1);
    strncat(typeStr, "저전압", sizeof(typeStr) - strlen(typeStr) - 1);
  }
  if (hwAlarm) {
    if (tilt || voltAlarm || emgStop || embError) strncat(typeStr, " + ", sizeof(typeStr) - strlen(typeStr) - 1);
    if (fetOver)   strncat(typeStr, "FET과열 ",  sizeof(typeStr) - strlen(typeStr) - 1);
    if (motorOver) strncat(typeStr, "모터과열 ", sizeof(typeStr) - strlen(typeStr) - 1);
    if (currOver)  strncat(typeStr, "과전류",    sizeof(typeStr) - strlen(typeStr) - 1);
  }
  int tw = _lcd->draw16Length(typeStr, 1);
  _lcd->draw16String((SCREEN_WIDTH - tw) / 2, OY + 26, ORG, BG, typeStr, 1, 0);

  // ── Line 3: 수치 정보 ────────────────────────────────────
  char line3[48];
  if (embError && !hwAlarm && !tilt && !voltAlarm && !emgStop) {
    snprintf(line3, sizeof(line3), "VCU EMB 오류 감지");
  } else if (emgStop && !hwAlarm && !tilt && !voltAlarm) {
    snprintf(line3, sizeof(line3), "구동 출력 차단");
  } else if (voltAlarm && !hwAlarm && !tilt && !emgStop) {
    // 저전압 단독: SOC 20% 이하 (납산 약 23.32V 이하)
    snprintf(line3, sizeof(line3), "현재:%.1fV  SOC=%.0f%%",
             gMainBatteryInfo.v_display,
             gMainBatteryInfo.soc_percent);
  } else if (tilt) {
    snprintf(line3, sizeof(line3), "P:%.0f°(%.0f) R:%.0f°(%.0f)",
             fabsf(gSensorData.imu.pitch), gCfg.tiltAlarm,
             fabsf(gSensorData.imu.roll),  gCfg.tiltAlarm);
  } else {
    snprintf(line3, sizeof(line3), "FET:%d°C  모터:%d°C",
             vs.fet_temperature, vs.motor_temperature);
  }
  int l3w = _lcd->draw16Length(line3, 1);
  _lcd->draw16String((SCREEN_WIDTH - l3w) / 2, OY + 48,
                     tilt ? TILT_FG : WHITE, BG, line3, 1, 0);

  // ── Line 4: 보조 수치 ────────────────────────────────────
  char line4[48];
  if (embError && !hwAlarm && !tilt && !voltAlarm && !emgStop) {
    snprintf(line4, sizeof(line4), "전자브레이크를 점검 하세요");
  } else if (emgStop && !hwAlarm && !tilt && !voltAlarm) {
    snprintf(line4, sizeof(line4), "비상 해제 후 주행하세요");
  } else if (voltAlarm && !hwAlarm && !tilt && !emgStop) {
    // 저전압 단독: 충전 안내
    snprintf(line4, sizeof(line4), "배터리를 충전하세요!");
  } else if (hwAlarm) {
    snprintf(line4, sizeof(line4), "전류:%dA  (한계%.0fA)",
             vs.main_current, gCfg.MaxCurrent);
  } else {
    // tilt only
    snprintf(line4, sizeof(line4), "%s 경보  현재:%.1f°",
             (tilt == 1) ? "전후" : "좌우",
             (tilt == 1) ? fabsf(gSensorData.imu.pitch)
                         : fabsf(gSensorData.imu.roll));
  }
  int l4w = _lcd->draw16Length(line4, 1);
  _lcd->draw16String((SCREEN_WIDTH - l4w) / 2, OY + 68, WHITE, BG, line4, 1, 0);
}
