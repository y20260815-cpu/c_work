// clang-format off
#pragma once
#include <Arduino.h>
#include "../../../inc/typedef.h"   // VEHICLE_ACTION, YBCAR_MODE, MAIN_BATTERY_INFO 등

// Forward declarations
class smLCD;
class Adafruit_ILI9341;

// MAC 주소를 매 N회 갱신
#define DRAW_CNT_RESET 100

// ── 좌우 방향지시 릴레이 깜박 주기 (ms) ─────────────────────
// ON 시간 = 이 값, OFF 시간 = 이 값  (총 주기 = 2배)
#define TURN_SIGNAL_BLINK_MS  300 //500
// 좌표 상수 (smLCD.h 와 중복 방지용 — smLCD.h를 포함하지 않으므로 여기서 선언)
#define LOCAL_PROGRESS_BAR_X  10
#define LOCAL_PROGRESS_BAR_Y  230

// ── 통신 상태 표현 구조체 ────────────────────────────────────
typedef struct {
  uint8_t  index;
  uint16_t state_color;
  char     msg[32];
} STATE_INFO;

/**
 * @class MainDisplayDriver
 * @brief 메인 주행 화면의 실시간 갱신을 전담하는 드라이버 클래스
 *
 * - YbRemocon 에서 LCD 표시 로직 전체를 이관
 * - 이전 값 캐시로 변경된 항목만 LCD 재드로우 (불필요한 SPI 트랜잭션 방지)
 * - gMainDisplay.update() 한 줄로 200ms 주기 갱신
 */
class MainDisplayDriver {
public:
  MainDisplayDriver();

  /// LCD 포인터 주입 (TaskManager::begin() 이후 호출)
  void setLCD(smLCD* lcd);

  /// 메인 화면 초기 그리기 (모드 전환·재부팅 후 한 번 호출)
  void drawMainScreen();

  /// 200ms 주기로 호출 – 변경된 항목만 갱신
  void update();

  // ── 개별 항목 공개 갱신 함수 (외부에서도 직접 호출 가능) ──
  void showVehicleDirection (VEHICLE_ACTION action);
  void showVehicleSpeed     (float speed);
  void showVehiclePitch     (float pitch);
  void showVehicleRoll      (float roll);
  void showVehicleBattery   (float voltage);
  void showMotorTemp        (int16_t temp);
  void showFetTemp          (int16_t temp);
  void showMotorCurrent     (int16_t current);
  void showTongsinStatus    ();
  void showWarning          ();
  void drawProgressBar      (uint16_t x, uint16_t y, uint16_t w, uint16_t h);

  /// 페이지2 FNR 표시 즉시 갱신 (100ms 루프에서 호출)
  void updateButtonDisplay  ();

  /// 표시 페이지 전환 (1=주행화면, 2=진단화면) – drawMainScreen() 호출 전에 설정
  void setPage(int page);
  int  getPage() const { return _currentPage; }

private:
  smLCD*            _lcd  = nullptr;
  Adafruit_ILI9341* _tft  = nullptr;

  // ── 캐시 ─────────────────────────────────────────────────
  VEHICLE_ACTION _lastDirAction    = (VEHICLE_ACTION)0xFF;
  bool           _lastFnrDriveStandby = false;
  float          _lastSpeed        = -99.9f;
  float          _lastPitch        = -99.9f;
  float          _lastRoll         = -99.9f;
  float          _lastVoltage      = -1.0f;
  int16_t        _lastMotorTemp    = (int16_t)0x8000;
  int16_t        _lastFetTemp      = (int16_t)0x8000;
  int16_t        _lastMotorCurrent = (int16_t)0x8000;  // -32768 (절대 실제값과 다른 초기값)
  int16_t        _lastRpm1         = (int16_t)0x8000;
  int16_t        _lastRpm2         = (int16_t)0x8000;
  int16_t        _lastLeftPwm      = (int16_t)0x8000;
  int16_t        _lastRightPwm     = (int16_t)0x8000;
  bool           _sensorSheetInitialized = false;
  uint8_t        _lastFnrBits      = 0xFF;    // bit0=ff, bit1=rr
  float          _lastVol1         = -99.0f;
  float          _lastVol2         = -99.0f;
  uint16_t       _lastAdcRaw1      = 0xFFFF;
  uint16_t       _lastAdcRaw2      = 0xFFFF;
  uint16_t       _lastAdcRaw3      = 0xFFFF;
  float          _lastLmDisp       = -1.0f;   // limit 표시 캐시 (page 2 ROW5)
  uint8_t        _lastCruse        = 0xFF;    // 0=OFF, 1=ON, 0xFF=uninit
  uint8_t        _lastEmergency    = 0xFF;    // 0=OFF, 1=ON, 0xFF=uninit
  float          _lastObstacleDist = -99.0f;  // 장애물 거리 캐시 (m)
  uint8_t        _lastVolLimit      = 0xFF;   // 0-100%, 0xFF=uninit
  uint32_t       _lastDriveTimeSec  = 0xFFFFFFFF; // 주행시간 표시 캐시 (숫자만 갱신)
  float          _lastBrekeDelay    = -99.0f; // DAD 캐시
  float          _lastAccelRate     = -99.0f;
  float          _lastDecelRate     = -99.0f;

  // ── 배터리 주기 리프레시 타이머 ─────────────────────────
  unsigned long _battLastDrawMs = 0;      // 마지막 배터리 리드로잉 시각

  // ── 배터리 게이지 부분 리드로우 캐시 ─────────────────────
  int8_t   _lastFilledSegs = -1;  // 마지막으로 그린 채움 세그먼트 수 (-1=전체 리드로우)
  uint16_t _lastFillColor  = 0;   // 마지막 채움 색 (단계 변경 시 전체 리드로우)
  int16_t  _lastBatterySocDisplay = -1;
  int16_t  _lastBatteryRemainTenths = -1;
  bool     _batteryTextLabelsDrawn = false;
  bool     _batteryVoltageLabelsDrawn = false;
  int16_t  _lastBatteryVoltageTenths = -1;

  // ── 방향 아이콘 캐시 ─────────────────────────────────────
  float          _lastAngleDeg     = -999.0f;   // 마지막으로 그린 조향각
  bool           _lastArrowBlink   = false;      // 마지막으로 그린 점멸 상태
  bool           _lastLeftOn       = false;      // 마지막 좌 방향지시 상태
  bool           _lastRightOn      = false;      // 마지막 우 방향지시 상태
  uint8_t        _lastLiftBits     = 0xFF;
  uint8_t        _lastConnectionIcon = 0xFF;
  uint8_t        _lastObstacleIcon = 0xFF;
  uint8_t        _lastTiltIcon = 0xFF;
  uint8_t        _lastSprayIcon = 0xFF;
  uint8_t        _lastBrakeIcon = 0xFF;
  int8_t         _lastBatteryIcon = -1;

  // ── 점멸 타이머 ─────────────────────────────────────────
  unsigned long _lastBlinkMs  = 0;
  bool          _arrowBlink   = false;
  unsigned long _lastToggleMs = 0;
  bool          _blinkState   = false;


  // ── 현재 표시 페이지 (1=주행, 2=진단) ──────────────────
  int     _currentPage   = 1;
  uint8_t _lastAlarmKey  = 0xFF;   // 경보 오버레이 상태 캐시 (0=없음, bit0=HW, bit1-2=tilt, 0xFF=강제갱신)
  uint8_t _emergencyFirstSource = 0; // 0=없음, 1=LOCAL, 2=VCU

  // ── private 갱신 함수 (update() 내부에서 호출) ──────────
  void _updateDirection   (VEHICLE_ACTION action);
  void _updateLiftIndicator();
  void _updateSpeed       (float speed);
  void _updatePitch       (float pitch);
  void _updateRoll        (float roll);
  void _updateBattery     (float voltage);
  void _updateMotorTemp   (int16_t temp);
  void _updateFetTemp     (int16_t temp);
  void _updateMotorCurrent(int16_t current);
  void _updateRpm         (int16_t rpm1, int16_t rpm2);
  void _updatePwm         (int16_t lpwm, int16_t rpwm);
  void _updateSensorSheet ();
  void _updateVolLimit    (uint8_t pct);

  void _updateTongsin     ();
  void _drawDriveTimeLabels();   // 레이블(CYAN)을 한 번만 그림 – drawMainScreen() 에서 호출
  void _updateWarningIcons();
  void _updateAlarmOverlay();   // 하드웨어 경보 오버레이 (페이지1 전용)

  // ── 헬퍼 ─────────────────────────────────────────────────

  void       _drawDirectionArrow(int cx, int cy, float angleDeg, uint16_t color);
  void       _drawSpinIcon      (int cx, int cy, bool ccw,       uint16_t color);
};

/// 전역 인스턴스
extern MainDisplayDriver gMainDisplay;
