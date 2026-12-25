#pragma once
// clang-format off
#include <stdint.h>
#include "../../../inc/typedef.h"

// 전방 선언
class smLCD;

// ============================================================
// 항목 정의 구조체
// ============================================================
struct SetupItemDef {
  const char* label;
  float       minVal;
  float       maxVal;
  float       step;
  float*      pValue;   // gCfg 멤버 포인터 (런타임 결정)
  bool        isInt;    // true → uint16_t 로 처리
  bool        hideVal;  // true → 값/프로그레스바 표시 안 함
  const char* labelAlt; // hideVal==true 일 때 OFF 상태 레이블 (nullptr이면 사용 안 함)
  uint8_t*    pByteValue;
};

// ============================================================
// MenuSetting 클래스
//   - X2 글자 크기 / 6항목 페이지 방식
//   - UP/DOWN: 값 증감  LEFT/RIGHT: 항목 이동 (페이지 자동 전환)
//   - SETUP 버튼: 저장   SETUP 5초: 기본값 복원
// ============================================================
class MenuSetting {
 public:
  static const int ITEM_COUNT    = 28;  // 총 항목 수
  static const int ITEMS_PER_PAGE = 5;  // 한 페이지에 표시할 항목 수

  MenuSetting();

  void setLCD(smLCD* lcd);

  // 메뉴 진입 시 초기화
  void enter();

  // 주기적 화면 갱신 (TaskManager 루프)
  void Drawing_setup_menu();

  // 조이스틱 입력
  void setup_menu_input(float joy_x, float joy_y, bool setup_btn_pressed);

  // 버튼 직접 입력 (BTN_UP/DOWN/LEFT/RIGHT)
  void input_button(uint8_t buttonId, bool pressed);

  // EEPROM 저장 / 로드 / 기본값 복원
  void saveSettings();
  void loadSettings();
  void resetToDefaults();

  // SETUP 버튼 누름 시간 통보 (0 = 떼어진 상태)
  void notifySetupBtnHeld(uint32_t held_ms);

 private:
  smLCD*   _lcd;
  int      _itemIndex;    // 전체 항목 인덱스 (0 ~ ITEM_COUNT-1)
  int      _pageTopIdx;   // 현재 페이지 첫 항목 인덱스
  bool     _dirty;
  bool     _initDone;
  uint32_t _lastInputMs;
  uint32_t _lastBtnMs;
  bool     _resetNotified;
  uint32_t _resetHeldStartMs;  // 설정메뉴에서 SETUP 누름 시작 시각 (glitch 보호용)
  uint8_t  _lastTagPairStatus = 0xFF;

  void _initItems();
  void _drawFull();                           // 현재 페이지 전체 그리기
  void _drawItem(int listPos, bool selected); // listPos: 0~5 화면 내 위치
  void _drawItemValOnly(int listPos);         // 값/바 영역만 갱신 (레이블 유지)
  void _drawPageIndicator();
  void _changeValue(int dir);
  void _moveCursor(int dir);                  // 항목 이동 + 페이지 갱신

  SetupItemDef _items[ITEM_COUNT];
  static float  _imuZeroDummy;    // IMU 영점 액션 트리거용 더미 변수
};

// 전역 인스턴스 선언
extern MenuSetting gMenuSetting;
