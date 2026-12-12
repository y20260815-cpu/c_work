#ifndef REMOTE_LCD_H
#define REMOTE_LCD_H

#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <SPI.h>
#include "../../inc/typedef.h"
#include "../espCan/espCan.h"
#include "menu_setting/menu_setting.h"

#define TFT_MOSI 26
#define TFT_SCLK 18
#define TFT_CS 25
#define TFT_DC 33
#define TFT_BL 4  // 백라이트 핀 (active-low: LOW = ON)
#define TFT_RST 0

constexpr uint16_t LCD_BG = 0xFFFF;
constexpr uint16_t LCD_TEXT = 0x0000;
constexpr uint16_t LCD_MUTED = 0x39E7;
constexpr uint16_t LCD_OK = 0x0320;
constexpr uint16_t LCD_ACCENT = 0x0413;
constexpr uint16_t LCD_WARNING = 0x9A60;
constexpr uint16_t LCD_ERROR = 0xB800;
constexpr uint16_t LCD_TRACK = 0xD6BA;

#define LOCAL_1ST_LINE_Y 166
#define LOCAL_2ND_LINE_Y LOCAL_1ST_LINE_Y + 20
#define LOCAL_3RD_LINE_Y LOCAL_2ND_LINE_Y + 20
#define INFO_NAME_X1  10
#define INFO_DATA_X1  50
#define INFO_NAME_X2  135
#define INFO_DATA_X2  175

#define BATTINFO_LINE_Y  250

#define LOCAL_BATTERY_LABEL_Y 210
#define LOCAL_PROGRESS_BAR_X 10
#define LOCAL_PROGRESS_BAR_Y 230

// Fixed area for pairing messages (x=10 start): ensures previous longer text is fully erased
#define PAIRING_AREA_X 10
#define PAIRING_AREA_H 16   // font is 16px high
#define PAIRING_AREA_W 230  // fixed width to cover any previous message
#define PAIRING_AREA_Y 250
#define PAIRING_AREA_Y1 (PAIRING_AREA_Y + PAIRING_AREA_H)
#define PAIRING_AREA_Y2 (PAIRING_AREA_Y1 + 24)  // for 3-line messages
#define MAC_RSSI_AREA_X 155


class smLCD {
 public:
  smLCD();

  // 초기화
  bool begin();

  // 화면 제어
  void clear();
  void setBrightness(uint8_t brightness);
  void displayOn();
  void displayOff();

  // 텍스트 출력
  void printText(const char* text, uint16_t x, uint16_t y, uint16_t color = LCD_TEXT);
  void printTextCentered(const char* text, uint16_t y, uint16_t color = LCD_TEXT);
  void setTextSize(uint8_t size);

  // 한글 지원 (16x16 조합형 폰트)
  int draw16String(int x, int y, uint16_t fgColor, uint16_t bgColor, const char* str,
                   uint8_t timesX = 1, uint8_t nobg = 0);
  int draw16Length(const char* str, uint8_t timesX = 1);

  // 상태 표시
  // void showButtonStatus(uint8_t buttonId, bool pressed);
  void showConnectionStatus(bool connected);
  // void showBatteryLevel(uint8_t percentage);
  void showRSSI(int8_t rssi);
  void update_lcd();

  // 차량 상태 표시
  // void showVehicleSpeed(uint8_t speed);
  // void showVehicleDirection(VEHICLE_ACTION action);
  // void showVehicleBattery(uint8_t percentage);
  // void showMotorTemp(int16_t temp);
  // void showMotorCurrent(uint16_t current);
  // void showFetTemp(int16_t temp);
  void drawBrakeICON(uint16_t iconX, uint16_t iconY, uint8_t status);
  void drawObstacleIcon(int x, int y, uint8_t detected);
  void drawTiltIcon(int x, int y, uint8_t tilted);
  void drawSprayIcon(int x, int y, uint8_t spray);
  void drawConnectionIcon(int x, int y, bool connected);
  // UI 그리기
  void drawMainScreen();
  void drawButton(uint16_t x, uint16_t y, uint16_t w, uint16_t h, const char* label, bool pressed);
  void drawProgressBar(uint16_t x, uint16_t y, uint16_t w, uint16_t h);
  // Draw connection icons
  void drawWiredIcon(int x, int y, uint16_t color = LCD_TEXT, uint8_t scale = 1);
  void drawWirelessIcon(int x, int y, uint16_t color = LCD_TEXT, uint8_t scale = 1);
  void drawRosIcon(int x, int y, uint16_t color = LCD_TEXT, uint8_t scale = 1);

  // void drawSprayIcon(int x, int y, uint8_t spray);
  // void drawConnectionIcon(int x, int y, bool connected);
  void drawBatteryIcon(int x, int y, float soc_percent, bool need_charge, bool blink);
  void draw_speed_decimal(float speed, uint16_t x, uint16_t y, uint16_t cs, uint16_t fc,
                          uint16_t bc);
  // Backlight control (active-low: LOW = ON)
  void backlightOn();
  void backlightOff();

  // Optional association to send CAN messages from LCD actions
  void setCanCom(espCan* cancom);

  // Access to underlying Adafruit ILI9341 object (nullable)
  Adafruit_ILI9341* getTFT();
  void fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color);
  unsigned int draw7Number(long n, unsigned int xLoc, unsigned int yLoc, char cS, unsigned int fC,
                           unsigned int bC, char nD, uint8_t dash);
  uint16_t draw_speed_2FND(int n, uint16_t x, uint16_t y, uint16_t cs, uint16_t fc, uint16_t bc);

 private:
  Adafruit_ILI9341* tft;
  uint8_t currentTextSize;

  // 한글 폰트 렌더링 변수
  int _xchar;
  int _ychar;
  uint8_t _nobg;
  uint8_t _times;
  uint16_t fg_color;
  uint16_t bg_color;
  // last shown battery percent for minimal redraws (0xFF = unknown)
  uint8_t _lastBattery = 0xFF;
  espCan* _cancom = nullptr;

  // 한글 폰트 내부 함수
  void draw16English(uint8_t ch);
  void draw16Korean(uint16_t hangeul);
  void setPixel(uint16_t x, uint16_t y, uint16_t color);
  void fillRect16(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
};

#endif  // REMOTE_LCD_H
