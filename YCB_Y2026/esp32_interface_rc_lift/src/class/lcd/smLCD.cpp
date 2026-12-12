// clang-format off
#include "smLCD.h"

#include "../../inc/extern.h"

static smLCD _gLCD;
smLCD* pLCD = &_gLCD;

smLCD::smLCD() {
  currentTextSize = 1;
  tft = nullptr;
  pinMode(TFT_CS, OUTPUT);
  pinMode(TFT_BL, OUTPUT);
  pinMode(TFT_MOSI, OUTPUT);
  pinMode(TFT_SCLK, OUTPUT);
  // gpio_set_drive_capability((gpio_num_t)TFT_SCLK, GPIO_DRIVE_CAP_3);
  // gpio_set_drive_capability((gpio_num_t)TFT_MOSI, GPIO_DRIVE_CAP_3);

  digitalWrite(TFT_CS, HIGH);
  backlightOff();
}

bool smLCD::begin() {
  // TFT 객체 생성
  // Ensure SPI is initialized on the chosen pins (ESP32 needs explicit pin mapping)
  SPI.begin(TFT_SCLK, -1, TFT_MOSI, -1);

  tft = new Adafruit_ILI9341(&SPI, TFT_DC, TFT_CS, TFT_RST);
  if (!tft) {
    return false;
  }
  // ILI9341 초기화
  Serial.printf("Adafruit ILI9341 init pins cs=%d dc=%d rst=%d\r\n", (int)TFT_CS, (int)TFT_DC,
                (int)TFT_RST);
  tft->begin(10000000);  // 10 MHz로 시작
  tft->setRotation(0);   // 세로 모드 (Portrait)
  clear();
  backlightOn();
  return true;
}

void smLCD::clear() {
  if (tft) {
    tft->fillScreen(LCD_BG);
  }
}

void smLCD::fillRect(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color) {
  if (tft) {
    tft->fillRect(x, y, w, h, color);
  }
}

void smLCD::drawConnectionIcon(int x, int y, bool connected) {
  if (!tft)
    return;

  y += 34;  // 브레이크 아이콘과 같은 y 오프셋

  uint16_t connColor = connected ? LCD_OK : LCD_ERROR;
  int cx = x;
  int cy = y + 20; // shifted down by 20 pixels as requested

  tft->fillCircle(cx, cy, 14, connected ? LCD_OK : LCD_BG);
  tft->drawCircle(cx, cy, 14, connColor);
  uint16_t symbolColor = connected ? LCD_BG : connColor;

  // Draw two arrows (up and down) for data transfer
  // Upper arrow (outline/empty) - pointing up
  int arrowW = 8;
  int arrowH = 5;
  int upArrowY = cy - 4;

  // Upper arrow outline
  tft->drawTriangle(cx, upArrowY - arrowH, cx - arrowW / 2, upArrowY, cx + arrowW / 2, upArrowY, symbolColor);
  // Arrow shaft (upper)
  tft->drawRect(cx - 2, upArrowY, 4, arrowH + 1, symbolColor);

  // Lower arrow (filled) - pointing down
  int downArrowY = cy + 4;

  // Lower arrow filled
  tft->fillTriangle(cx, downArrowY + arrowH, cx - arrowW / 2, downArrowY, cx + arrowW / 2, downArrowY, symbolColor);
  // Arrow shaft (lower) filled
  tft->fillRect(cx - 2, downArrowY - arrowH - 1, 4, arrowH + 1, symbolColor);
}

void smLCD::drawObstacleIcon(int x, int y, uint8_t detected) {
  if (!tft)
    return;

  y += 34;  // 브레이크 아이콘과 같은 y 오프셋
  uint16_t iconColor = detected ? LCD_ERROR : LCD_MUTED;
  int cx = x;
  int cy = y;

  tft->fillCircle(cx, cy, 14, LCD_BG);
  // Draw outer circle (브레이크 아이콘과 같은 반지름 14)
  tft->drawCircle(cx, cy, 14, iconColor);

  // Draw obstacle symbol (triangle warning or radar waves)
  if (detected) {
    // Warning triangle
    tft->fillTriangle(cx, cy - 8, cx - 6, cy + 6, cx + 6, cy + 6, iconColor);
    // Exclamation mark
    tft->fillRect(cx - 1, cy - 4, 2, 5, iconColor);
    tft->fillRect(cx - 1, cy + 3, 2, 2, iconColor);
  } else {
    // Radar waves (3 arcs)
    for (int i = 0; i < 2; i++) {
      tft->drawCircle(cx, cy, 5 + i * 3, iconColor);
    }
    // Center dot
    tft->fillCircle(cx, cy, 2, iconColor);
  }
}

void smLCD::drawTiltIcon(int x, int y, uint8_t tilted) {
  if (!tft)
    return;

  y += 34;  // 브레이크 아이콘과 같은 y 오프셋

  // Clear area
  //tft->fillRect(x - 18, y - 18, 36, 36, BLACK);

  uint16_t iconColor = tilted ? LCD_ERROR : LCD_MUTED;
  int cx = x;
  int cy = y;

  tft->fillCircle(cx, cy, 14, LCD_BG);
  tft->drawCircle(cx, cy, 14, iconColor);

  // Draw an inner rounded-rectangle 'device' that is rotated when tilted.
  // We approximate a rotated rectangle by splitting it into two triangles.
  {
    int cornerX = cx - 8; // moved left by 2px per request
    int cornerY = cy + 2;

    int lineLenDiag = 16;   // diagonal length upward-right from corner (inside)
    int lineLenRight = 14;  // horizontal length to the right from intersection

    // Compute intersection of vertical line x=cornerX with outer circle radius 14
    int dx = cornerX - cx;
    int rOuter = 14;
    int dy = 0;
    if (rOuter * rOuter > dx * dx) {
      dy = (int)sqrt((float)(rOuter * rOuter - dx * dx));
    }
    int interY = cy + dy; // bottom intersection on circle

    // Draw a thicker diagonal (slanted) line from the corner up-right and a solid horizontal base.
    const int yShiftUp = 10; // move icon internals up by this many pixels
    int startY = interY + 3 - yShiftUp;  // slightly above previous position
    float ang = -3.14159265f / 4.0f;  // -45 degrees (up-right)
    int topX = cornerX + (int)(lineLenDiag * cosf(ang));
    int topY = startY + (int)(lineLenDiag * sinf(ang));

    // Draw diagonal as a thin 1px line and horizontal base as 1px line
    tft->drawLine(cornerX, startY, topX, topY, iconColor);
    tft->drawLine(cornerX, startY, cornerX + lineLenRight, startY, iconColor);

    // Draw an arc between the diagonal and horizontal, centered at the corner.
    const int r = 8;                 // arc radius for internal curve
    const int steps = 16;            // segments for arc
    float startA = ang;              // diagonal angle (e.g. -45deg)
    float endA = 0.0f;               // right
    float da = (endA - startA) / (float)steps;
    int centerX = cornerX;           // center at the corner intersection
    int centerY = startY;            // arc between diagonal and horizontal
    int prevX = centerX + (int)(r * cosf(startA));
    int prevY = centerY + (int)(r * sinf(startA));
    for (int i = 1; i <= steps; ++i) {
      float a = startA + da * i;
      int nx = centerX + (int)(r * cosf(a));
      int ny = centerY + (int)(r * sinf(a));
      tft->drawLine(prevX, prevY, nx, ny, iconColor);
      prevX = nx;
      prevY = ny;
    }
  }
}

void smLCD::drawBatteryIcon(int x, int y, float soc_percent, bool need_charge, bool blink) {
  if (!tft)   return;

  const int ICON_SIZE = 40;
  y += 14;  // 약간 아래로 조정

  // Battery body (납축전지 본체)
  const int batW = 32;
  const int batH = 26;
  const int batBodyX = x + 4;
  const int batBodyY = y + 10;
  tft->fillRect(batBodyX + 1, batBodyY + 1, batW - 2, batH - 2, LCD_BG);
  //soc_percent=5;
  //need_charge=true;
  
  // Draw battery body outline
  tft->drawRect(batBodyX, batBodyY, batW, batH, LCD_MUTED);

  // Draw + and - terminals on top (납축전지 특징)
  // + terminal (left)
  const int termW = 6;
  const int termH = 4;
  tft->fillRect(batBodyX + 5, batBodyY - termH, termW, termH, LCD_MUTED);
  // - terminal (right)
  tft->fillRect(batBodyX + batW - 11, batBodyY - termH, termW, termH, LCD_MUTED);
  // Draw + and - symbols
  // + symbol (horizontal and vertical lines)
  tft->drawFastHLine(batBodyX + 5, batBodyY + 3, 6, LCD_MUTED);
  tft->drawFastVLine(batBodyX + 8, batBodyY, 6, LCD_MUTED);
  // - symbol (horizontal line only)
  tft->drawFastHLine(batBodyX + batW - 11, batBodyY + 3, 6, LCD_MUTED);

  if (need_charge) {
     if (blink) {
      int zcx = batBodyX + batW / 2;
      int zcy = batBodyY + batH / 2;
      tft->fillTriangle(zcx - 4, zcy - 5, zcx + 4, zcy - 5, zcx, zcy + 2, LCD_WARNING);
      tft->fillTriangle(zcx, zcy - 2, zcx - 4, zcy + 5, zcx + 4, zcy + 5, LCD_WARNING);
    }
    // else: outline only (empty battery)
    else   tft->fillRect(batBodyX + 2, batBodyY + 2, batW - 4, batH - 4, LCD_BG);
  } 
  else 
  {
    // ✅ 충전량을 하단→상단(Bottom to Up)으로 채우기
    if (soc_percent < 0.0f)
      soc_percent = 0.0f;
    if (soc_percent > 100.0f)
      soc_percent = 100.0f;
    
    // 내부 영역 높이 계산
    int innerH = batH - 4;  // 내부 영역 높이
    int fillH = (int)(innerH * (soc_percent / 100.0f));  // 채울 높이
    
    if (fillH > 0) {
      // 하단부터 위로 채우기: Y = (batBodyY + batH - 2) - fillH
      int fillY = (batBodyY + batH - 2) - fillH;
      tft->fillRect(batBodyX + 2, fillY, batW - 4, fillH, LCD_OK);
    }
  }
}

void smLCD::printText(const char* text, uint16_t x, uint16_t y, uint16_t color) {
  if (tft) {
    tft->setCursor(x, y);
    tft->setTextColor(color);
    tft->setTextSize(currentTextSize);
    tft->print(text);
  }
}

void smLCD::printTextCentered(const char* text, uint16_t y, uint16_t color) {
  if (tft) {
    int16_t x1, y1;
    uint16_t w, h;
    tft->setTextSize(currentTextSize);
    tft->getTextBounds(text, 0, 0, &x1, &y1, &w, &h);

    uint16_t x = (SCREEN_WIDTH - w) / 2;
    printText(text, x, y, color);
  }
}

void smLCD::setTextSize(uint8_t size) { currentTextSize = size; }

void smLCD::showConnectionStatus(bool connected) {
  if (!tft)
    return;

  uint16_t color = connected ? LCD_OK : LCD_MUTED;
  const char* status = connected ? "연결됨" : "대기중";

  // Draw connection status above pairing area to avoid overlap
  int connY = PAIRING_AREA_Y - 20;  // place status above pairing block
  // LED circle
  tft->fillCircle(20, connY + 3, 5, LCD_BG);
  tft->fillCircle(20, connY + 3, 5, color);
  // Clear and draw status text
  tft->fillRect(30, connY, 70, 16, LCD_BG);
  draw16String(30, connY, color, LCD_BG, status, 1, 0);
}

// =============================================================================
// 한글 폰트 지원 (16x16 조합형)
// =============================================================================



void smLCD::setPixel(uint16_t x, uint16_t y, uint16_t color) {
  if (tft) {
    tft->drawPixel(x, y, color);
  }
}

void smLCD::fillRect16(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color) {
  if (tft) {
    tft->fillRect(x, y, w, h, color);
  }
}

void smLCD::draw16English(uint8_t ch) {
  if (!tft)
    return;

  // ASCII 0x00~0x7F 지원, 그 외는 공백 처리
  if (ch > 0x7F)
    ch = 0x20;
  const uint8_t* font = english[ch];

  const int W = 8 * _times;
  const int H = 16 * _times;

  uint16_t fg = fg_color;
  uint16_t bg = bg_color;

  tft->startWrite();

  if (!_nobg) {
    // Full opaque draw: stream row-major into a fixed window using a row buffer
    tft->setAddrWindow(_xchar, _ychar, W, H);
    uint16_t rowBuf[128];
    for (int row = 0; row < H; row++) {
      int row_idx = row / _times;  // 0..15
      int block = row_idx / 8;     // 0 or 1
      int bit = row_idx % 8;       // 0..7

      for (int col = 0; col < W; col++) {
        int col_idx = col / _times;                               // 0..7
        bool on = (font[block * 8 + col_idx] & (1 << bit)) != 0;  // LSB-top
        rowBuf[col] = on ? fg : bg;
      }
      tft->writePixels(rowBuf, W, true);
    }
  } else {
    // Transparent background: only draw foreground pixels
    for (int block = 0; block < 2; block++) {
      for (int k = 0; k < 8; k++) {  // column
        uint8_t b = font[block * 8 + k];

        for (int bit = 0; bit < 8; bit++) {  // row within block
          if (b & (1 << bit)) {              // 필요시 (0x80 >> bit)
            int x0 = _xchar + k * _times;
            int y0 = _ychar + (block * 8 + bit) * _times;

            for (int dx = 0; dx < _times; dx++) {
              for (int dy = 0; dy < _times; dy++) {
                tft->writePixel(x0 + dx, y0 + dy, fg);
              }
            }
          }
        }
      }
    }
  }

  tft->endWrite();

  // Advance by 8 pixels (ASCII width)
  _xchar += 8 * _times;
  if (_xchar > (SCREEN_WIDTH - (8 * _times))) {
    _xchar = 0;
    _ychar += 16 * _times;
  }
}
// 16x16 한글 조합형 렌더링
void smLCD::draw16Korean(uint16_t hangeul) {
  if (!tft)
    return;

  uint8_t cho1[22] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 3, 3, 3, 1, 2, 4, 4, 4, 2, 1, 3, 0};
  uint8_t cho2[22] = {0, 5, 5, 5, 5, 5, 5, 5, 5, 6, 7, 7, 7, 6, 6, 7, 7, 7, 6, 6, 7, 5};
  uint8_t jong[22] = {0, 0, 2, 0, 2, 1, 2, 1, 2, 3, 0, 2, 1, 3, 3, 1, 2, 1, 3, 3, 1, 1};

  uint8_t first = 0, mid = 0, last = 0;
  uint8_t firstType = 0, midType = 0, lastType = 0;
  uint8_t Korean_buffer[32] = {
      0,
  };

  // 초성(20) : 없음ㄱㄲㄴㄷㄸㄹㅁㅂㅃㅅㅆㅇㅈㅉㅊㅋㅌㅍㅎ
  // 중성(22) : 없음ㅏㅐㅑㅒㅓㅔㅕㅖㅗㅘㅙㅚㅛㅜㅝㅞㅟㅠㅡㅢㅣ
  // 종성(28) : 없음ㄱㄲㄳㄴㄵㄶㄷㄹㄺㄻㄼㄽㄾㄿㅀㅁㅂㅄㅅㅆㅇㅈㅊㅋㅌㅍㅎ

  hangeul -= 0xAC00;    // 0xAC00='가' ~  0xD7A3='힣' 11,172글자
  last = hangeul % 28;  // 종성
  hangeul /= 28;
  first = hangeul / 21 + 1;  // 초성
  mid = hangeul % 21 + 1;    // 중성

  if (last == 0) {  // 받침 없는 경우
    firstType = cho1[mid];
    if (first == 1 || first == 24)
      midType = 0;
    else
      midType = 1;
  } else {  // 받침 있는 경우
    firstType = cho2[mid];
    if (first == 1 || first == 24)
      midType = 2;
    else
      midType = 3;
    lastType = jong[mid];
  }

  // 초성(0~159)
  uint16_t pF_temp = firstType * 20 + first;
  for (int i = 0; i < 32; i++) Korean_buffer[i] = (K_font[pF_temp][i]);

  // 중성(160~247)
  pF_temp = 160 + midType * 22 + mid;
  for (int i = 0; i < 32; i++) Korean_buffer[i] |= (K_font[pF_temp][i]);

  // 종성(247~359)
  if (last) {
    pF_temp = 248 + lastType * 28 + last;
    for (int i = 0; i < 32; i++) Korean_buffer[i] |= (K_font[pF_temp][i]);
  }

  // TFT-LCD 출력
  for (int i = 0; i < 16; i++) {
    for (int xx = 0; xx < _times; xx++) {
      uint16_t data = (Korean_buffer[i] << 8) | Korean_buffer[i + 16];
      for (int j = 0; j < 16; j++) {
        if (data & 0x8000) {
          for (int t = 0; t < _times; t++) {
            setPixel(_xchar + j * _times + t, _ychar + i * _times + xx, fg_color);
          }
        } else if (!_nobg) {
          for (int t = 0; t < _times; t++) {
            setPixel(_xchar + j * _times + t, _ychar + i * _times + xx, bg_color);
          }
        }
        data <<= 1;
      }
    }
  }

  _xchar += 16 * _times;
  if (_xchar > (SCREEN_WIDTH - 16 * _times)) {
    _xchar = 0;
    _ychar += 16 * _times;
  }
}

// UTF-8 문자열 렌더링 (영문 + 한글)
int smLCD::draw16String(int x, int y, uint16_t fgColor, uint16_t bgColor, const char* str,
                        uint8_t timesX, uint8_t nobg) {
  int length = 0;
  _xchar = x;
  _ychar = y;
  fg_color = fgColor;
  bg_color = bgColor;
  _nobg = nobg;
  _times = timesX;

  while (*str) {
    uint8_t ch1 = *str++;
    if (ch1 < 0x80) {  // ASCII
      draw16English(ch1);
      length += (8 * _times);
    } else if ((ch1 & 0xE0) == 0xC0) {  // 2-byte UTF-8 (e.g. °)
      uint8_t ch2 = *str++;
      uint16_t code = ((ch1 & 0x1F) << 6) | (ch2 & 0x3F);
      if (code == 0x00B0) {  // degree symbol U+00B0
        // draw small degree circle at top-right of cell
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + 6 * _times;  // position inside 8-pixel cell
          int cy = _ychar + 3 * _times;
          int r = (_times > 1) ? _times : 1;
          tft->fillCircle(cx, cy, r, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else {
        // Unknown 2-byte sequence: skip render as space
        _xchar += 8 * _times;
        length += (8 * _times);
      }
    } else {  // UTF-8 3-byte (한글 조합형 or other symbols)
      uint8_t ch2 = *str++;
      uint8_t ch3 = *str++;
      uint16_t code = (ch1 & 0x0F) << 12 | (ch2 & 0x3F) << 6 | (ch3 & 0x3F);
      if (code == 0x25CF) {  // '●' bullet
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + (4 * _times);                 // center of 8-pixel cell
          int cy = _ychar + (8 * _times) / 2 + (_times);  // roughly middle
          int r = _times * 2;
          if (r < 1)
            r = 1;
          tft->fillCircle(cx, cy, r, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else if (code == 0x25B2) {  // '▲' up-pointing triangle
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + 4 * _times;
          int cy = _ychar + 4 * _times;
          int s = (_times > 1) ? (_times * 2) : 2;
          tft->fillTriangle(cx, cy - s, cx - s, cy + s, cx + s, cy + s, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else if (code == 0x25BC) {  // '▼' down-pointing triangle
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + 4 * _times;
          int cy = _ychar + 4 * _times;
          int s = (_times > 1) ? (_times * 2) : 2;
          tft->fillTriangle(cx, cy + s, cx - s, cy - s, cx + s, cy - s, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else if (code == 0x25C0) {  // '◀' left-pointing triangle
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + 4 * _times;
          int cy = _ychar + 4 * _times;
          int s = (_times > 1) ? (_times * 2) : 2;
          tft->fillTriangle(cx - s, cy, cx + s, cy - s, cx + s, cy + s, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else if (code == 0x25B6) {  // '▶' right-pointing triangle
        if (tft) {
          uint16_t fg = fg_color;
          int cx = _xchar + 4 * _times;
          int cy = _ychar + 4 * _times;
          int s = (_times > 1) ? (_times * 2) : 2;
          tft->fillTriangle(cx + s, cy, cx - s, cy - s, cx - s, cy + s, fg);
        }
        _xchar += 8 * _times;
        length += (8 * _times);
      } else if (code >= 0xAC00 && code <= 0xD7A3) {  // Hangul
        draw16Korean(code);
        length += (16 * _times);
      } else {
        // Unknown 3-byte symbol: skip as empty cell
        _xchar += 8 * _times;
        length += (8 * _times);
      }
    }
  }
  return length;
}

// 문자열 픽셀 길이 계산
int smLCD::draw16Length(const char* str, uint8_t timesX) {
  int length = 0;
  while (*str) {
    uint8_t ch1 = *str++;
    if (ch1 < 0x80) {  // ASCII
      length += (8 * timesX);
    } else {  // UTF-8 한글 (3바이트)
      str++;  // ch2
      str++;  // ch3
      length += (16 * timesX);
    }
  }
  return length;
}
void smLCD::backlightOn() {
  // Active-low: drive LOW to turn backlight on
  Serial.printf("backlightOn\r\n");
  digitalWrite(TFT_BL, LOW);
}

void smLCD::backlightOff() {
  // Drive HIGH to turn backlight off
  Serial.printf("backlightOff\r\n");
  digitalWrite(TFT_BL, HIGH);
}

void smLCD::setCanCom(espCan* cancom) { _cancom = cancom; }

Adafruit_ILI9341* smLCD::getTFT() { return tft; }

// Draw a simple wired/plug icon.
// Parameters:
//  x,y   - center point of the icon
//  color - foreground color
//  scale - scale multiplier (1 = default)
void smLCD::drawWiredIcon(int x, int y, uint16_t color, uint8_t scale) {
  if (!tft)
    return;

  // Base sizes
  int s = (scale > 0) ? scale : 1;
  int bodyW = 12 * s;
  int bodyH = 10 * s;
  int prongW = 2 * s;
  int prongH = 6 * s;

  // Body centered slightly left of center so cord can extend right
  int bx = x - bodyW / 2;
  int by = y - bodyH / 2;

  // Draw plug body (rounded rectangle look)
  tft->fillRoundRect(bx, by, bodyW, bodyH, 2 * s, color);

  // Draw two prongs on top
  int pr1x = bx + 3 * s;
  int pr2x = bx + 7 * s;
  int pry = by - prongH;
  tft->fillRect(pr1x, pry, prongW, prongH, color);
  tft->fillRect(pr2x, pry, prongW, prongH, color);

  // Draw short gap between prongs and body (outline by drawing small black rects)
  tft->fillRect(pr1x, pry + prongH - (2 * s), prongW, 2 * s, LCD_BG);
  tft->fillRect(pr2x, pry + prongH - (2 * s), prongW, 2 * s, LCD_BG);

  // Draw cord as a curved line to the right using small segments
  int cx0 = bx + bodyW;
  int cy0 = by + bodyH - (2 * s);
  // parametric curve points (relative)
  for (int i = 0; i < 12 * s; ++i) {
    int x0 = cx0 + i;
    // simple sine-like curve for pleasant bend
    int y0 = cy0 + (int)((float)s * 4.0f * sinf((float)i / (4.0f * s)));
    int x1 = cx0 + i + 1;
    int y1 = cy0 + (int)((float)s * 4.0f * sinf((float)(i + 1) / (4.0f * s)));
    tft->drawLine(x0, y0, x1, y1, color);
  }
}

// Draw a wireless/radio icon: center dot + concentric arcs (full circles here)
void smLCD::drawWirelessIcon(int x, int y, uint16_t color, uint8_t scale) {
  if (!tft)
    return;

  int s = (scale > 0) ? scale : 1;
  // Smaller center dot and fewer rings so icon does not overlap nearby text
  int r0 = 2 * s;
  tft->fillCircle(x, y, r0, color);

  // concentric rings: draw 2 rings with tighter spacing
  int rings = 2;
  for (int i = 1; i <= rings; ++i) {
    int r = r0 + i * (4 * s);
    tft->drawCircle(x, y, r, color);
  }
}

// Draw a simple ROS icon approximation: center circle with three orbiting nodes
// x,y = center, color, scale scales overall size
void smLCD::drawRosIcon(int x, int y, uint16_t color, uint8_t scale) {
  if (!tft)
    return;

  int s = (scale > 0) ? scale : 1;
  // core radius
  int rCore = 3 * s;
  // orbit radius for outer nodes
  int rOrbit = 10 * s;
  // outer node radius
  int rNode = 3 * s;

  // central circle (filled)
  tft->fillCircle(x, y, rCore, color);

  // draw three outer nodes at 120-degree intervals and thin connectors
  for (int i = 0; i < 3; ++i) {
    float angle = (float)i * 2.0f * 3.14159265f / 3.0f - 3.14159265f / 6.0f;  // slight rotation
    int nx = x + (int)(rOrbit * cosf(angle));
    int ny = y + (int)(rOrbit * sinf(angle));

    // draw small connecting line (from core edge toward node)
    int cx = x + (int)((rCore + rOrbit - rNode) * cosf(angle) * 0.5f);
    int cy = y + (int)((rCore + rOrbit - rNode) * sinf(angle) * 0.5f);
    tft->drawLine(x, y, nx, ny, color);

    // draw outer node
    tft->fillCircle(nx, ny, rNode, color);
  }
}

// Draw a forward spray / jet icon: small triangular nozzle on the left and dashed spray to the right
void smLCD::drawSprayIcon(int x, int y, uint8_t spray) {
  if (!tft)
    return;
  int s = 1;
  int cx = x;
  int cy = y;
  uint16_t color = (spray > 0) ? LCD_OK : LCD_MUTED;
  tft->fillCircle(cx, cy, 14, LCD_BG);
  // Outer circle (same radius as other icons)
  tft->drawCircle(cx, cy, 14, color);

  // Internal layout fit to circle radius 14
  // Nozzle: triangle pointing right, positioned left-of-center
  int tipX = cx - 6 * s;
  int tipY = cy;
  int backX = tipX + 5 * s;
  int nozzleHalfH = 4 * s;

  // Draw filled triangular nozzle pointing right
  tft->fillTriangle(tipX, tipY, backX, tipY - nozzleHalfH, backX, tipY + nozzleHalfH, color);

  // Small vent lines on nozzle base
  tft->drawLine(backX + 1 * s, tipY - 2 * s, backX + 4 * s, tipY - 2 * s, color);
  tft->drawLine(backX + 1 * s, tipY, backX + 4 * s, tipY, color);
  tft->drawLine(backX + 1 * s, tipY + 2 * s, backX + 4 * s, tipY + 2 * s, color);

  // Dashed spray pattern inside the circle: 4 staggered rows
  const int rows[4] = {-6 * s, -2 * s, 2 * s, 6 * s};
  for (int r = 0; r < 4; ++r) {
    int y0 = tipY + rows[r];
    int segStart = backX + 4 * s;
    int gap = 4 * s;
    int segLen = (4 - r) * 3 * s;  // longer near center, shorter outward
    if (segLen < 2 * s)
      segLen = 2 * s;
    // draw up to 3 dashes per row but clip to circle bounds
    int sx = segStart;
    for (int k = 0; k < 3; ++k) {
      int ex = sx + segLen;
      // simple clip: compute distance of end point from center and skip if outside circle
      int dx = ex - cx;
      int dy = y0 - cy;
      if ((dx * dx + dy * dy) <= (14 * 14)) {
        tft->drawLine(sx, y0, ex, y0, color);
      }
      sx = ex + gap;
    }
  }
}

unsigned int smLCD::draw7Number(long n, unsigned int xLoc, unsigned int yLoc, char cS,
                                unsigned int fC, unsigned int bC, char nD, uint8_t dash) {
  unsigned int num = abs(n), i, s, t, w, col, h, x, y, si = 0, j = 1, d = 0;
  unsigned int S2 = 5 * cS;              // width of horizontal segments   5 times the cS
  unsigned int S3 = 2 * cS;              // thickness of a segment 2 times the cs
  unsigned int S4 = 5 * cS;              // height of vertical segments 7 times the cS
  unsigned int x1 = cS + 1;              // starting x location of horizontal segments
  unsigned int x2 = S3 + S2 + 1;         // starting x location of right side segments
  unsigned int y1 = yLoc + x1;           // starting y location of top side segments
  unsigned int y3 = yLoc + S3 + S4 + 1;  // starting y location of bottom side segments
  // actual x,y locations and direction of all 7 segments
  unsigned int seg[7][2] = {{x1, yLoc},   {x2, y1}, {x2, y3 + x1}, {x1, (2 * y3) - yLoc},
                            {0, y3 + x1}, {0, y1},  {x1, y3}};
  // segment defintions for all 10 numbers plus blank and minus sign bit mapped as typical segment
  // labels (*,g,f,e,d,c,b,a)
  static const unsigned char nums[12] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D,
                                         0x7D, 0x07, 0x7F, 0x67, 0x00, 0x40};
  unsigned char c, cnt, lcnt;
  unsigned int lfC, lbC;

  c = abs(cS);  // get character size between 1 and 10 ignoring sign
  if (c > 10)
    c = 10;
  if (c < 1)
    c = 1;

  cnt = abs(nD);  // get number of digits between 1 and 10 ignoring sign
  lcnt = cnt;
  if (cnt > 10)
    cnt = 10;
  if (cnt < 1)
    cnt = 1;

  d = S2 + (3 * S3) + 2 + cS;  // width of one number
  xLoc += (cnt - 1) * d;       // set starting x at last digit location

  while (cnt > 0) {  // for cnt number of places
    --cnt;
    lfC = fC;
    lbC = bC;
    if (num > 9)
      i = num % 10;  // get the last digit
    else if (!cnt && n < 0)
      i = 11;  // show minus sign if 1st position and negative number
    else if (nD < 0 && !num)
      i = 10;  // show blanks if remaining number is zero
    else
      i = num;

    num = num / 10;  // trim this digit from the number
    if (dash > 0)
      i = 11;
    // printf("lcnt[%d] cnt[%d] i[%d]\r\n",lcnt,cnt, i);
    // if(wozero){	if(lcnt>1 && cnt==0 && i==0) lfC=lbC;}
    for (j = 0; j < 7; ++j) {  // draw all seven segments

      if (nums[i] & (1 << j))
        col = lfC;  // if segment is On use foreground color
      else
        col = lbC;  // else use background color

      if (j == 0 || j == 3 || j == 6) {
        w = S2;                     // Starting width of segment (side)
        x = xLoc + seg[j][0] + cS;  // starting x location
        y = seg[j][1];              // starting y location
        t = y + S3;                 // maximum thickness of segment
        h = y + S3 / 2;             // half way point thickness of segment

        while (y < h) {                      // until y location = half way
          tft->drawFastHLine(x, y, w, col);  // Draw a horizontal segment top
          ++y;                               // move the y position by 1
          --x;                               // move the x position by -1
          w += 2;                            // make the line wider by 2
        }

        while (y < t) {                      // finish drawing horizontal bottom
          tft->drawFastHLine(x, y, w, col);  // Draw Horizonal segment bottom
          ++y;                               // keep moving the y or y draw position until t
          ++x;     // move the length or height starting position back the other way.
          w -= 2;  // move the length or height back the other way
        }

      } else {
        w = S4;                // Starting height of segment (side)
        x = xLoc + seg[j][0];  // starting x location
        y = seg[j][1] + cS;    // starting y location
        t = x + S3;            // maximum thickness of segment
        h = x + S3 / 2;        // half way point thickness of segment

        while (x < h) {                      // until x location = half way
          tft->drawFastVLine(x, y, w, col);  // Draw a vertical line right side
          ++x;                               // move the x position by 1
          --y;                               // move the y position by -1
          w += 2;                            // make the line wider by 2
        }
        while (x < t) {
          tft->drawFastVLine(x, y, w, col);  // Draw a vertical line right side
          ++x;                               // move the x position by 1
          ++y;     // move the length or height starting position back the other way.
          w -= 2;  // move the length or height back the other way
        }
      }
    }
    xLoc -= d;  // move to next digit position
  }
  return (d * nD);
}

// uint16_t smLCD::draw_speed_2FND(int n, uint16_t x, uint16_t y, uint16_t cs, uint16_t fc,
//                                 uint16_t bc) {
//   uint16_t xpos, ypos;
//   if (n < 0)
//     n = 0;
//   else if (n > 99)
//     n = 99;
//   xpos = x + (7 * cs);
//   ypos = y + (7 * cs);
//   draw7Number(n, xpos, y, cs, fc, bc, 2, 0);
//   xpos = x + (7 * cs) + (11 * cs * 2);
//   return xpos;
// }

void smLCD::drawBrakeICON(uint16_t iconX, uint16_t iconY, uint8_t status) {
  if (!tft) return;
  uint16_t iconColor = (status == 1) ? LCD_ERROR : LCD_MUTED;
  iconY += 34;  // 약간 아래로 조정
  tft->fillCircle(iconX, iconY, 14, status == 1 ? LCD_ERROR : LCD_BG);
  tft->drawCircle(iconX, iconY, 14, iconColor);
  tft->setTextSize(2);
  tft->setTextColor(status == 1 ? LCD_BG : iconColor, status == 1 ? LCD_ERROR : LCD_BG);
  tft->setCursor(iconX - 6, iconY - 8);
  tft->print("B");
}

uint16_t smLCD::draw_speed_2FND(int n, uint16_t x, uint16_t y, uint16_t cs, uint16_t fc,
  uint16_t bc) {
uint16_t xpos, ypos;
if (n < 0)
n = 0;
else if (n > 99)
n = 99;
xpos = x + (7 * cs);
ypos = y + (7 * cs);
draw7Number(n, xpos, y, cs, fc, bc, 2, 0);
xpos = x + (7 * cs) + (11 * cs * 2);
return xpos;
}

void smLCD::draw_speed_decimal(float speed, uint16_t x, uint16_t y, uint16_t cs,
  uint16_t fc, uint16_t bc) {
if (!tft) return;

// 입력 제한
if (speed < 0.0f) speed = 0.0f;
if (speed > 99.9f) speed = 99.9f;

int integerPart = (int)speed;
int decimalDigit = (int)((speed - integerPart) * 10 + 0.5f);

if (decimalDigit >= 10) {
decimalDigit = 0;
integerPart++;
if (integerPart > 99) integerPart = 99;
}

int tens = integerPart / 10;
int ones = integerPart % 10;

// 자릿수 너비 계산
uint16_t S2 = 5 * cs;
uint16_t S3 = 2 * cs;
uint16_t digitWidth = S2 + (3 * S3) + 2 + cs;

// --- 1. 십의 자리: 10 이상일 때만 표시 ---
uint16_t startX = x;
if (integerPart >= 10) {
draw7Number(tens, startX, y, cs, fc, bc, 1, 0);
} else {
draw7Number(10, startX, y, cs, bc, bc, 1, 0); // blank
}

// --- 2. 일의 자리 ---
uint16_t onesX = startX + digitWidth;
draw7Number(ones, onesX, y, cs, fc, bc, 1, 0);

// --- 3. 소수점: 채워진 원 ---
uint16_t dotCenterX = onesX + digitWidth - cs;
uint16_t dotCenterY = y + (7 * cs) - cs + 24; // 사용자 수정된 Y 위치 유지

uint16_t dotRadius = (cs >= 3) ? (cs + 1) : 3;
tft->fillCircle(dotCenterX, dotCenterY, dotRadius, fc);

// --- 4. 소수 첫째 자리 ---
uint16_t decX = onesX + digitWidth + (cs * 2);
draw7Number(decimalDigit, decX, y, cs, fc, bc, 1, 0);
}

// ── 설정 메뉴는 MenuSetting 클래스(menu_setting/menu_setting.cpp)로 이동됨 ──