#include "RemoteLED.h"

RemoteLED::RemoteLED() {
  red.currentState = false;
  red.blinkActive = false;
  red.blinkCount = 0;
  red.blinkRemaining = 0;
  red.blinkDuration = 100;
  red.lastBlinkTime = 0;
  red.brightness = 255;

  green.currentState = false;
  green.blinkActive = false;
  green.blinkCount = 0;
  green.blinkRemaining = 0;
  green.blinkDuration = 100;
  green.lastBlinkTime = 0;
  green.brightness = 255;
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_GREEN, OUTPUT);
  offRed();
  offGreen();
  printf("LED 초기화 완료\r\n");
}

// void RemoteLED::begin() {
//   pinMode(LED_RED, OUTPUT);
//   pinMode(LED_GREEN, OUTPUT);
//   offRed();
//   offGreen();
//   printf("LED 초기화 완료\r\n");
// }

// RED control
void RemoteLED::onRed() {
  red.currentState = true;
  digitalWrite(LED_RED, LOW);  // active low
}

void RemoteLED::offRed() {
  red.currentState = false;
  digitalWrite(LED_RED, HIGH);
}

void RemoteLED::toggleRed() {
  if (red.currentState)
    offRed();
  else
    onRed();
}

void RemoteLED::setRed(bool state) { state ? onRed() : offRed(); }

// GREEN control
void RemoteLED::onGreen() {
  green.currentState = true;
  digitalWrite(LED_GREEN, LOW);
}

void RemoteLED::offGreen() {
  green.currentState = false;
  digitalWrite(LED_GREEN, HIGH);
}

void RemoteLED::toggleGreen() {
  if (green.currentState)
    offGreen();
  else
    onGreen();
}

void RemoteLED::setGreen(bool state) { state ? onGreen() : offGreen(); }

// Blink (single instantaneous blink) convenience
void RemoteLED::blinkRed(unsigned long duration) {
  onRed();
  delay(duration);
  offRed();
}

void RemoteLED::blinkGreen(unsigned long duration) {
  onGreen();
  delay(duration);
  offGreen();
}

void RemoteLED::blinkTimesRed(uint8_t times, unsigned long duration) {
  startBlink(red, times, duration);
}
void RemoteLED::blinkTimesGreen(uint8_t times, unsigned long duration) {
  startBlink(green, times, duration);
}

// Compatibility helpers
void RemoteLED::blink(unsigned long duration) { blinkRed(duration); }
void RemoteLED::blinkTimes(uint8_t times, unsigned long duration) {
  // Blink both LEDs for visibility
  startBlink(red, times, duration);
  startBlink(green, times, duration);
}

void RemoteLED::showSuccess() {
  // green 짧게 2번
  blinkTimesGreen(2, 50);
}

void RemoteLED::showError() {
  // red 길게 3번
  blinkTimesRed(3, 200);
}

void RemoteLED::showTransmitting() {
  // green 매우 짧게 1번
  blinkGreen(50);
}

void RemoteLED::setBrightnessRed(uint8_t brightness) {
  red.brightness = brightness;
  analogWrite(LED_RED, brightness);
}

void RemoteLED::setBrightnessGreen(uint8_t brightness) {
  green.brightness = brightness;
  analogWrite(LED_GREEN, brightness);
}

bool RemoteLED::isRedOn() { return red.currentState; }
bool RemoteLED::isGreenOn() { return green.currentState; }
bool RemoteLED::isOn() { return red.currentState || green.currentState; }

void RemoteLED::update() {
  unsigned long now = millis();

  // RED blink handler
  if (red.blinkActive) {
    if (now - red.lastBlinkTime >= red.blinkDuration) {
      if (red.currentState) {
        offRed();
        if (red.blinkRemaining > 0)
          red.blinkRemaining--;
        if (red.blinkRemaining == 0) {
          red.blinkActive = false;
        }
      } else {
        onRed();
      }
      red.lastBlinkTime = now;
    }
  }

  // GREEN blink handler
  if (green.blinkActive) {
    if (now - green.lastBlinkTime >= green.blinkDuration) {
      if (green.currentState) {
        offGreen();
        if (green.blinkRemaining > 0)
          green.blinkRemaining--;
        if (green.blinkRemaining == 0) {
          green.blinkActive = false;
        }
      } else {
        onGreen();
      }
      green.lastBlinkTime = now;
    }
  }
}

void RemoteLED::startBlink(LedState& led, uint8_t times, unsigned long duration) {
  led.blinkActive = true;
  led.blinkCount = times;
  led.blinkRemaining = times;
  led.blinkDuration = duration;
  led.lastBlinkTime = millis();
  // ensure start in off state so first toggle turns it on
  led.currentState = false;
  if (&led == &red)
    offRed();
  else
    offGreen();
}
