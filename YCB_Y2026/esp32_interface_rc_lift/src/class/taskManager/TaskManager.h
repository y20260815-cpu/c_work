#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "class/button/button.h"
#include "class/lcd/smLCD.h"
#include "class/led/RemoteLED.h"

class RemoteESPNow;
class espCan;

class TaskManager {
 public:
  TaskManager();
  ~TaskManager();

  // Store pointers to peripherals
  // Optionally pass RemoteESPNow so UI can read battery/RSSI values
  void begin(smLCD* lcd, RemoteLED* led, button* button, class RemoteESPNow* espnow = nullptr,
             class espCan* cancom = nullptr);
  // Create the FreeRTOS UI task
  bool start();

  // Pause/resume UI task (useful during OTA updates)
  void pause();
  void resume();
  bool isPaused() const;

  // Notify TaskManager about a button status change (UI should handle display)
  void notifyButtonStatus(uint8_t buttonId, bool pressed);
  // Notify a long-press event (UI can show temporary message / trigger action)
  void notifyButtonLongPress(uint8_t buttonId);
  // Notify entry to settings mode via combo key
  void notifyComboSettingsEnter();
  void notifyComboPairingEnter();

  // No external status callback (UI updates run independently every 1s)

 private:
  smLCD* _lcd = nullptr;
  RemoteLED* _led = nullptr;
  button* _button = nullptr;
  // optional pointer to espnow provider for battery/RSSI
  class RemoteESPNow* _espnow = nullptr;
  class espCan* _cancom = nullptr;
  static void uiTaskRunner(void* pv);
  static void canTaskRunner(void* pv);
  TaskHandle_t _uiTaskHandle = nullptr;
  TaskHandle_t _canTaskHandle = nullptr;

  // Mode selection menu state
  bool _menuActive = false;
  uint8_t _menuIndex = 0;
  unsigned long _selectPressTime = 0;
  // consecutive select presses counter for quick save+reboot
  uint8_t _selectCount = 0;
  unsigned long _lastSelectTime = 0;

  // Pause flag used to temporarily disable UI updates (e.g., during OTA)
  volatile bool _paused = false;

  void showModeSelectionMenu();
  void handleMenuButton(uint8_t buttonId, bool pressed);
  void Check_PairingEnter();
  // (no pending/callback state)
};
