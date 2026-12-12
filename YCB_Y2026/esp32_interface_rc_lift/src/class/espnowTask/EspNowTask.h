#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "class/espnow/RemoteESPNow.h"

class EspNowTask {
 public:
  EspNowTask();
  ~EspNowTask();

  void begin(RemoteESPNow* espnow);
  bool start();
  // Simple statistic: number of times a receive message was dropped because the
  // queue was full. Exposed via getter for diagnostics.
  static uint32_t getRecvDropCount();

 private:
  RemoteESPNow* _espnow = nullptr;
  static void taskRunner(void* pv);

  // ESP-NOW receive handler now runs in the EspNowTask context
  // Lightweight callback: quickly enqueue received packets for processing by the
  // task. Heavy work happens in the task context.
  static void onDataReceived(const uint8_t* mac, const uint8_t* data, int len);
  // Send-complete handler runs in EspNowTask context
  static void onSendComplete(bool success);
  //static VEHICLE_ACTION id2Vact(RfButtonMessage* m);
  // Queue used to pass received packets from callback into task
  struct QueuedMsg {
    uint8_t mac[6];
    uint16_t len;
    // Enough space for largest expected ESP-NOW payload (sized conservatively)
    uint8_t data[256];
    // timestamp when message was enqueued (millis())
    uint32_t enqueueMs;
  };

  static QueueHandle_t recvQueue;

  static TaskHandle_t taskHandle;
  static uint32_t recvDropCount;
  // received message counter for diagnostics
  static uint32_t recvCount;
};
