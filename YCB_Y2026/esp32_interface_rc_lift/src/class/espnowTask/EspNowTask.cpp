#include "EspNowTask.h"

#include <esp_now.h>
#include <esp_system.h>
#include <stddef.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

#include "../../inc/extern.h"
// clang-format off
// send-complete handler will be handled by EspNowTask::onSendComplete
struct LegacyRemoteButtonPacket {
  uint8_t buttonId;
  uint8_t buttonState;
  uint32_t timestamp;
};
static_assert(sizeof(LegacyRemoteButtonPacket) == 8, "Legacy remote packet size");
static_assert(offsetof(LegacyRemoteButtonPacket, timestamp) == 4,
              "Legacy remote timestamp offset");

EspNowTask::EspNowTask() {}
EspNowTask::~EspNowTask() {}

// static queue instance
QueueHandle_t EspNowTask::recvQueue = nullptr;
// task handle for notification wake
TaskHandle_t EspNowTask::taskHandle = nullptr;
// queue drop counter
uint32_t EspNowTask::recvDropCount = 0;
  // received message counter for diagnostics
  uint32_t EspNowTask::recvCount = 0;

uint32_t EspNowTask::getRecvDropCount() { return recvDropCount; }

void EspNowTask::begin(RemoteESPNow* espnow) {
  _espnow = espnow;
  // register callbacks here so they run in this task's context
  if (_espnow) {
    // Register task-local send/receive handlers so processing happens in this task
    _espnow->setSendCallback(EspNowTask::onSendComplete);
    _espnow->setReceiveCallback(EspNowTask::onDataReceived);
  }
}

bool EspNowTask::start() {
  // create receive queue: increase depth to reduce drops under burst
  if (!recvQueue) {
    // reduce queue depth to lower heap pressure; keep enough buffering
    recvQueue = xQueueCreate(16, sizeof(QueuedMsg));
  }

  // raise task priority slightly to improve responsiveness and capture task handle
  // increase task stack to avoid intermittent stack overflow when printing/logging
  BaseType_t r = xTaskCreatePinnedToCore(taskRunner, "espNowTask", 8192, this, 3, &taskHandle, 0);
  if (r != pdPASS) {
    printf("EspNowTask: xTaskCreatePinnedToCore failed (r=%d)\r\n", r);
  }
  return (r == pdPASS);
}

// VEHICLE_ACTION EspNowTask::id2Vact(RfButtonMessage *m) {
//  VEHICLE_ACTION va_type[] = {
//      ACTION_STOP,             // 0: SELECT
//      ACTION_HUJIN,           // 1: UP
//      ACTION_TURN_LEFT,    // 2: DOWN
//      ACTION_TURN_RIGHT,  // 3: LEFT
//      ACTION_JENJIN          // 4: RIGHT
//      };
//      if(m->buttonState == 0) return ACTION_STOP;
//      else {
//      if(m->buttonId < 5)  return va_type[m->buttonId];
//      else  return ACTION_STOP;
//     }
// }

void EspNowTask::taskRunner(void* pv) {
  EspNowTask* self = static_cast<EspNowTask*>(pv);
  if (!self || !self->_espnow) vTaskDelete(NULL);

  // poll/update interval when timeout occurs — reduced to improve responsiveness
  const TickType_t delayMs = pdMS_TO_TICKS(20);
  QueuedMsg q;

  while (true) {
    // wait for notification or timeout; notification woken immediately when a
    // packet is enqueued by onDataReceived. Timeout ensures periodic update.
    ulTaskNotifyTake(pdTRUE, delayMs);

    // keep the espnow internals updated regularly
    self->_espnow->update();

    // Periodically log stack high water mark to detect stack pressure
    static unsigned long lastStackLogMs = 0;
    unsigned long nowMs = millis();
    if (nowMs - lastStackLogMs >= 10000) {
      lastStackLogMs = nowMs;
      if (taskHandle) {
        UBaseType_t high = uxTaskGetStackHighWaterMark(taskHandle);
        printf("[STACK] espNowTask highWaterMark=%u @%lu ms\r\n", (unsigned)high, nowMs);
      }
    }

    // Periodic power/heap diagnostics to detect brownout-like conditions
    static unsigned long lastPowerLogMs = 0;
    if (nowMs - lastPowerLogMs >= 5000) {
      lastPowerLogMs = nowMs;
      // Use Arduino API for free heap size (available in this build environment)
      size_t freeHeap = ESP.getFreeHeap();
      printf("[POWER] freeHeap=%u bytes @%lu ms\r\n", (unsigned)freeHeap, nowMs);
    }

    // process all queued received messages immediately
    unsigned long processStartMs = millis();
    while (recvQueue && xQueueReceive(recvQueue, &q, 0) == pdTRUE) {
      if (self->_espnow->isPaused()) continue;
      // printf("#@##### EspNowTask::taskRunner: Received message of length %d\r\n", q.len);
      int len = q.len;
      memcpy(networkReceiverAddress, q.mac, 6);
      const uint8_t* data = q.data;
            unsigned long now = millis();
            recvCount++;
            unsigned long rnow = millis();
            unsigned long enq = (unsigned long)q.enqueueMs;
            unsigned long latency = (rnow >= enq) ? (rnow - enq) : 0;
            // Reduced logging: only log latency if >10ms or every 50 messages
            static uint32_t logCounter = 0;
            if (++logCounter % 50 == 0 || latency > 10) {
              // printf("#@##### EspNowTask::taskRunner: Received message #%u length %d @%lu ms (enq@%lu latency=%lu ms)\r\n",
              //   (unsigned)recvCount, q.len, rnow, enq, latency);
            }
      // remocon_timeout is no longer tracked (ybRemocon removed)
      // Pairing messages are single-byte PAIR_REQ / PAIR_RESP
      if (len == 1) {
        const uint8_t PAIR_REQ = 0xA1;
        const uint8_t PAIR_RESP = 0xA2;
        if (data[0] == PAIR_REQ) {
          // Received pairing request: ensure peer exists and reply with PAIR_RESP
          esp_err_t r;
          esp_now_peer_info_t peerInfo;
      static unsigned long lastStatsMs = 0;
      unsigned long statsNow = millis();
      if (statsNow - lastStatsMs >= 5000) {
        lastStatsMs = statsNow;
        if (pEspNow) {
          printf("[STATS] sent=%u success=%u fail=%u recvDropped=%u recv=%u lastRSSI=%d\r\n",
                 (unsigned)pEspNow->getSentCount(), (unsigned)pEspNow->getSuccessCount(),
                 (unsigned)pEspNow->getFailCount(), (unsigned)pEspNow->getRecvDropCount(),
                 (unsigned)recvCount, (int)pEspNow->getRSSI());
        }
      }
          memset(&peerInfo, 0, sizeof(peerInfo));
          memcpy(peerInfo.peer_addr, networkReceiverAddress, 6);
          peerInfo.channel = 0;
          peerInfo.encrypt = false;
          r = esp_now_add_peer(&peerInfo);
          if (r != ESP_OK && r != ESP_ERR_ESPNOW_EXIST) {
            printf("Pairing: failed to add peer for response: %s\r\n", esp_err_to_name(r));
          } else if (pEspNow && gVehicleStatus.mode == YBCAR_LINE_REMOCON &&
                     !pEspNow->hasReceiver() && !pEspNow->setReceiver(q.mac)) {
            printf("Pairing: failed to register legacy remote for telemetry\r\n");
          }
          uint8_t resp[1] = {PAIR_RESP};
          r = esp_now_send((uint8_t*)networkReceiverAddress, resp, sizeof(resp));
          printf("Pairing: sent response to %02X:%02X:%02X:%02X:%02X:%02X (res=%s)\r\n",
                 networkReceiverAddress[0], networkReceiverAddress[1], networkReceiverAddress[2], networkReceiverAddress[3], networkReceiverAddress[4], networkReceiverAddress[5], esp_err_to_name(r));
          continue;
        } else if (data[0] == PAIR_RESP) {
          // Received response to our broadcast -> if we're pairing, adopt this MAC
          if (pEspNow && pEspNow->isPairingActive()) {
            printf("Pairing: response received from %02X:%02X:%02X:%02X:%02X:%02X - pairing\r\n",
                   networkReceiverAddress[0], networkReceiverAddress[1], networkReceiverAddress[2], networkReceiverAddress[3], networkReceiverAddress[4], networkReceiverAddress[5]);
            if (pEspNow->setReceiver(networkReceiverAddress)) {
              printf("Pairing: paired with %02X:%02X:%02X:%02X:%02X:%02X\r\n", networkReceiverAddress[0], networkReceiverAddress[1], networkReceiverAddress[2],
                     networkReceiverAddress[3], networkReceiverAddress[4], networkReceiverAddress[5]);
              if (pLCD) {
                char buf[32];
                sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X", networkReceiverAddress[0], networkReceiverAddress[1], networkReceiverAddress[2], networkReceiverAddress[3], networkReceiverAddress[4],
                        networkReceiverAddress[5]);
                pLCD->draw16String(10, 250, LCD_WARNING, LCD_BG, buf, 1, 0);
              }
            } else {
              printf("Pairing: setReceiver failed\r\n");
              if (pLCD) {
                const char* fail = "페어링 실패";
                Adafruit_ILI9341* t = pLCD->getTFT();
                if (t) {
                  int w = pLCD->draw16Length(fail, 1);
                  t->fillRect(10, 250, w + 6, 12, LCD_BG);
                }
                pLCD->draw16String(10, 250, LCD_WARNING, LCD_BG, fail, 1, 0);
              }
            }
            // stop pairing mode
            pEspNow->stopPairing();
            continue;
          }
        }
      }

      if (pEspNow && pEspNow->handleTagRemotePacket(q.mac, data, len)) {
        continue;
      }

      if (len == (int)sizeof(LegacyRemoteButtonPacket)) {
        LegacyRemoteButtonPacket message;
        memcpy(&message, data, sizeof(message));
        if (pEspNow && gVehicleStatus.mode == YBCAR_LINE_REMOCON &&
            message.buttonId <= MKEY_BISANG && message.buttonState <= 1) {
          if (!pEspNow->hasReceiver()) {
            pEspNow->setReceiver(networkReceiverAddress);
          }
          pEspNow->updateLegacyRemoteInput(q.mac, message.buttonId, message.buttonState);
        }
        pLED->blinkGreen(2);
        continue;
      }

      if (len == sizeof(REMOCON_STATUS)) {
        REMOCON_STATUS* remocon_recv = (REMOCON_STATUS*)data;
        if (pEspNow) {
          pEspNow->onDataRecvVehicle(networkReceiverAddress, data, len);
        }
        continue;
      } 
      else if (len == sizeof(RfButtonMessage)) {
        // RfButtonMessage 수신 처리
        RfButtonMessage* m = (RfButtonMessage*)data;
        rxRSSI = m->tx_rssi;
        //printf("[BUTTON] len=%d buttonId=%d state=%d rssi=%d\r\n",  len, m->buttonId, m->buttonState, m->tx_rssi);
        // 차량(수신부)이 리모컨 버튼을 받으면 자동으로 송신부 MAC 저장
        if (pEspNow && gVehicleStatus.mode == YBCAR_LINE_REMOCON &&
            m->buttonId <= MKEY_BISANG && m->buttonState <= 1) {
          if (!pEspNow->hasReceiver()) {
            pEspNow->setReceiver(networkReceiverAddress);
          }
          pEspNow->setLastRxRSSI(m->tx_rssi);
        }
        
        if (pEspNow && gVehicleStatus.mode == YBCAR_LINE_REMOCON) {
          pEspNow->updateLegacyRemoteInput(q.mac, *m);
        }
        pLED->blinkGreen(2);
        continue;
      }
      else if (len == sizeof(vehicle_message)) {
        vehicle_message* m = (vehicle_message*)data;
        {
          // ESP-NOW 수신: 배터리 전압 반영
          // motor_temperature / fet_temperature / main_current 는
          // CAN 수신(espCan::handleResponseMessage)에서만 업데이트됨
          gMainBatteryInfo.v_now              = m->msg_vehicleStatus.batteryInfo.v_now;
          // motorTemp / fetTemp / motorCurrent 는 여기서 갱신하지 않음
          rxRSSI = m->msg_vehicleStatus.tx_rssi;
          if (pEspNow) {
            pEspNow->setLastRxRSSI(m->msg_vehicleStatus.tx_rssi);
          }
          pLED->blinkGreen(2);
        }
        continue;
      }
      // unknown size — ignore
    }

    // Log processing time if excessive
    unsigned long processEndMs = millis();
    if (processEndMs - processStartMs > 50) {
      // printf("[TIMING] EspNowTask queue processing took %lu ms\r\n", processEndMs - processStartMs);
    }

    // No unconditional delay here — waiting is handled by ulTaskNotifyTake above.
    // Removing vTaskDelay prevents the task from being blocked in a delay
    // state where xTaskNotifyGive cannot wake it, which caused enqueue->process
    // latency spikes up to `delayMs` (observed ~80-100 ms).
  }
}

// Task-local ESP-NOW receive handler (migrated from main.cpp)
void EspNowTask::onDataReceived(const uint8_t* mac, const uint8_t* data, int len) {
  static uint32_t taskRecvCount = 0;
  taskRecvCount++;
  if (otaInProgress) {
    return;
  }
  if (pEspNow && pEspNow->isPaused()) return;
  if (!recvQueue) {
    printf("[ESP-NOW] onDataReceived: recvQueue == nullptr\r\n");
    return;  // queue not available
  }

  QueuedMsg q;
  memcpy(q.mac, mac, 6);
  q.len = (len > (int)sizeof(q.data)) ? (int)sizeof(q.data) : len;
  q.enqueueMs = millis();
  memcpy(q.data, data, q.len);

  // enqueue without blocking to keep callback fast; drop if queue full
  BaseType_t r = xQueueSend(recvQueue, &q, 0);
  if (r != pdTRUE) {
    // queue full — record drop (keeps callback fast; do not block)
    recvDropCount++;
    //printf("[ESP-NOW] Queue full, dropped packet #%u\r\n", taskRecvCount);
  } else {
    // Brief log every 10 packets
    if (taskRecvCount % 10 == 0) {
      //printf("[ESP-NOW] Enqueued packet #%u len=%d\r\n", taskRecvCount, len);
    }
    // Wake the task so it processes the packet immediately.
    if (taskHandle) {
      xTaskNotifyGive(taskHandle);
    }
  }
}

// Send-complete handler executed in the EspNowTask context
void EspNowTask::onSendComplete(bool success) {
  // Mirror prior behavior from main.cpp: blink LED for success/failure
  // if (pLED) {
  //   if (success)
  //     pLED->showSuccess();
  //   else
  //     pLED->showError();
  // }
}
