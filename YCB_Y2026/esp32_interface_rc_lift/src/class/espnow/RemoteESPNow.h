#ifndef REMOTE_ESPNOW_H
#define REMOTE_ESPNOW_H

#include <Arduino.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>

#include "../../inc/messages.h"

class EspNowTask;  // forward declare task helper

// 전송 상태 콜백 타입
typedef void (*SendCallback)(bool success);

// 업데이트 콜백 타입 (배터리 레벨, RSSI 값)
typedef void (*UpdateCallback)(uint8_t batteryLevel, int8_t rssi);

// 수신 콜백 타입 (MAC 주소, 데이터, 데이터 길이)
typedef void (*ReceiveCallback)(const uint8_t* mac, const uint8_t* data, int len);

// Pairing timeout (seconds)
#ifndef PAIRING_TIMEOUT_SEC
#define PAIRING_TIMEOUT_SEC 15
#endif

class RemoteESPNow {
 public:
  struct RemoteControlSnapshot {
    uint8_t legacyAction = MKEY_STOP;
    bool legacyActive = false;
    bool legacyFresh = false;
    bool tagRegistered = false;
    bool tagFresh = false;
    uint8_t tagKeys = 0;
  };

  enum TagRemotePairStatus : uint8_t {
    TAG_PAIR_UNREGISTERED = 0,
    TAG_PAIR_WAITING,
    TAG_PAIR_REGISTERED,
    TAG_PAIR_TIMEOUT,
  };

  RemoteESPNow();

  // 초기화
  bool begin();
  // 모드에 따른 초기화 (송신부/수신부 구분)
  bool begin(YBCAR_MODE mode);

  // 수신기 설정
  bool setReceiver(const uint8_t* macAddress);
  bool setReceiver(uint8_t mac0, uint8_t mac1, uint8_t mac2, uint8_t mac3, uint8_t mac4,
                   uint8_t mac5);

  // 데이터 전송
  // bool sendButtonPress(uint8_t buttonId);
  // bool sendButtonRelease(uint8_t buttonId);
  // bool sendButtonState(uint8_t buttonId, uint8_t state);
  bool sendData(const RfButtonMessage* data);
  // Send vehicle telemetry message
  bool sendVehicle();
  bool SendRFButton(uint8_t buttonState);
  void updateLegacyRemoteInput(const uint8_t* mac, const RfButtonMessage& message);
  void updateLegacyRemoteInput(const uint8_t* mac, uint8_t buttonId, uint8_t buttonState);
  bool handleTagRemotePacket(const uint8_t* mac, const uint8_t* data, int len);
  RemoteControlSnapshot getRemoteControlSnapshot() const;
  bool startTagRemotePairing(uint32_t timeout_ms = 15000);
  TagRemotePairStatus getTagRemotePairStatus() const;

  // 콜백 설정
  void setSendCallback(SendCallback callback);
  void setUpdateCallback(UpdateCallback callback);
  void setReceiveCallback(ReceiveCallback callback);

  // Task-level hook for received vehicle payloads
  void onDataRecvVehicle(const uint8_t* mac, const uint8_t* data, int len);

  // RSSI 측정
  int8_t getRSSI();
  void setLastRxRSSI(int8_t rssi);  // 수신 RSSI 업데이트
  int8_t getEstimatedDistance();     // RSSI 기반 거리 추정 (미터)
  uint8_t getBatteryLevel();

  // 업데이트 (1초 주기로 호출)
  void update();

  // convenience: initialize, set receiver and start espNow task
  bool initializeAndStart(const uint8_t* receiverMac);
  bool startTask();
  void stopTask();

  // Pause/resume periodic activity (used during OTA)
  void pause();
  void resume();
  bool isPaused() const;

  // Get remaining pairing time in ms (0 if not pairing)
  unsigned long getPairingRemainingMs() const;

  // Pairing: broadcast handshake initiated by combo key
  bool startPairing(uint32_t timeout_ms = 15000);
  void stopPairing();
  bool isPairingActive() const { return pairingActive; }

  // MAC 주소 가져오기
  String getMacAddress();
  void printMacAddress();

  // 수신기(페어링된 장치) MAC 문자열 반환 (없으면 빈 문자열)
  String getReceiverMacString();
  // 상태 확인
  bool isInitialized();
  bool hasReceiver();

  // 통계
  uint32_t getSentCount();
  uint32_t getSuccessCount();
  uint32_t getFailCount();
  // Number of receive messages dropped because the internal queue was full
  uint32_t getRecvDropCount();
  void resetStats();

  // destructor
  ~RemoteESPNow();
  // vehicle_message vehicle_message;
  REMOCON_STATUS remocon_recv_status;

 private:
  EspNowTask* espNowTask = nullptr;

 private:
  uint8_t receiverMac[6];
  bool initialized;
  bool receiverSet;
  SendCallback sendCallback;
  UpdateCallback updateCallback;
  ReceiveCallback receiveCallback;

  // 통계
  uint32_t sentCount;
  uint32_t successCount;
  uint32_t failCount;

  // RSSI 및 배터리
  int8_t lastRSSI;      // 마지막 수신 RSSI (ESP-NOW 수신 시 업데이트)
  int8_t lastTxRSSI;    // 송신 RSSI (메시지에 포함된 값)
  uint8_t batteryLevel;
  unsigned long lastUpdateTime;

  // Pause flag controlled externally (e.g., during OTA)
  volatile bool _paused = false;

  mutable portMUX_TYPE remoteInputMux = portMUX_INITIALIZER_UNLOCKED;
  uint8_t legacyAction = MKEY_STOP;
  bool legacyActive = false;
  bool legacyWaitForRelease = false;
  uint32_t legacyLastRxMs = 0;
  uint32_t legacyConnectionLastRxMs = 0;
  bool legacyConnectionSeen = false;
  RfButtonMessage legacyLastButton = {};
  uint8_t tagRemoteMac[6] = {};
  bool tagRemoteRegistered = false;
  bool tagPairingActive = false;
  bool tagWaitForRelease = false;
  uint8_t tagPairStatus = TAG_PAIR_UNREGISTERED;
  uint32_t tagPairStartedMs = 0;
  uint32_t tagPairTimeoutMs = 0;
  uint32_t tagLastRxMs = 0;
  uint8_t tagKeyState = 0;
  uint16_t tagSequence = 0;
  uint32_t tagSessionId = 0;
  bool tagSequenceValid = false;

  // Pairing state
  bool pairingActive = false;
  unsigned long pairingStartMs = 0;
  unsigned long pairingTimeoutMs = 0;
  unsigned long lastPairBroadcastMs = 0;
  int lastPairingSecShown = -1;  // cache last shown second for countdown display

  // 정적 콜백 (ESP-NOW는 정적 함수만 허용)
  static RemoteESPNow* instance;
  static void onDataSentStatic(const uint8_t* mac_addr, esp_now_send_status_t status);
  static void onDataRecvStatic(const uint8_t* mac, const uint8_t* data, int len);

  // 내부 함수
  void onDataSent(const uint8_t* mac_addr, esp_now_send_status_t status);
  void onDataRecv(const uint8_t* mac, const uint8_t* data, int len);
};

#endif  // REMOTE_ESPNOW_H
