#ifndef ESPCAN_H
#define ESPCAN_H

#include <Arduino.h>
#include <driver/twai.h>

#include "../../inc/typedef.h"
// Forward declarations
class smLCD;

#include "../drv_navi/switch_navi/switch_navi.h"

#define DEADZONE      0.08f
#define MAG_THRESHOLD 0.10f

// CAN 메시지 ID (차량 실제 프로토콜)
enum CANMessageType {
  CAN_TX_GET_CONFIG = 0x700,    // Config Read Command
  CAN_TX_PUT_CMD = 0x701,       // Config Writer Command Remocon to VCU
  CAN_TX_MANUAL_BRAKE = 0x704,
  CAN_TX_SAVE_CMD = 0x708,      // CAN SaveConfigEvent (0x708~0x70F)
  CAN_RX_DATA_ID_BASE = 0x5B0,  // CAN_RetrieveConfigEvent (0x5B0~0x5B7, 8개 메시지)
  CAN_RX_RESPONSE_ID = 0x5B8    // CAN_From_VCU
};
#define CAN_RX_DATA_ID 0x05B0
#define CAN_RX_RESPONSE_ID 0x05B8


class espCan {
 public:
  espCan();

  // 초기화
  bool begin(gpio_num_t txPin = GPIO_NUM_17, gpio_num_t rxPin = GPIO_NUM_16);

  // CAN 통신
  bool sendMessage(uint32_t id, const uint8_t* data, uint8_t len);
  bool receiveMessage(twai_message_t& message);
  bool isMessageAvailable();

  // 설정 모드
  bool enterSettingsMode();  // SELECT+LEFT+RIGHT 조합으로 진입
  bool exitSettingsMode();
  bool isInSettingsMode();

  // 설정 데이터 송수신 (실제 프로토콜)
  bool requestConfig();  // 0x700: Config Read (retrieve=1)
  bool saveConfig();     // 0x708: Config Save
  bool updateConfig(uint8_t index, const uint8_t* data, uint8_t len);      // 0x701: Config Write
  bool parseConfigData(uint32_t canId, const uint8_t* data, uint8_t len);  // 0x5B0~0x5B7 파싱

  // 설정 데이터 버퍼 (8개 메시지 x 8바이트 = 64바이트)
  uint8_t configBuffer[64];
  uint8_t getBufferIndex() const { return bufferIndex; }
  bool isConfigComplete() const { return bufferIndex >= 8; }

  // 핸들러 설정
  void setHandlers(smLCD* lcd);

  // 업데이트 (loop에서 호출)
  void update();

  // Pause/resume polling (used during OTA)
  void pause();
  void resume();
  bool isPaused() const;

  // 콜백 설정
  void setReceiveCallback(void (*callback)(const twai_message_t&));

  // Check if TWAI transmit queue is clear (no pending messages)
  bool canIsReady();

  // Software-only loopback test: directly inject messages into RX path
  // count: number of test messages to inject
  bool runSoftwareLoopback(uint8_t count = 5);
  // Force TWAI driver reset (stop/uninstall and re-init). Manual recovery helper.
  bool resetDriver();

  // 상수
  static const gpio_num_t CAN_TX_PIN = GPIO_NUM_17;
  static const gpio_num_t CAN_RX_PIN = GPIO_NUM_16;
  uint8_t CAN_BUF_IDX;
  uint8_t CAN_RX_BUF[8][8];
  // CAN_RESPONSE can_resp;
  uint8_t recv_can_emergency = 0;
  uint16_t can_timeout = 0;

  // Pause flag
  volatile bool _paused = false;
  void CAN_PUT_CommandEvt();
  
 private:
  bool initialized;

  smLCD* pLcd;

  bool settingsMode;
  unsigned long lastMessageTime;
  VEHICLE_ACTION getVehicleActionFromRF(VEHICLE_ACTION action,VEHICLE_ACTION previousAction, unsigned long elapsedTime);
  void (*receiveCallback)(const twai_message_t&);

  // 설정 데이터 버퍼 인덱스
  uint8_t bufferIndex;

  // 상태 전환 추적 변수 (부드러운 회전 전환용)
  unsigned long lastCommandTime;     // 마지막 명령 수신 시간 (안전 체크용)
  unsigned long savedStopElapsedTime; // STOP→TURN 전환 시 정지 경과 시간 저장
  
  // ✅ 전진/후진 방향 전환 안전 로직 추가
  VEHICLE_ACTION lastDrivingDirection;  // 마지막 주행 방향 (전진/후진)
  unsigned long directionChangeRequestTime;  // 방향 전환 요청 시작 시간
  bool waitingForStop;  // 정지 대기 중 플래그
  
  static const unsigned long TRANSITION_TIMEOUT_MS = 1500; // 정지 후 타임아웃 (1000ms = 1초)
  static const unsigned long SAFETY_TIMEOUT_MS = 1000;      // 무선 리모컨 안전 타임아웃 (500ms)
  static const unsigned long DIRECTION_CHANGE_STOP_TIME_MS = 300;  // 방향 전환 시 필수 정지 시간 (300ms)

  // 🚀 슬루 레이트 제한을 위한 현재 모터 출력 값 (-1.0 ~ +1.0)
  float currentLeftMotor;   // 현재 왼쪽 모터 출력 (실제 적용 중인 값)
  float currentRightMotor;  // 현재 오른쪽 모터 출력 (실제 적용 중인 값)
  float currentForward;     // ✅ 현재 전진/후진 속도
  float currentTurn;        // ✅ 현재 회전량
  unsigned long lastSlewUpdateTime;  // 마지막 슬루 레이트 업데이트 시간

  // 내부 처리 함수
  void unpack7(const uint8_t in[7], int16_t &rpm1, int16_t &rpm2, uint8_t &current, uint16_t &batt10, uint8_t &motor_temp7, uint8_t &fet_temp7);
  void processReceivedMessage(const twai_message_t& message);
  void handleConfigDataMessage(uint32_t canId, const twai_message_t& message);
  void handleResponseMessage(const twai_message_t& message);

  // 스핀 상태 관리
 // bool _isSpinning;  // 현재 스핀 중인지 여부 (emb 갱신 억제용)
};

#endif  // ESPCAN_H
