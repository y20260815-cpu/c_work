// clang-format off
#include "espCan.h"
#include "speed_display.h"
#include "fnr_drive_lock.h"
#include <esp_err.h>
#include <Preferences.h>

#include "../../inc/extern.h"
#include "../../inc/debug_config.h"
#include "../lcd/smLCD.h"
#include "../drv_navi/switch_navi/switch_navi.h"
// Debug TX toggle pin for scope trigger
#define CAN_DEBUG_TX_PIN 27

static espCan _gCAN;
espCan* pCAN = &_gCAN;

espCan::espCan() {
  initialized = false;
  pLcd = nullptr;
  settingsMode = false;
  lastMessageTime = 0;
  receiveCallback = nullptr;
  bufferIndex = 0;
  memset(configBuffer, 0, sizeof(configBuffer));
  _paused = false;
  //lastDrivingAction = ACTION_STOP;
  //lastStopTime = 0;
  lastCommandTime = 0;
  savedStopElapsedTime = 0;  // 초기화 추가
  
  // ✅ 방향 전환 안전 로직 초기화
  lastDrivingDirection = ACTION_STOP;
  directionChangeRequestTime = 0;
  waitingForStop = false;
  
  // 🚀 슬루 레이트 초기화
  currentLeftMotor = 0.0f;
  currentRightMotor = 0.0f;
  currentForward = 0.0f;   // ✅ 전진/후진 속도 초기화
  currentTurn = 0.0f;      // ✅ 회전량 초기화
  lastSlewUpdateTime = 0;
}

bool espCan::begin(gpio_num_t txPin, gpio_num_t rxPin) {
  CAN_LOG("espCan: ESP32 내장 CAN 초기화 시작...\r\n");
  // initialize debug GPIO for transmit timing tracing
  pinMode(CAN_DEBUG_TX_PIN, OUTPUT);
  digitalWrite(CAN_DEBUG_TX_PIN, LOW);

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(txPin, rxPin, TWAI_MODE_NO_ACK);

  // TWAI 타이밍 설정 (500 kbps)
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

  // TWAI 필터 설정 (모든 메시지 수신)
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  // TWAI 드라이버 설치
  esp_err_t result = twai_driver_install(&g_config, &t_config, &f_config);
  if (result != ESP_OK) {
    printf("espCan: CAN 드라이버 설치 실패! 오류: %d\r\n", result);
    return false;
  }

  // TWAI 시작
  result = twai_start();
  if (result != ESP_OK) {
    printf("espCan: CAN 시작 실패! 오류: %d\r\n", result);
    twai_driver_uninstall();
    return false;
  }

  initialized = true;

  CAN_LOG("espCan: ESP32 내장 CAN 초기화 완료\r\n");
  CAN_LOG("espCan: 보드레이트: 500 kbps\r\n");
  CAN_LOG("espCan: TX 핀: GPIO %d, RX 핀: GPIO %d\r\n", txPin, rxPin);

  return true;
}

bool espCan::sendMessage(uint32_t id, const uint8_t* data, uint8_t len) {
  if (!initialized) {
    printf("espCan: CAN이 초기화되지 않음\r\n");
    return false;
  }

  if (len > 8) {
    printf("espCan: CAN 메시지 길이 초과 (최대 8바이트)\r\n");
    return false;
  }

  // TWAI 메시지 구성
  twai_message_t message;
  message.identifier = id;
  message.data_length_code = len;
  message.flags = TWAI_MSG_FLAG_NONE;  // 표준 프레임

  for (uint8_t i = 0; i < len; i++) {
    message.data[i] = data[i];
  }

  // Log TWAI driver status before transmit
  twai_status_info_t status_info;
  esp_err_t sst = twai_get_status_info(&status_info);
  if (sst != ESP_OK) {
    printf("espCan: twai_get_status_info() 실패: %d (%s)\r\n", sst, esp_err_to_name(sst));
  } else {
    // printf("espCan: TWAI 상태 - TX 큐: %u, RX 큐: %u, TX 오류 카운터: %u, RX 오류 카운터:
    // %u\r\n",
    //        status_info.msgs_to_tx, status_info.msgs_to_rx, status_info.tx_error_counter,
    //        status_info.rx_error_counter);
  }

  // Toggle debug pin to mark transmit interval for oscilloscope
  // digitalWrite(CAN_DEBUG_TX_PIN, HIGH);
  esp_err_t result = twai_transmit(&message, pdMS_TO_TICKS(10));
  // digitalWrite(CAN_DEBUG_TX_PIN, LOW);

  if (result == ESP_OK) {
    //printf("espCan: CAN 메시지 전송: ID=0x%03X, Len=%d\r\n", id, len);
    return true;
  } else {
    const char* name = esp_err_to_name(result);
    printf("espCan: CAN 메시지 전송 실패! 오류: %d (%s)\r\n", result, name ? name : "(unknown)");
    return false;
  }
}

bool espCan::receiveMessage(twai_message_t& message) {
  if (!initialized)
    return false;
  esp_err_t result = twai_receive(&message, 0);
  return (result == ESP_OK);
}

bool espCan::isMessageAvailable() {
  if (!initialized)
    return false;
  twai_status_info_t status_info;
  esp_err_t result = twai_get_status_info(&status_info);
  if (result == ESP_OK)
    return (status_info.msgs_to_rx > 0);
  return false;
}

bool espCan::enterSettingsMode() {
  CAN_LOG("espCan: === 설정 모드 진입 ===\r\n");
  settingsMode = true;
  bufferIndex = 0;
  memset(configBuffer, 0, sizeof(configBuffer));
  bool success = requestConfig();
  if (success && pLcd) {
    pLcd->clear();
    pLcd->setTextSize(2);
    pLcd->printTextCentered("설정 모드", 10, LCD_ACCENT);
    pLcd->setTextSize(1);
    pLcd->printTextCentered("Config 읽는 중...", 40, LCD_WARNING);
  }
  return success;
}

bool espCan::exitSettingsMode() {
  CAN_LOG("espCan: === 설정 모드 종료 ===\r\n");
  settingsMode = false;
  bufferIndex = 0;
  if (pLcd) {
    pLcd->clear();
    pLcd->drawMainScreen();
  }
  return true;
}

bool espCan::isInSettingsMode() { return settingsMode; }

// 0x701: Config Write Command
bool espCan::updateConfig(uint8_t index, const uint8_t* data, uint8_t len) {
  // printf("espCan: Config 업데이트 (0x701): index=%d, len=%d\r\n", index, len);
  if (len > 8) {
    printf("espCan: 데이터 길이 초과 (최대 8바이트)\r\n");
    return false;
  }
  uint8_t buf[8];
  memset(buf, 0, 8);
  buf[0] = index;
  for (uint8_t i = 0; i < len && i < 7; i++) buf[i + 1] = data[i];
  return sendMessage(CAN_TX_PUT_CMD, buf, 8);
}

// 0x5B0~0x5B7: Config Data parsing
bool espCan::parseConfigData(uint32_t canId, const uint8_t* data, uint8_t len) {
  if (canId < CAN_RX_DATA_ID_BASE || canId > (CAN_RX_DATA_ID_BASE + 7))
    return false;
  uint8_t msgIndex = canId - CAN_RX_DATA_ID_BASE;
  uint8_t bufferOffset = msgIndex * 8;
  uint8_t copyLen = (len > 8) ? 8 : len;
  for (uint8_t i = 0; i < copyLen; i++) configBuffer[bufferOffset + i] = data[i];
  if (msgIndex >= bufferIndex)
    bufferIndex = msgIndex + 1;
  if (bufferIndex >= 8) {
    if (pLcd)
      pLcd->printTextCentered("Config 로드 완료!", 60, LCD_OK);
    return true;
  }
  return false;
}

void espCan::setHandlers(smLCD* lcd) {
  pLcd = lcd;
}

void espCan::update() {
  if (!initialized)
    return;
  if (_paused)
    return;
  while (isMessageAvailable()) {
    twai_message_t message;
    if (receiveMessage(message)) {
      processReceivedMessage(message);
      if (receiveCallback)
        receiveCallback(message);
    }
  }
}

void espCan::pause() {
  _paused = true;
  CAN_LOG("espCan: paused\r\n");
}

void espCan::resume() {
  _paused = false;
  CAN_LOG("espCan: resumed\r\n");
}

bool espCan::isPaused() const { return _paused; }

bool espCan::canIsReady() {
  if (!initialized)
    return false;
  twai_status_info_t status_info;
  esp_err_t sst = twai_get_status_info(&status_info);
  if (sst != ESP_OK) {
    printf("espCan: twai_get_status_info 실패: %d (%s)\r\n", sst, esp_err_to_name(sst));
    return false;
  }
  return true;
}

bool espCan::resetDriver() {
  CAN_LOG("espCan: resetDriver() invoked\r\n");
  if (!initialized) {
    CAN_LOG("espCan: driver not initialized, calling begin() to init\r\n");
    return begin(CAN_TX_PIN, CAN_RX_PIN);
  }
  esp_err_t r1 = twai_stop();
  if (r1 != ESP_OK)
    CAN_LOG("twai_stop() returned %d (%s)\r\n", r1, esp_err_to_name(r1));
  esp_err_t r2 = twai_driver_uninstall();
  if (r2 != ESP_OK)
    CAN_LOG("twai_driver_uninstall() returned %d (%s)\r\n", r2, esp_err_to_name(r2));
  initialized = false;
  bool ok = begin(CAN_TX_PIN, CAN_RX_PIN);
  // if (ok)
  //   printf("espCan: driver reset successful\r\n");
  // else
  //   printf("espCan: driver reset failed\r\n");
  return ok;
}

bool espCan::runSoftwareLoopback(uint8_t count) {
  CAN_LOG("espCan: running software loopback test (%d msgs)\r\n", count);
  for (uint8_t i = 0; i < count; ++i) {
    twai_message_t msg;
    msg.identifier = 0x600;
    msg.data_length_code = 8;
    msg.flags = TWAI_MSG_FLAG_NONE;
    for (int j = 0; j < 8; ++j) msg.data[j] = (uint8_t)(i + j);
    processReceivedMessage(msg);
    CAN_LOG("espCan: Loopback injected: ID=0x%03X, Len=%d\r\n", msg.identifier,  msg.data_length_code);
    delay(10);
  }
  return true;
}

void espCan::setReceiveCallback(void (*callback)(const twai_message_t&)) {
  receiveCallback = callback;
}

void espCan::processReceivedMessage(const twai_message_t& message) {
  lastMessageTime = millis();
  // printf("espCan: CAN 메시지 수신: ID=0x%03X, Len=%d\r\n", message.identifier,
  //       message.data_length_code);
  if (message.identifier >= CAN_RX_DATA_ID_BASE && message.identifier < (CAN_RX_DATA_ID_BASE + 8)) {
    handleConfigDataMessage(message.identifier, message);
  } else if (message.identifier == CAN_RX_RESPONSE_ID) {
    handleResponseMessage(message);
  } else {
    CAN_LOG("espCan: 알 수 없는 CAN ID: 0x%03X\r\n", message.identifier);
  }
}

static inline int16_t bit12_to_rpm(uint16_t enc) {
  enc &= 0x0FFF;
  // rpm = enc * 7200 / 4095 - 3600
  return (int16_t)(((int32_t)enc * 7200L) / 4095L - 3600L);
}
void espCan::unpack7(const uint8_t in[7], int16_t &rpm1, int16_t &rpm2, uint8_t &current, uint16_t &batt10, uint8_t &motor_temp7, uint8_t &fet_temp7)
{
  // ---- [0..3] rpm/current ----
  uint16_t enc1 = ((uint16_t)in[0] << 4) | ((in[1] >> 4) & 0x0F);
  uint16_t enc2 = ((uint16_t)(in[1] & 0x0F) << 8) | (uint16_t)in[2];

  current = in[3];

  rpm1 = bit12_to_rpm(enc1);
  rpm2 = bit12_to_rpm(enc2);

  // ---- [4..6] batt/temp ----
  batt10 = ((uint16_t)in[4] << 2) | ((in[5] >> 6) & 0x03);

  motor_temp7 = (uint8_t)(((in[5] & 0x3F) << 1) | ((in[6] >> 7) & 0x01));
  motor_temp7 &= 0x7F;

  fet_temp7 = (uint8_t)(in[6] & 0x7F);
}

void espCan::handleConfigDataMessage(uint32_t canId, const twai_message_t& message) {
  //   uint8_t RxData[8]={0,};
  CAN_LOG("#@# espCan: Config 데이터 메시지 수신 (0x5B0~0x5B7): ID=0x%03X\r\n", canId);
  uint8_t rx_idx = 0;
  rx_idx = canId - CAN_RX_DATA_ID;  // 0x5B0~0x5B5
  memcpy(&CAN_RX_BUF[rx_idx], message.data, 8);
  _SetBit(CAN_BUF_IDX, rx_idx);
}

void espCan::handleResponseMessage(const twai_message_t& message) {
  //  printf("espCan: VCU 응답 메시지 수신 (0x5B8)\r\n");
  BIT_SYSTEM_FLAG can_recvFlag;    
  uint8_t pwm1=0, pwm2=0, pwmx=0;
  can_timeout=CANLIVE_TIMEOUT;

  if (message.data_length_code >= 8) {

    int16_t rpm1,rpm2;
    uint8_t current, motor_temp7, fet_temp7;
    uint16_t batt10;
    uint8_t in[7];
    memcpy(in, message.data, 7);
    unpack7(in, rpm1, rpm2, current, batt10, motor_temp7, fet_temp7);
#ifdef MOTION_DIAGNOSTICS
    static uint32_t lastMotionRpmLogMs = 0;
    const uint32_t motionNow = millis();
    if (motionNow - lastMotionRpmLogMs >= 200) {
      lastMotionRpmLogMs = motionNow;
      printf("[MOTION_RPM] ms=%lu id=0x5B8 rpm1=%d rpm2=%d\n",
             (unsigned long)motionNow, rpm1, rpm2);
    }
#endif
    gMainBatteryInfo.v_now =  batt10/10.0f;//BUILD_UINT16(message.data[3], message.data[2]) / 10.0f;  // 현재 배터리 전압 (V);
    gVehicleStatus.vehicleStatus.motor_temperature = motor_temp7;
    gVehicleStatus.vehicleStatus.fet_temperature = fet_temp7;
    gVehicleStatus.vehicleStatus.main_current = current;

    gSpeedInfo.rpm1= rpm1;
    gSpeedInfo.rpm2= rpm2;
    can_recvFlag.u8 = message.data[7];
    float display_rpm = SpeedDisplay::selectedRpm(rpm1, rpm2, gCfg.speedDisplaySource);
    float v = display_rpm * (float)M_PI * WHEEL_DIAMETER_M / GEAR_RATIO_DEFAULT * 60.0f / 1000.0f * gCfg.velocity_K;
    //printf("@@@gSpeedInfo.velocity[%.2f]\r\n", v);
    gSystemFlag.emb = can_recvFlag.emb;
    gSystemFlag.bisang = can_recvFlag.bisang;
    gSystemFlag.emb_error = can_recvFlag.emb_error;
    if(gSystemFlag.emb) v=0;
    gSpeedInfo.velocity = v;
    //pLED->blinkRed(2);
     CAN_LOG("espCan: VCU 상태 - rpm[%d^%d], BatteryVolt=%.1f, fet_temp=%d, motor_temp=%d, emb=%d bisang=%d [0x%02X]\r\n", rpm1, rpm2, gMainBatteryInfo.v_now , fet_temp7, motor_temp7,gSystemFlag.emb, gSystemFlag.bisang, can_recvFlag.u8);
   }
}
VEHICLE_ACTION espCan::getVehicleActionFromRF(VEHICLE_ACTION action, VEHICLE_ACTION previousAction, unsigned long elapsedTime) {
  VEHICLE_ACTION rtnAction = action;
  switch(action){
    case ACTION_TURN_LEFT:
      if(elapsedTime <= TRANSITION_TIMEOUT_MS){
        if (previousAction == ACTION_JENJIN) {rtnAction = ACTION_TURN_LEFT_FF;}
        if (previousAction == ACTION_HUJIN)  {rtnAction = ACTION_TURN_LEFT_RR;}
      } else {
        if (previousAction == ACTION_JENJIN) {rtnAction = ACTION_FF_SPIN;}
        if (previousAction == ACTION_HUJIN)  {rtnAction = ACTION_RR_SPIN;}
      }
      break;
    case ACTION_TURN_RIGHT:
      if(elapsedTime <= TRANSITION_TIMEOUT_MS){
        if (previousAction == ACTION_JENJIN) {rtnAction = ACTION_TURN_RIGHT_FF;}
        if (previousAction == ACTION_HUJIN)  {rtnAction = ACTION_TURN_RIGHT_RR;}
      } else {
        if (previousAction == ACTION_JENJIN) {rtnAction = ACTION_FF_SPIN;}
        if (previousAction == ACTION_HUJIN)  {rtnAction = ACTION_RR_SPIN;}
      }
      break;
  }
  return rtnAction;
}



void espCan::CAN_PUT_CommandEvt() {
  const BUTTON_STATE bs = gVehicleStatus.button_status;
  static bool manualBrakeArmed = false;
  static FnrDriveLock::State driveLock;
  const bool fnrSelected = bs.ff || bs.rr;
  if (!fnrSelected) driveLock = FnrDriveLock::State();
  gVehicleStatus.fnrTimedStandby = driveLock.locked;
  const bool fnrDriveStandby = gVehicleStatus.fnrDriveStandby || driveLock.locked;
  static bool liftUpLocked = true;
  static bool liftDownLocked = true;
  static bool remoteLiftUpLocked = true;
  static bool remoteLiftDownLocked = true;
  static bool legacyReleasePending = false;
  static bool tagReleasePending = false;
  static bool previousLegacyActive = false;
  static bool previousTagFresh = false;
  static bool remoteDriveArmed = true;
  bool remoteLiftUp = false;
  bool remoteLiftDown = false;
  bool remoteVacuum = false;
  bool tagRemoteSelected = false;
  bool remoteDriving = false;
  uint8_t tagRemoteKeys = 0;

#ifndef OTA_WIFI_ONLY
  if (gVehicleStatus.mode == YBCAR_LINE_REMOCON) {
    const RemoteESPNow::RemoteControlSnapshot remote =
        pEspNow ? pEspNow->getRemoteControlSnapshot() : RemoteESPNow::RemoteControlSnapshot{};
    const bool localFnrActive = bs.ff || bs.rr;
    const bool remoteBlocked = localFnrActive || gCfg.flag_button_state.drawing_setup;
    if (remoteBlocked) legacyReleasePending = true;
    if (remoteBlocked || remote.legacyActive ||
        (previousLegacyActive && !remote.legacyActive) ||
        (previousTagFresh && !remote.tagFresh)) tagReleasePending = true;
    previousLegacyActive = remote.legacyActive;
    previousTagFresh = remote.tagFresh;

    if (!remoteBlocked && !remote.legacyActive) legacyReleasePending = false;
    if (!remoteBlocked && !remote.legacyActive &&
        remote.tagFresh && remote.tagKeys == 0) tagReleasePending = false;

    if (remoteBlocked) {
      gKeyAction = MKEY_STOP;
    } else if (remote.legacyActive) {
      if (!legacyReleasePending &&
          (remote.legacyAction == MKEY_FF || remote.legacyAction == MKEY_RR)) {
        gKeyAction = (KEY_ACTION)remote.legacyAction;
      } else {
        gKeyAction = MKEY_STOP;
      }
      remoteDriving = gKeyAction == MKEY_FF || gKeyAction == MKEY_RR;
    } else if (!tagReleasePending && remote.tagFresh && remote.tagKeys != 0) {
      const uint8_t keys = remote.tagKeys;
      tagRemoteKeys = keys;
      const bool forward = (keys & 0x01) != 0;
      const bool reverse = (keys & 0x02) != 0;
      const bool followStop = (keys & 0x10) != 0;
      tagRemoteSelected = true;
      remoteDriving = forward || reverse;
      if (followStop || (forward && reverse)) {
        gKeyAction = MKEY_STOP;
      } else if (forward) {
        gKeyAction = MKEY_FF;
      } else if (reverse) {
        gKeyAction = MKEY_RR;
      } else {
        gKeyAction = MKEY_STOP;
      }
      if (!forward && !reverse && !followStop) {
        remoteVacuum = (keys & 0x20) != 0;
      }
    } else {
      gKeyAction = MKEY_STOP;
    }
  }
#endif

  const bool liftBlocked = bs.ff || bs.rr || remoteDriving ||
                           gCfg.flag_button_state.drawing_setup;
  if (bs.ff || bs.rr || gCfg.flag_button_state.drawing_setup) remoteDriveArmed = false;
  if (liftBlocked) {
    liftUpLocked = true;
    liftDownLocked = true;
    remoteLiftUpLocked = true;
    remoteLiftDownLocked = true;
  } else {
    if (!bs.left) liftUpLocked = false;
    if (!bs.right) liftDownLocked = false;
    if ((tagRemoteKeys & 0x04) == 0) remoteLiftUpLocked = false;
    if ((tagRemoteKeys & 0x08) == 0) remoteLiftDownLocked = false;
  }
  const bool tagLiftBlocked = remoteDriving || (tagRemoteKeys & 0x10) != 0;
  if (tagLiftBlocked) {
    remoteLiftUpLocked = true;
    remoteLiftDownLocked = true;
  } else {
    remoteLiftUp = tagRemoteSelected && !remoteLiftUpLocked &&
                   (tagRemoteKeys & 0x04) != 0;
    remoteLiftDown = tagRemoteSelected && !remoteLiftDownLocked &&
                     (tagRemoteKeys & 0x08) != 0;
  }

  // ── 설정 메뉴 표시 중: 차량 강제 정지 후 즉시 리턴 ──────────────
  if (gCfg.flag_button_state.drawing_setup) {
    manualBrakeArmed = false;
    gKeyAction = MKEY_STOP;
    gVehicleStatus.liftCommandBits = 0;
    // 모터 정지 명령 전송
    uint8_t stopBuf[8] = {0};
    MY_TOGGLE stopToggle; stopToggle.u8 = 0; stopToggle.t_sw = 3;
    MY_BUTTON stopButton; stopButton.u8 = 0; stopButton.disablePID = 1;
    stopBuf[6] = (stopToggle.u8 & 0xE3) | (bs.release_brake ? 0x04 : 0);
    stopBuf[7] = stopButton.u8;
    sendMessage(CAN_TX_PUT_CMD, stopBuf, 8);
    const uint8_t manualBrake[] = {0xA5, 0};
    sendMessage(CAN_TX_MANUAL_BRAKE, manualBrake, sizeof(manualBrake));
    return;
  }
  // ─────────────────────────────────────────────────────────────────
  static unsigned long fullStopTime=0;        // 🆕 완전 정지 시작 시간
  static bool wasFullyStopped=false;          // 🆕 이전 완전 정지 상태
  static VEHICLE_ACTION swLastDir=ACTION_STOP; // 스위치 모드 마지막 허용 방향
  uint8_t buf[8];
  MY_TOGGLE _my_toggle;
  MY_BUTTON _my_button;
  _my_toggle.u8 = 0;
  _my_button.u8 = 0;
  _my_button.ioMsg=0;//0: normal 2:samboo
  _my_button.disablePID=1;
  uint8_t isRF=0;
  int16_t   _LeftMotor_velocity=0, _RightMotor_velocity=0;
  uint16_t  _limit_velocity=0;
  uint16_t  _volume_throttle=0;
  uint16_t  _volume_limit=0;
  float volume_throttle, volume_throttle1, volume_throttle2, volume_limit;
    
  // CAN 제어 주기가 20ms여도 기존 CANLIVE_TIMEOUT의 100ms 단위 의미를 유지한다.
  static uint32_t lastCanTimeoutMs = 0;
  const uint32_t canNowMs = millis();
  if (lastCanTimeoutMs == 0) lastCanTimeoutMs = canNowMs;
  const uint32_t timeoutTicks = (canNowMs - lastCanTimeoutMs) / 100u;
  if (timeoutTicks > 0) {
    can_timeout = (timeoutTicks >= can_timeout) ? 0 : (uint16_t)(can_timeout - timeoutTicks);
    lastCanTimeoutMs += timeoutTicks * 100u;
  }

  // ADC 원시값 [lo, hi] → [0.0, 1.0] 정규화 (실측 범위에 맞게 조정)
  auto remapADC = [](float v, float lo, float hi) -> float {
    float r = (v - lo) / (hi - lo);
    return r < 0.0f ? 0.0f : (r > 1.0f ? 1.0f : r);
  };
  const float ADC_THROT_MIN = 1200.0f / 4095.0f;
  const float ADC_THROT_MAX = 3000.0f / 4095.0f;
  volume_throttle1 = remapADC(pRelay->adc_value1, ADC_THROT_MIN, ADC_THROT_MAX);
  volume_throttle2 = remapADC(pRelay->adc_value2, ADC_THROT_MIN, ADC_THROT_MAX);
  volume_limit     = pRelay->adc_value3;
  gSpeedInfo.throttle1   = volume_throttle1;
  gSpeedInfo.throttle2   = volume_throttle2;
  gSpeedInfo.volumeLimit = volume_limit;  // LCD 표시용 원시값
  CAN_LOG("✅ volume_throttle1[%.2f]  volume_throttle2[%.2f]  volume_limit[%.2f]\r\n", volume_throttle1, volume_throttle2, volume_limit);

  // ── 리미터 볼륨 리맵: 데드밴드 이하 → 0, 이상 → [motorMinPwm~1.0] ──────
  // 적재량에 따른 모터 최소 구동 PWM 오프셋(motorMinPwm)을 보정하여
  // 리미터 볼륨이 데드밴드(1%)를 넘으면 즉시 모터가 구동 가능한 PWM부터 시작
  float eff_limit;
  {
    const float LIM_DEADBAND = 0.01f;  // 리미터 볼륨 불감 구간 (1%)
    const float motMin = gCfg.motorMinPwm / 100.0f;  // % → 0~1
    if (volume_limit <= LIM_DEADBAND) {
      eff_limit = 0.0f;
    } else {
      eff_limit = motMin + (volume_limit - LIM_DEADBAND) / (1.0f - LIM_DEADBAND) * (1.0f - motMin);
      if (eff_limit > 1.0f) eff_limit = 1.0f;
    }
  }

  // ── 스위치 모드 제어 ──────────────────────────────────────────────
  JoystickMotorControl joystickControl;
  {
    // ── 방향전환 보호: raw 토글 스위치(ff/rr)로 충돌 감지 → 충돌 시 SwitchNavi에 중립 강제 ──
    // (충돌: 전진 중 후진 요청 or 후진 중 전진 요청)
    // SwitchNavi가 중립을 보면 targetSpd=0으로 Jerk 감속 → _out이 0에 도달 시 isFullyStopped=true
    // → 다음 호출에서 swLastDir=ACTION_STOP → 충돌 해제 → 역방향 허용
    BUTTON_STATE bs_navi = bs;
    if (!bs.ff && !bs.rr && !remoteDriving && !remoteDriveArmed &&
        !gCfg.flag_button_state.drawing_setup) {
      remoteDriveArmed = true;
    }
    if (!bs.ff && !bs.rr && remoteDriveArmed && remoteDriving) {
      bs_navi.ff = (gKeyAction == MKEY_FF);
      bs_navi.rr = (gKeyAction == MKEY_RR);
      bs_navi.left = 0;
      bs_navi.right = 0;
      bs_navi.cruse = true;
      isRF = 1;
    }
    if (bs.ff || bs.rr) {
      bs_navi.left = 0;
      bs_navi.right = 0;
    }
    if (fnrDriveStandby) {
      bs_navi.ff = 0;
      bs_navi.rr = 0;
      bs_navi.left = 0;
      bs_navi.right = 0;
    }
    bool rawFF = (bool)(bs_navi.ff && !bs_navi.rr);
    bool rawRR = (bool)(bs_navi.rr && !bs_navi.ff);
    bool rawConflict = (rawFF && swLastDir == ACTION_HUJIN)
                    || (rawRR && swLastDir == ACTION_JENJIN);
    if (rawConflict) {
      bs_navi.ff = 0;  // SwitchNavi에 중립 입력 강제
      bs_navi.rr = 0;
    }
    joystickControl = gSwitchNavi.calculate(bs_navi, isRF ? 0.0f : volume_throttle1,
                                            isRF ? 0.0f : volume_throttle2, eff_limit);
    // swLastDir 갱신 (SwitchNavi 출력 기준)
    if (joystickControl.isFullyStopped) {
      swLastDir = ACTION_STOP;
    } else if (joystickControl.action==ACTION_JENJIN || joystickControl.action==ACTION_TURN_LEFT_FF || joystickControl.action==ACTION_TURN_RIGHT_FF) {
      swLastDir = ACTION_JENJIN;
    } else if (joystickControl.action==ACTION_HUJIN  || joystickControl.action==ACTION_TURN_LEFT_RR || joystickControl.action==ACTION_TURN_RIGHT_RR) {
      swLastDir = ACTION_HUJIN;
    }
  }

  

  // 🆕 완전 정지 시간 추적
  unsigned long currentTime = millis();
  if (joystickControl.isFullyStopped) {
    if (!wasFullyStopped) {
      fullStopTime = currentTime;  // 완전 정지 시작 시간 기록
    }
  } else {
    fullStopTime = currentTime;  // 완전 정지 아니면 시간 리셋
  }
  wasFullyStopped = joystickControl.isFullyStopped;

  unsigned long fullStopElapsed = currentTime - fullStopTime;
  
  CAN_LOG("🎮 모드: %s (Left[%.2f] Right[%.2f]) FullStop=%d Elapsed=%lums\r\n",   isRF ? "RF" : "조이스틱",      joystickControl.leftMotor,     joystickControl.rightMotor,    joystickControl.isFullyStopped,   fullStopElapsed);

  volume_throttle=(volume_throttle1>=volume_throttle2)? volume_throttle1:volume_throttle2;

  _volume_throttle=(uint16_t)(volume_throttle*1000.0f);
  _volume_limit=(uint16_t)(eff_limit*1000.0f);  // 항상 리맵된 eff_limit 사용
  _volume_throttle=(gVehicleStatus.button_status.cruse)? 1000:_volume_throttle;
 
  _limit_velocity=_volume_limit;
  
  _LeftMotor_velocity = (int16_t)(joystickControl.leftMotor * 1000.0f);
  _RightMotor_velocity = (int16_t)(joystickControl.rightMotor * 1000.0f);
  VEHICLE_ACTION actualAction = joystickControl.action;

 //=============================================
  //이전상태가 어떻더라도...
  _my_button.emergency=0;
  // 로컬 비상정지 입력 또는 VCU CAN 비상정지 신호를 처리한다.
  if (bs.emergency==0 || gSystemFlag.bisang)
  {
    actualAction = ACTION_BISANG;
    _my_button.emergency=1;
  }

  switch(actualAction){
    case ACTION_STOP:     _my_toggle.jenhujin = 0;    _my_toggle.t_sw = 3;   _limit_velocity = 0;    break;
    case ACTION_JENJIN:  _my_toggle.jenhujin = 1;   _my_toggle.t_sw = 3;    _limit_velocity=_volume_limit;    break;
    case ACTION_HUJIN:    _my_toggle.jenhujin = 2;    _my_toggle.t_sw = 3;    _limit_velocity=_volume_limit;    break;
    case ACTION_TURN_LEFT_FF:   _my_toggle.jenhujin = 1;  _my_toggle.t_sw = 1;    _limit_velocity=_volume_limit;    break;
    case ACTION_TURN_RIGHT_FF: _my_toggle.jenhujin = 1;  _my_toggle.t_sw = 2;    _limit_velocity=_volume_limit;     break;
    case ACTION_TURN_RIGHT_RR: _my_toggle.jenhujin = 2;  _my_toggle.t_sw = 2;    _limit_velocity=_volume_limit;    break;
    case ACTION_TURN_LEFT_RR:   _my_toggle.jenhujin = 2;  _my_toggle.t_sw = 1; _limit_velocity=_volume_limit;       break;
    case ACTION_FF_SPIN:  _my_toggle.jenhujin = 0;   _my_toggle.t_sw = bs.left ? 1 : 2;    _limit_velocity=_volume_limit;   break;
    case ACTION_RR_SPIN:   _my_toggle.jenhujin = 0;  _my_toggle.t_sw = bs.left ? 1 : 2;    _limit_velocity=_volume_limit;    break;
    case ACTION_BISANG:
      //_my_toggle.jenhujin = 0;
      //_my_toggle.t_sw = 3;
      _my_button.emergency=1;
      _LeftMotor_velocity=_RightMotor_velocity=_limit_velocity=0;
      break;
    default:    _my_toggle.jenhujin = 0;   _my_toggle.t_sw = 0;    _LeftMotor_velocity=_RightMotor_velocity=_limit_velocity=0;    break;
  }
  
  gVehicleStatus.vehicleStatus.vehicleAction=actualAction;

  // ==========================================
  // 장애물 감지에 따른 전진 속도 제어 (RF & 조이스틱 공통)
  // ==========================================
  if (pObstacle) {
    float obstacleDistance = pObstacle->getDistance();
    
    // 전진 동작인 경우만 장애물 체크
    if (actualAction == ACTION_JENJIN || 
        actualAction == ACTION_TURN_LEFT_FF || 
        actualAction == ACTION_TURN_RIGHT_FF) {
      
      // 0.3m 이하: 전진 불가
      if (obstacleDistance > 0 && obstacleDistance <= 0.3f) {
        CAN_LOG("🚫 장애물 너무 가까움 (%.2fm) → 전진 차단\r\n", obstacleDistance);
        actualAction = ACTION_STOP;
        _LeftMotor_velocity = 0;
        _RightMotor_velocity = 0;
        _limit_velocity = 0;
        _my_toggle.jenhujin = 0;
        _my_toggle.t_sw = 3;
      }
      // 1.0m 미만: 속도 제한 (최소 절대값 0.2)
      else if (obstacleDistance > 0 && obstacleDistance < 1.0f) {
        const float MIN_SPEED_RATIO = 0.2f;  // 최소 20% 속도
        float speedRatio = (obstacleDistance - 0.2f) / 0.8f;  // 0.2~1.0m → 0.0~1.0
        
        // 최소값 보장
        if (speedRatio < MIN_SPEED_RATIO) {
          speedRatio = MIN_SPEED_RATIO;
        }
        
        // 양수/음수 부호 유지하면서 속도 제한
        if (_LeftMotor_velocity > 0) {
          _LeftMotor_velocity = (int16_t)(_LeftMotor_velocity * speedRatio);
          if (_LeftMotor_velocity < 200) _LeftMotor_velocity = 200;  // 최소 PWM 200
        }
        if (_RightMotor_velocity > 0) {
          _RightMotor_velocity = (int16_t)(_RightMotor_velocity * speedRatio);
          if (_RightMotor_velocity < 200) _RightMotor_velocity = 200;  // 최소 PWM 200
        }
        
        CAN_LOG("⚠️ 장애물 감지 (%.2fm) → 속도 %.0f%%로 제한 (L=%d, R=%d)\r\n",    obstacleDistance, speedRatio * 100.0f, _LeftMotor_velocity, _RightMotor_velocity);
      }
    }
  }

  if(_my_button.emergency){
    gSwitchNavi.forceStop();
    _LeftMotor_velocity=0;
    _RightMotor_velocity=0;
    _limit_velocity=0;
  }
  _my_toggle.Lembrake=0;
  _my_toggle.Rembrake=0;
  // ── 후진 액션: 속도 부호 반전 (전진=+, 후진=-) ────────────
  // 폴리티 적용 전에 먼저 방향 부호 적용해야 전/후진이 구분됨
  if (actualAction == ACTION_HUJIN        ||
      actualAction == ACTION_TURN_LEFT_RR  ||
      actualAction == ACTION_TURN_RIGHT_RR ||
      actualAction == ACTION_RR_SPIN) {
    _LeftMotor_velocity  = -_LeftMotor_velocity;
    _RightMotor_velocity = -_RightMotor_velocity;
  }
  uint8_t barkeDelay=(uint8_t)(gCfg.brekeDelay/5);
  uint8_t useBatt=(uint8_t)gCfg.batt_voltage;
  //CAN 메시지 포맷: [LeftMotor_H, LeftMotor_L, Limit_H, Limit_L, RightMotor_H, RightMotor_L, Toggle, Button]
  // ① swap: 물리적으로 모터1/모터2가 바뀌어 설치된 경우 CAN 버퍼에서 교체
  int16_t canMotor1 = gCfg.motorSwap ? _RightMotor_velocity : _LeftMotor_velocity;
  int16_t canMotor2 = gCfg.motorSwap ? _LeftMotor_velocity  : _RightMotor_velocity;
  // ② 폴리티: motor1_reverse/motor2_reverse → 물리 채널 기준으로 방향 보정
  if (gCfg.motor1_reverse) canMotor1 = -canMotor1;
  if (gCfg.motor2_reverse) canMotor2 = -canMotor2;
  // ③ 트림: swap+폴리티 적용 후 물리 채널(canMotor1/2)에 최종 적용
  // 좌회전 → 좌측 물리채널 트림: swap=0이면 canMotor1, swap=1이면 canMotor2
  // 우회전 → 우측 물리채널 트림: swap=0이면 canMotor2, swap=1이면 canMotor1
  {
    bool trimCanMotor1;
    switch (actualAction) {
      case ACTION_TURN_LEFT_FF:
      case ACTION_TURN_LEFT_RR:
        trimCanMotor1 = !gCfg.motorSwap;
        break;
      case ACTION_TURN_RIGHT_FF:
      case ACTION_TURN_RIGHT_RR:
        trimCanMotor1 = (bool)gCfg.motorSwap;
        break;
      default:
        goto trim_done;
    }
    if (trimCanMotor1) canMotor1 = (int16_t)(canMotor1 * gCfg.driveTrim);
    else               canMotor2 = (int16_t)(canMotor2 * gCfg.driveTrim);
    trim_done:;
  }
  driveLock = FnrDriveLock::update(driveLock, millis(), gCfg.driveLockMinutes,
                                   fnrSelected, canMotor1 == 0 && canMotor2 == 0);
  gVehicleStatus.fnrTimedStandby = driveLock.locked;
  if (driveLock.locked) {
    gSwitchNavi.forceStop();
    canMotor1 = canMotor2 = 0;
    _LeftMotor_velocity = _RightMotor_velocity = _limit_velocity = 0;
    _my_toggle.jenhujin = 0;
    _my_toggle.t_sw = 3;
    if (!_my_button.emergency) {
      actualAction = ACTION_STOP;
      gVehicleStatus.vehicleStatus.vehicleAction = actualAction;
    }
  }
  buf[0] = HI_UINT16(canMotor1);
  buf[1] = LO_UINT16(canMotor1);
  buf[2] = barkeDelay;
  buf[3] = useBatt;
  buf[4] = HI_UINT16(canMotor2);
  buf[5] = LO_UINT16(canMotor2);
  buf[6] = (_my_toggle.u8 & 0xE3)
         | ((bs.release_brake || remoteVacuum) ? 0x04 : 0)
         | ((bs.left && !liftUpLocked) || remoteLiftUp ? 0x08 : 0)
         | ((bs.right && !liftDownLocked) || remoteLiftDown ? 0x10 : 0);
  buf[7] = _my_button.u8;
  gVehicleStatus.liftCommandBits = (buf[6] >> 3) & 0x03;
  
  uint8_t speed1, speed2, speedx;
  speed1=(uint8_t)(fabs(_LeftMotor_velocity/10.0f));
  speed2=(uint8_t)(fabs(_RightMotor_velocity/10.0f));
  speedx=(speed1>speed2)? speed1:speed2;
  gSpeedInfo.pwm_now        = speedx;
  gSpeedInfo.leftMotorPwm   = _LeftMotor_velocity;
  gSpeedInfo.rightMotorPwm  = _RightMotor_velocity;
  
  // ✅ 디버그: actualAction을 숫자와 문자열로 출력
  CAN_LOG(" ✅(3)actualAction[%d] [%s] speedx[%d]\r\n", actualAction, getVehicleActionString(actualAction), speedx);
  CAN_LOG("sendMessage _LeftMotor_velocity[%04d] _RightMotor_velocity[%04d] _limit_velocity[%04d] _my_toggle[%02X] _my_button[%02X] emergency=%d\r\n",  _LeftMotor_velocity, _RightMotor_velocity, _limit_velocity, _my_toggle.u8, _my_button.u8, _my_button.emergency); 
  sendMessage(CAN_TX_PUT_CMD, buf, 8);
  BUTTON_STATE brakeInputs = {};
  const bool brakeInputFresh = pButton && pButton->getBrakeReleaseInputs(brakeInputs);
  const bool manualEligible = brakeInputFresh && !brakeInputs.ff && !brakeInputs.rr
      && brakeInputs.emergency && !gSystemFlag.bisang && !remoteDriving
      && canMotor1 == 0 && canMotor2 == 0;
  if (!manualEligible) manualBrakeArmed = false;
  else if (!brakeInputs.release_brake) manualBrakeArmed = true;
  const uint8_t manualBrake[] = {0xA5,
      static_cast<uint8_t>(manualEligible && manualBrakeArmed && brakeInputs.release_brake)};
  sendMessage(CAN_TX_MANUAL_BRAKE, manualBrake, sizeof(manualBrake));

  // ── 누적 주행 시간 (PWM > 10 구간) ───────────────────────────────
  // PWM_DRIVE_THRESHOLD: 주행 중으로 인정할 최소 PWM 값
#define PWM_DRIVE_THRESHOLD 10
  static bool     _driving        = false;   // 이전 틱 주행 여부
  static uint32_t _driveStartMs   = 0;       // 현재 주행 구간 시작 시각
  static uint32_t _accumMs        = 0;       // 아직 초로 올리지 못한 ms 누적

  if (speedx > PWM_DRIVE_THRESHOLD) {
    if (!_driving) {
      // 주행 시작
      _driving      = true;
      _driveStartMs = millis();
      _accumMs      = 0;
    } else {
      // 주행 중: 경과 ms 누적
      uint32_t now     = millis();
      uint32_t elapsed = now - _driveStartMs;
      _driveStartMs    = now;
      _accumMs        += elapsed;
      if (_accumMs >= 1000) {
        gSpeedInfo.totalDriveTimeSec += _accumMs / 1000;
        _accumMs %= 1000;
      }
    }
  } else {
    if (_driving) {
      // PWM <= 10 으로 떨어지는 순간 → NVS 저장
      _driving = false;
      _accumMs = 0;  // 1초 미만 나머지는 버림
      Preferences prefs;
      prefs.begin("ybcar", false);
      prefs.putUInt("driveSec", gSpeedInfo.totalDriveTimeSec);
      prefs.end();
      CAN_LOG("espCan: 누적 주행시간 저장: %lu초\r\n",
             (unsigned long)gSpeedInfo.totalDriveTimeSec);
    }
  }
}
