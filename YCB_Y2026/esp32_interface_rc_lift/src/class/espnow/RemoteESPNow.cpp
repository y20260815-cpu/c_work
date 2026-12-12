// clang-format off
#include "RemoteESPNow.h"
#include <Preferences.h>
#include <WiFi.h>
#include "../../inc/extern.h"
#include "../../inc/legacy_telemetry.h"
#include "../espnowTask/EspNowTask.h"
// reference global vehicle status declared in main.cpp
// extern CAR_STATUS gVehicleStatus;

// pairing message types
static const uint8_t PAIR_REQ = 0xA1;
static const uint8_t PAIR_RESP = 0xA2;
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static const uint8_t TAG_REMOTE_FOLLOW_BIT = 0x10;
static const uint32_t LEGACY_REMOTE_TIMEOUT_MS = 500;
static const uint32_t LEGACY_CONNECTION_TIMEOUT_MS = 1000;
static const uint32_t TAG_REMOTE_TIMEOUT_MS = 300;

struct __attribute__((packed)) TagRemotePacketV4 {
  uint32_t magic;
  uint16_t sequence;
  int16_t distance_cm[4];
  uint16_t adc0_raw;
  uint16_t adc1_raw;
  uint16_t crc16;
  uint8_t version;
  uint8_t tag_id;
  uint8_t valid_mask;
  uint8_t key_state;
  uint16_t measurement_sequence;
  uint16_t measurement_age_ms;
  uint32_t session_id;
  uint8_t diagnostic_mask;
  int16_t first_path_cdbm[3];
  int16_t received_cdbm[3];
};
static_assert(sizeof(TagRemotePacketV4) == 45, "EZRT v4 packet size");

static uint16_t tagRemoteCrc16(const uint8_t* data, size_t length) {
  uint16_t crc = 0xFFFF;
  while (length--) {
    crc ^= (uint16_t)(*data++) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                           : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

static bool decodeTagRemotePacket(const uint8_t* data, int len, TagRemotePacketV4* decoded) {
  if (!data || !decoded || len != (int)sizeof(*decoded)) return false;
  memcpy(decoded, data, sizeof(*decoded));
  if (decoded->magic != 0x455A5254UL || decoded->version != 4 ||
      (decoded->valid_mask & ~0x07U) || (decoded->diagnostic_mask & ~0x07U) ||
      (decoded->diagnostic_mask & ~decoded->valid_mask) ||
      (decoded->key_state & ~0x3FU) || decoded->distance_cm[3] != 0) {
    return false;
  }
  const uint16_t expected = decoded->crc16;
  decoded->crc16 = 0;
  return tagRemoteCrc16(reinterpret_cast<const uint8_t*>(decoded), sizeof(*decoded)) == expected;
}

static bool isUsableUnicastMac(const uint8_t* mac) {
  if (!mac || (mac[0] & 1U)) return false;
  uint8_t combined = 0;
  for (size_t i = 0; i < 6; ++i) combined |= mac[i];
  return combined != 0;
}

RemoteESPNow* pEspNow = nullptr;

// 정적 인스턴스 포인터
RemoteESPNow* RemoteESPNow::instance = nullptr;

RemoteESPNow::RemoteESPNow() {
  initialized = false;
  receiverSet = false;
  sendCallback = nullptr;
  updateCallback = nullptr;
  receiveCallback = nullptr;
  sentCount = 0;
  successCount = 0;
  failCount = 0;
  lastRSSI = -128;      // 초기값: 신호 없음
  lastTxRSSI = -128;    // 초기값: 신호 없음
  batteryLevel = 100;
  lastUpdateTime = 0;

  // 싱글톤 인스턴스 설정
  instance = this;

  // 수신기 MAC 초기화 (브로드캠스트)
  for (int i = 0; i < 6; i++) {
    receiverMac[i] = 0xFF;
  }
  memset(&remocon_recv_status, 0, sizeof(REMOCON_STATUS));
}

bool RemoteESPNow::begin() {
  // WiFi를 Station 모드로 설정
  esp_wifi_set_mode(WIFI_MODE_STA);

  printf("=== ESP-NOW 초기화 ===\r\n");
  // uint64_t mac = ESP.getEfuseMac();
  // char macStr[18];
  // sprintf(macStr, "%02X:%02X:%02X:%02X:%02X:%02X", (uint8_t)(mac >> 40), (uint8_t)(mac >> 32),
  //         (uint8_t)(mac >> 24), (uint8_t)(mac >> 16), (uint8_t)(mac >> 8), (uint8_t)mac);

  // ESP-NOW 초기화
  if (esp_now_init() != ESP_OK) {
    printf("ESP-NOW 초기화 실패!\r\n");
    initialized = false;
    return false;
  }

  printf("ESP-NOW 초기화 성공\r\n");

  // Disable WiFi power save to improve ESP-NOW receive reliability
  esp_err_t psr = esp_wifi_set_ps(WIFI_PS_NONE);
  if (psr != ESP_OK) {
    printf("esp_wifi_set_ps(WIFI_PS_NONE) failed: %s\r\n", esp_err_to_name(psr));
  } else {
    printf("WiFi power-save disabled for ESP-NOW\r\n");
  }

  // 전송/수신 콜백 등록 (로그로 실패 여부 확인)
  esp_err_t rc_send = esp_now_register_send_cb(onDataSentStatic);
  esp_err_t rc_recv = esp_now_register_recv_cb(onDataRecvStatic);
  if (rc_send != ESP_OK) {
    printf("esp_now_register_send_cb failed: %s\r\n", esp_err_to_name(rc_send));
  }
  if (rc_recv != ESP_OK) {
    printf("esp_now_register_recv_cb failed: %s\r\n", esp_err_to_name(rc_recv));
  }

  initialized = true;

  return true;
}

// 모드에 따른 ESP-NOW 초기화 (송신부/수신부 구분)
bool RemoteESPNow::begin(YBCAR_MODE mode) {
  const char* modeStr = "";
  bool needEspNow = true;
  
  switch(mode) {
    case YBCAR_RF_REMOCON:
      modeStr = "무선 리모컨 (송신부)";
      needEspNow = true;
      break;
    case YBCAR_LINE_REMOCON:
      modeStr = "유선 리모컨 (수신부)";
      needEspNow = true;
      break;
    case YBCAR_SELECT:
      modeStr = "선택 모드";
      needEspNow = false;
      break;
    default:
      modeStr = "기타 모드";
      needEspNow = false;
      break;
  }
  
  printf("=== ESP-NOW 초기화: %s ===\r\n", modeStr);
  
  // SELECT 모드나 기타 모드에서는 ESP-NOW 초기화 스킵
  if (!needEspNow) {
    printf("이 모드에서는 ESP-NOW가 필요하지 않습니다. 초기화 스킵.\r\n");
    initialized = false;  // ESP-NOW는 초기화하지 않음
    return true;  // 에러는 아니므로 true 반환
  }

  // WiFi 초기화 (ESP-NOW는 WiFi 스택 필요)
  // WiFi가 초기화되지 않았으면 먼저 초기화
  if (WiFi.getMode() == WIFI_MODE_NULL) {
    printf("WiFi 초기화 중...\r\n");
    WiFi.mode(WIFI_STA);
    delay(100);  // WiFi 초기화 대기
  }
  
  // WiFi를 Station 모드로 설정
  esp_err_t err = esp_wifi_set_mode(WIFI_MODE_STA);
  if (err != ESP_OK) {
    printf("esp_wifi_set_mode 실패: %s\r\n", esp_err_to_name(err));
    initialized = false;
    return false;
  }

  if (mode == YBCAR_LINE_REMOCON) {
    err = esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
    if (err != ESP_OK) {
      printf("ESP-NOW channel 1 setup failed: %s\r\n", esp_err_to_name(err));
      initialized = false;
      return false;
    }
  }

  // ESP-NOW 초기화
  if (esp_now_init() != ESP_OK) {
    printf("ESP-NOW 초기화 실패!\r\n");
    initialized = false;
    return false;
  }

  printf("ESP-NOW 초기화 성공\r\n");

  // Disable WiFi power save to improve ESP-NOW receive reliability
  esp_err_t psr = esp_wifi_set_ps(WIFI_PS_NONE);
  if (psr != ESP_OK) {
    printf("esp_wifi_set_ps(WIFI_PS_NONE) failed: %s\r\n", esp_err_to_name(psr));
  } else {
    printf("WiFi power-save disabled for ESP-NOW\r\n");
  }

  // 전송/수신 콜백 등록
  esp_err_t rc_send = esp_now_register_send_cb(onDataSentStatic);
  esp_err_t rc_recv = esp_now_register_recv_cb(onDataRecvStatic);
  if (rc_send != ESP_OK) {
    printf("esp_now_register_send_cb failed: %s\r\n", esp_err_to_name(rc_send));
  }
  if (rc_recv != ESP_OK) {
    printf("esp_now_register_recv_cb failed: %s\r\n", esp_err_to_name(rc_recv));
  }

  // ✅ ESP-NOW 초기화 완료 플래그를 여기서 설정 (setReceiver() 호출 전에!)
  initialized = true;

  // 모드별 추가 설정
  if (mode == YBCAR_RF_REMOCON) {
    // 송신부: 먼저 브로드캐스트 피어 추가 (페어링용)
    uint8_t broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, broadcast, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    
    esp_err_t result = esp_now_add_peer(&peerInfo);
    if (result == ESP_OK || result == ESP_ERR_ESPNOW_EXIST) {
      printf("송신부: 브로드캐스트 피어 추가 완료 (페어링용)\r\n");
    } else {
      printf("송신부: 브로드캐스트 피어 추가 실패: %s\r\n", esp_err_to_name(result));
    }
    
    // ✅ 저장된 채널 정보 로드
    Preferences prefs;
    prefs.begin("ybcar", true);
    uint8_t saved_channel = prefs.getUChar("receiver_channel", 0);
    prefs.end();
    
    // ✅ 저장된 채널이 있으면 WiFi 채널 변경
    if (saved_channel > 0 && saved_channel <= 14) {
      printf("송신부: 저장된 수신기 채널(%d)로 변경 중...\r\n", saved_channel);
      
      // WiFi 채널 변경 (ESP32는 esp_wifi_set_channel 사용)
      esp_err_t ch_err = esp_wifi_set_channel(saved_channel, WIFI_SECOND_CHAN_NONE);
      if (ch_err == ESP_OK) {
        printf("✅ WiFi 채널 변경 완료: 채널 %d\r\n", saved_channel);
        delay(100);  // 채널 변경 안정화 대기
        
        // 변경 확인
        uint8_t current_ch = WiFi.channel();
        printf("✅ 현재 WiFi 채널: %d\r\n", current_ch);
      } else {
        printf("⚠️ WiFi 채널 변경 실패: %s\r\n", esp_err_to_name(ch_err));
      }
    } else {
      printf("송신부: 저장된 채널 정보 없음 (기본 채널 1 사용)\r\n");
    }
    
    // ✅ 글로벌 변수 networkReceiverAddress 확인 (main.cpp에서 이미 로드됨)
    // 브로드캐스트가 아닌 실제 MAC이 있으면 피어 설정
    bool hasValidPeer = false;
    for (int i = 0; i < 6; i++) {
      if (networkReceiverAddress[i] != 0xFF) {
        hasValidPeer = true;
        break;
      }
    }
    
    if (hasValidPeer) {
      printf("송신부: 저장된 수신기 MAC 사용 (from global var)\r\n");
      setReceiver(networkReceiverAddress);  // ✅ 이제 initialized=true 상태에서 호출됨
    } else {
      printf("송신부: 저장된 수신기 MAC 없음 (페어링 필요)\r\n");
    }
  }
   else if (mode == YBCAR_LINE_REMOCON) 
   {
    Preferences prefs;
    if (prefs.begin("remctrl", true)) {
      uint8_t storedMac[6] = {};
      if (prefs.getBytes("tag_mac", storedMac, sizeof(storedMac)) == sizeof(storedMac) &&
          isUsableUnicastMac(storedMac)) {
        portENTER_CRITICAL(&remoteInputMux);
        memcpy(tagRemoteMac, storedMac, sizeof(tagRemoteMac));
        tagRemoteRegistered = true;
        tagPairStatus = TAG_PAIR_REGISTERED;
        portEXIT_CRITICAL(&remoteInputMux);
        printf("EZRT remote registered: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
               storedMac[0], storedMac[1], storedMac[2], storedMac[3], storedMac[4],
               storedMac[5]);
      }
      prefs.end();
    }
    // 수신부: 브로드캐스트 주소로 피어 추가 (모든 송신기로부터 수신 가능)
    uint8_t broadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, broadcast, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;
    
    esp_err_t result = esp_now_add_peer(&peerInfo);
    if (result == ESP_OK || result == ESP_ERR_ESPNOW_EXIST) {
      printf("수신부: 브로드캐스트 피어 추가 완료\r\n");
    } else {
      printf("수신부: 브로드캐스트 피어 추가 실패: %s\r\n", esp_err_to_name(result));
    }

    uint8_t storedLegacyMac[6] = {};
    bool hasStoredLegacyMac = false;
    Preferences legacyPrefs;
    if (legacyPrefs.begin("remctrl", true)) {
      size_t length = legacyPrefs.getBytesLength("legacy_mac");
      if (length == sizeof(storedLegacyMac) &&
          legacyPrefs.getBytes("legacy_mac", storedLegacyMac, sizeof(storedLegacyMac)) == sizeof(storedLegacyMac) &&
          isUsableUnicastMac(storedLegacyMac)) {
        hasStoredLegacyMac = true;
      } else if (length != 0) {
        printf("Legacy remote MAC in NVS is invalid\r\n");
      }
      legacyPrefs.end();
    } else {
      printf("Legacy remote NVS open failed\r\n");
    }
    if (hasStoredLegacyMac && !setReceiver(storedLegacyMac)) {
      printf("Legacy remote restore failed\r\n");
    }
    
    // ✅ 수신부 초기화 상태 로그
    printf("수신부: receiverSet=%d (자동 페어링 대기 중)\r\n", receiverSet ? 1 : 0);
    printf("수신부: receiverMac=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
           receiverMac[0], receiverMac[1], receiverMac[2],
           receiverMac[3], receiverMac[4], receiverMac[5]);
  }

  return true;
}

bool RemoteESPNow::setReceiver(const uint8_t* macAddress) {
  if (!initialized) {
    printf("ESP-NOW가 초기화되지 않았습니다!\r\n");
    return false;
  }

  // 기존 피어가 있으면 제거
  if (receiverSet) {
    esp_now_del_peer(receiverMac);
  }

  if (!receiverSet || memcmp(receiverMac, macAddress, sizeof(receiverMac)) != 0) {
    portENTER_CRITICAL(&remoteInputMux);
    legacyConnectionSeen = false;
    portEXIT_CRITICAL(&remoteInputMux);
  }
  // MAC 주소 복사
  memcpy(receiverMac, macAddress, 6);

  // ✅ 현재 WiFi 채널 확인
  uint8_t current_channel = WiFi.channel();
  printf("setReceiver: 현재 WiFi 채널 = %d\r\n", current_channel);

  // 피어 정보 설정
  esp_now_peer_info_t peerInfo;
  memset(&peerInfo, 0, sizeof(peerInfo));
  memcpy(peerInfo.peer_addr, receiverMac, 6);
  
  // ✅ 채널 0 대신 현재 WiFi 채널 사용 (0 = 자동, 1~14 = 특정 채널)
  // 송신부(무선 리모컨)는 채널 1, 수신부(유선 리모컨)는 WiFi AP 채널 사용
  peerInfo.channel = current_channel;
  peerInfo.encrypt = false;

  // 피어 추가
  esp_err_t result = esp_now_add_peer(&peerInfo);
  if (result != ESP_OK && result != ESP_ERR_ESPNOW_EXIST) {
    printf("수신기 추가 실패: %s (채널=%d)\r\n", esp_err_to_name(result), current_channel);
    receiverSet = false;
    return false;
  }
  printf("✅ 수신기 설정 완료: MAC=%02X:%02X:%02X:%02X:%02X:%02X, 채널=%d\r\n", 
         receiverMac[0], receiverMac[1], receiverMac[2], receiverMac[3], receiverMac[4], receiverMac[5],
         current_channel);

  // ✅ YBCAR_RF_REMOCON 모드일 때만 페어링 정보를 Preferences에 저장
  if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
    Preferences prefs;
    prefs.begin("ybcar", false);
    prefs.putBytes("receiver_mac", receiverMac, sizeof(receiverMac));
    // ✅ 수신부의 채널 정보도 함께 저장
    prefs.putUChar("receiver_channel", current_channel);
    prefs.end();
    
    // ✅ 글로벌 변수에도 페어링 정보 저장
    memcpy(networkReceiverAddress, receiverMac, 6);
    
    printf("✅ 페어링 정보 저장 완료 (무선 리모컨 모드)\r\n");
    printf("   - MAC: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
           receiverMac[0], receiverMac[1], receiverMac[2],
           receiverMac[3], receiverMac[4], receiverMac[5]);
    printf("   - 채널: %d\r\n", current_channel);
  }

  receiverSet = true;
  if (gVehicleStatus.mode == YBCAR_LINE_REMOCON) {
    Preferences prefs;
    if (!prefs.begin("remctrl", false)) {
      printf("Legacy remote MAC save failed: NVS open failed\r\n");
    } else {
      if (prefs.putBytes("legacy_mac", receiverMac, sizeof(receiverMac)) != sizeof(receiverMac)) {
        printf("Legacy remote MAC save failed: NVS write failed\r\n");
      }
      prefs.end();
    }
  }
  return true;
}

bool RemoteESPNow::setReceiver(uint8_t mac0, uint8_t mac1, uint8_t mac2, uint8_t mac3, uint8_t mac4,  uint8_t mac5) 
{
  uint8_t mac[6] = {mac0, mac1, mac2, mac3, mac4, mac5};
  return setReceiver(mac);
}

bool RemoteESPNow::sendData(const RfButtonMessage* data) {
  if (!initialized) {
    printf("ESP-NOW가 초기화되지 않았습니다!\r\n");
    return false;
  }

  if (!data) {
    printf("RemoteESPNow::sendData called with null data\r\n");
    return false;
  }

  if (!receiverSet) {
    printf("수신기가 설정되지 않았습니다!\r\n");
    return false;
  }

  sentCount++;
  esp_err_t result = esp_now_send(receiverMac, (uint8_t*)data, sizeof(RfButtonMessage));

  if (result == ESP_OK) {
     //printf("버튼 %d 전송 요청 성공 (상태: %d)\r\n", data->buttonId, data->buttonState);
    return true;
  } else {
    //printf("버튼 %d 전송 요청 실패!\r\n", data->buttonId);
    failCount++;
    return false;
  }
}

bool RemoteESPNow::SendRFButton(uint8_t buttonState) {
  RfButtonMessage data;
  memset(&data, 0, sizeof(data));
  data.buttonId = (uint8_t)gVehicleStatus.vehicleStatus.vehicleAction;
  data.buttonState = buttonState;
  data.tx_rssi = getRSSI();
   unsigned long t = millis();
   //printf("SendButton @%lu ms: buttonId=%d, buttonState=%d, tx_rssi=%d, sentCount(before)=%u\r\n",
   //       t, data.buttonId, data.buttonState, data.tx_rssi, (unsigned)sentCount);
   bool ok = sendData(&data);
   //printf("SendButton result: %s\r\n", ok ? "OK" : "FAIL");
  // printf("SendButton  result:%s @%lu ms: buttonId=%d, buttonState=%d, tx_rssi=%d, sentCount(before)=%u\r\n",
   //       ok ? "OK" : "FAIL", t, data.buttonId, data.buttonState, data.tx_rssi, (unsigned)sentCount);
    return ok;
}
bool RemoteESPNow::sendVehicle() {
  if (!initialized) {
    printf("ESP-NOW가 초기화되지 않았습니다! (sendVehicle)\r\n");
    return false;
  }
  if (_paused) return false;
  if (!receiverSet) {
    return false;
  }
  RfButtonMessage lastButton;
  portENTER_CRITICAL(&remoteInputMux);
  lastButton = legacyLastButton;
  portEXIT_CRITICAL(&remoteInputMux);

  float speed = fabsf(gSpeedInfo.velocity);
  if (!isfinite(speed)) {
    printf("sendVehicle: invalid speed\r\n");
    return false;
  }
  if (speed > 255.0f) speed = 255.0f;
  LegacyTelemetry telemetry = {};
  VEHICLE_ACTION action = gVehicleStatus.vehicleStatus.vehicleAction;
  if (gCfg.flag_button_state.drawing_setup && action != ACTION_BISANG) {
    action = ACTION_STOP;
  }
  switch (action) {
    case ACTION_JENJIN:
    case ACTION_TURN_LEFT_FF:
    case ACTION_TURN_RIGHT_FF:
      telemetry.action = ACTION_JENJIN;
      break;
    case ACTION_HUJIN:
    case ACTION_TURN_LEFT_RR:
    case ACTION_TURN_RIGHT_RR:
      telemetry.action = ACTION_HUJIN;
      break;
    case ACTION_BISANG:
      telemetry.action = ACTION_BISANG;
      break;
    default:
      telemetry.action = ACTION_STOP;
      break;
  }
  telemetry.batteryVoltage = gMainBatteryInfo.v_now;
  telemetry.current = gVehicleStatus.vehicleStatus.main_current;
  telemetry.fetTemperature = gVehicleStatus.vehicleStatus.fet_temperature;
  telemetry.motorTemperature = 36;
  telemetry.speed = static_cast<int16_t>(speed + 0.5f);
  telemetry.buttonId = lastButton.buttonId;
  telemetry.buttonState = lastButton.buttonState;
  telemetry.buttonRssi = lastButton.tx_rssi;
  uint8_t msg[51];
  encodeLegacyTelemetry(telemetry, msg);
  sentCount++;
  esp_err_t result = esp_now_send(receiverMac, msg, sizeof(msg));

  if (result == ESP_ERR_ESPNOW_IF) {
    // Wi-Fi 재연결/OTA 중 인터페이스가 바뀌면 피어를 다시 등록한다.
    esp_now_del_peer(receiverMac);
    esp_now_peer_info_t peerInfo;
    memset(&peerInfo, 0, sizeof(peerInfo));
    memcpy(peerInfo.peer_addr, receiverMac, 6);
    peerInfo.channel = WiFi.channel();
    peerInfo.ifidx = WIFI_IF_STA;
    peerInfo.encrypt = false;
    if (esp_now_add_peer(&peerInfo) == ESP_OK) {
      result = esp_now_send(receiverMac, msg, sizeof(msg));
    }
  }

  if (result == ESP_OK) return true;
  else 
  {
    failCount++;
    static uint32_t lastFailLog = 0;
    if (millis() - lastFailLog > 2000) {
      lastFailLog = millis();
      Serial.printf("sendVehicle: esp_now_send failed: %s\r\n", esp_err_to_name(result));
    }
    //if (pLED) pLED->showError();
    return false;
  }
}

void RemoteESPNow::setSendCallback(SendCallback callback) { sendCallback = callback; }

String RemoteESPNow::getReceiverMacString() {
  if (!receiverSet)
    return String("");
  char buf[32];
  sprintf(buf, "%02X:%02X:%02X:%02X:%02X:%02X", receiverMac[0], receiverMac[1], receiverMac[2],
          receiverMac[3], receiverMac[4], receiverMac[5]);
  return String(buf);
}

bool RemoteESPNow::isInitialized() { return initialized; }

bool RemoteESPNow::hasReceiver() { return receiverSet; }

uint32_t RemoteESPNow::getSentCount() { return sentCount; }

uint32_t RemoteESPNow::getSuccessCount() { return successCount; }

uint32_t RemoteESPNow::getFailCount() { return failCount; }

uint32_t RemoteESPNow::getRecvDropCount() {
  // If espNowTask is running, query the task static counter; otherwise ask
  // EspNowTask class directly.
  return EspNowTask::getRecvDropCount();
}

void RemoteESPNow::resetStats() {
  sentCount = 0;
  successCount = 0;
  failCount = 0;
}

void RemoteESPNow::onDataSentStatic(const uint8_t* mac_addr, esp_now_send_status_t status) {
  if (instance) {
    instance->onDataSent(mac_addr, status);
  }
}

void RemoteESPNow::onDataSent(const uint8_t* mac_addr, esp_now_send_status_t status) {
  bool success = (status == ESP_NOW_SEND_SUCCESS);

  if (success) {
    successCount++;
    // printf("→ 전송 성공!\r\n");
    if (pLED) {
      pLED->showSuccess();
    }
  } else {
    failCount++;
    // printf("→ 전송 실패!\r\n");
    if (pLED) {
      pLED->showError();
    }
  }

  // 사용자 콜백 호출
  if (sendCallback) {
    sendCallback(success);
  }
}

void RemoteESPNow::setUpdateCallback(UpdateCallback callback) { updateCallback = callback; }

// RSSI 업데이트 메서드 (수신 시 호출됨)
void RemoteESPNow::setLastRxRSSI(int8_t rssi) {
  lastRSSI = rssi;
}

int8_t RemoteESPNow::getRSSI() {
  // 송신부(리모컨) 모드일 때만 통신 성공률 기반 추정 사용
  if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
    // int rssi = WiFi.RSSI();
    // if (rssi != 0) {
    //   lastRSSI = rssi;
    //   return rssi;
    // }
    
    // WiFi에 연결되지 않은 경우: 통신 성공률 기반 추정
    if (sentCount > 0) {
      uint32_t successRate = (successCount * 100) / sentCount;
      return successRate;
      // 통신 성공률에 따라 RSSI 추정
      // 참고: 실제 환경에서는 10m당 약 -10dBm 감소
      // 95% 이상: -40dBm (0~10m, 매우 좋음)
      // 90% 이상: -50dBm (10~20m, 좋음)
      // 80% 이상: -60dBm (20~30m, 보통)
      // 70% 이상: -70dBm (30~40m, 나쁨)
      // 70% 미만: -80dBm (40m+, 매우 나쁨)
      // if (successRate >= 95) return -40;
      // else if (successRate >= 90) return -50;
      // else if (successRate >= 80) return -60;
      // else if (successRate >= 70) return -70;
      // else return -80;
    }
    
    // 초기 상태: 기본값
    return 0;
  }
  
  // 수신부(차량/HUB)는 리모컨으로부터 받은 실제 RSSI를 에코백
  // EspNowTask::taskRunner에서 setLastRxRSSI()로 업데이트된 값 사용
  return lastRSSI;
}

// RSSI를 거리(미터)로 변환하는 헬퍼 함수
int8_t RemoteESPNow::getEstimatedDistance() {
  int8_t rssi = getRSSI();
  
  // RSSI 기반 거리 추정 (실험값)
  // -40dBm: 5m (매우 가까움)
  // -50dBm: 15m (좋음)
  // -60dBm: 25m (보통)
  // -70dBm: 35m (나쁨)
  // -80dBm: 50m (매우 나쁨)
  
  if (rssi >= -40) return 5;
  else if (rssi >= -50) return 15;
  else if (rssi >= -60) return 25;
  else if (rssi >= -70) return 35;
  else if (rssi >= -80) return 50;
  else return 99;  // 50m 이상 또는 신호 없음
}

uint8_t RemoteESPNow::getBatteryLevel() { return batteryLevel; }

void RemoteESPNow::update() {
  unsigned long updateStartMs = millis();
  if (_paused)
    return;  // skip while paused
  // 1초 주기로 업데이트
  unsigned long currentTime = millis();
  if (currentTime - lastUpdateTime >= 1000) {
    lastUpdateTime = currentTime;

    // RSSI 측정
    lastRSSI = getRSSI();
    // gVehicleStatus.remoconStatus.tx_rssi = lastRSSI;
    // gVehicleStatus.remoconStatus.batteryLevel = batteryLevel;

    // 배터리 레벨 측정 (ADC로 실제 전압 측정 필요)
    // 예제: GPIO 34를 사용한다고 가정 (3.3V = 4095, 2.8V = 3482)
    // int adcValue = analogRead(34);
    // batteryLevel = map(constrain(adcValue, 2800, 4095), 2800, 4095, 0, 100);

    // 현재는 시뮬레이션 데이터 사용 (서서히 감소)
    static uint8_t simulatedBattery = 100;
    if (currentTime % 60000 < 1000) {  // 1분마다 1% 감소
      if (simulatedBattery > 0)
        simulatedBattery--;
    }
    batteryLevel = simulatedBattery;

    // 업데이트 콜백 호출
    if (updateCallback) {
      updateCallback(batteryLevel, lastRSSI);
    }

    // Periodic WiFi status logging to diagnose missed receive windows
    static unsigned long lastWifiLogMs = 0;
    if (currentTime - lastWifiLogMs >= 5000) {
      lastWifiLogMs = currentTime;
      bool conn = WiFi.isConnected();
      int ch = WiFi.channel();
      int rssi = WiFi.RSSI();
      printf("[WIFI_STAT] connected=%d channel=%d rssi=%d @%lu ms\r\n", conn ? 1 : 0, ch, rssi, currentTime);
    }

    // 디버그 출력
    // printf("업데이트 - 배터리: %d%%, RSSI: %d dBm\r\n", batteryLevel, lastRSSI);
  }

  // Log update time if excessive
  unsigned long updateEndMs = millis();
  if (updateEndMs - updateStartMs > 100) {
    // printf("[TIMING] RemoteESPNow::update took %lu ms\r\n", updateEndMs - updateStartMs);
  }

  // Pairing: broadcast periodically while active
  portENTER_CRITICAL(&remoteInputMux);
  if (tagPairingActive && millis() - tagPairStartedMs >= tagPairTimeoutMs) {
    tagPairingActive = false;
    tagPairStatus = TAG_PAIR_TIMEOUT;
  }
  portEXIT_CRITICAL(&remoteInputMux);

  if (pairingActive) {
    unsigned long now = millis();
    if (now - lastPairBroadcastMs >= 1000) {
      lastPairBroadcastMs = now;
      uint8_t req[1] = {PAIR_REQ};
      pLED->blinkRed(10);  // indicate pairing broadcast)
      esp_err_t r = esp_now_send((uint8_t*)BROADCAST_MAC, req, sizeof(req));
      if (r == ESP_OK) {
        printf("Pairing: broadcast request sent\r\n");
      } else {
        printf("Pairing: broadcast request failed: %s\r\n", esp_err_to_name(r));
      }
    }

    // Update countdown display (update once per second when sec changes)
    unsigned long rem = getPairingRemainingMs();
    int sec = rem ? (int)((rem + 999) / 1000) : 0;
    if (sec != lastPairingSecShown) {
      lastPairingSecShown = sec;
      // centralized UI drawing is handled by TaskManager to avoid duplicate/overlapping text
      Serial.printf("Pairing countdown (remote): sec=%d rem=%lu\r\n", sec, rem);
    }

    // timeout
    if (millis() - pairingStartMs >= pairingTimeoutMs) {
      pairingActive = false;
      lastPairingSecShown = -1;
      printf("Pairing: timeout after %lu ms\r\n", (unsigned long)pairingTimeoutMs);
      if (pLCD) {
        // const char* fail = "페어링: 실패";
        // // clear fixed pairing area (16px height)
        // pLCD->fillRect(10, 250, 230, 16, BLACK);
        // pLCD->draw16String(10, 250, YELLOW, BLACK, fail, 1, 0);
      }
    }
  }
}

RemoteESPNow::~RemoteESPNow() {
  if (espNowTask) {
    // EspNowTask currently does not expose a stop API; clean up pointer for now
    delete espNowTask;
    espNowTask = nullptr;
  }
}
void RemoteESPNow::pause() {
  printf("RemoteESPNow: pause called\r\n");
  portENTER_CRITICAL(&remoteInputMux);
  _paused = true;
  legacyActive = false;
  legacyConnectionSeen = false;
  legacyAction = MKEY_STOP;
  legacyWaitForRelease = true;
  tagKeyState = 0;
  tagLastRxMs = 0;
  tagWaitForRelease = true;
  portEXIT_CRITICAL(&remoteInputMux);
  // stop pairing while paused
  pairingActive = false;
}

void RemoteESPNow::resume() {
  if (gVehicleStatus.mode == YBCAR_LINE_REMOCON && WiFi.channel() != 1) {
    printf("RemoteESPNow: cannot resume; WiFi must use channel 1 (current=%d)\r\n", WiFi.channel());
    return;
  }
  printf("RemoteESPNow: resume called\r\n");
  portENTER_CRITICAL(&remoteInputMux);
  _paused = false;
  portEXIT_CRITICAL(&remoteInputMux);
}

bool RemoteESPNow::isPaused() const { return _paused; }

void RemoteESPNow::updateLegacyRemoteInput(const uint8_t* mac, const RfButtonMessage& message) {
  updateLegacyRemoteInput(mac, message.buttonId, message.buttonState);
  if (!isUsableUnicastMac(mac) || message.buttonId > MKEY_BISANG || message.buttonState > 1 ||
      !receiverSet || memcmp(receiverMac, mac, sizeof(receiverMac)) != 0) return;
  portENTER_CRITICAL(&remoteInputMux);
  if (!_paused) legacyLastButton = message;
  portEXIT_CRITICAL(&remoteInputMux);
}

void RemoteESPNow::updateLegacyRemoteInput(const uint8_t* mac, uint8_t buttonId,
                                           uint8_t buttonState) {
  if (!isUsableUnicastMac(mac) || buttonId > MKEY_BISANG || buttonState > 1) return;
  if (receiverSet && memcmp(receiverMac, mac, sizeof(receiverMac)) != 0) return;
  portENTER_CRITICAL(&remoteInputMux);
  if (_paused) {
    portEXIT_CRITICAL(&remoteInputMux);
    return;
  }
  if (receiverSet) {
    legacyConnectionLastRxMs = millis();
    legacyConnectionSeen = true;
  }
  legacyLastButton.buttonId = buttonId;
  legacyLastButton.buttonState = buttonState;
  legacyLastButton.tx_rssi = 0;
  if (legacyWaitForRelease) {
    if (!buttonState) legacyWaitForRelease = false;
    portEXIT_CRITICAL(&remoteInputMux);
    return;
  }
  legacyLastRxMs = millis();
  legacyActive = buttonState != 0;
  legacyAction = legacyActive ? buttonId : MKEY_STOP;
  portEXIT_CRITICAL(&remoteInputMux);
}

bool RemoteESPNow::handleTagRemotePacket(const uint8_t* mac, const uint8_t* data, int len) {
  if (len != (int)sizeof(TagRemotePacketV4)) return false;

  TagRemotePacketV4 packet = {};
  if (!isUsableUnicastMac(mac) || !decodeTagRemotePacket(data, len, &packet)) return true;

  const bool localNeutral = !gVehicleStatus.button_status.ff && !gVehicleStatus.button_status.rr;
  bool newlyPaired = false;
  uint8_t previousTagMac[6] = {};
  bool previousTagRegistered = false;
  const uint32_t now = millis();
  portENTER_CRITICAL(&remoteInputMux);
  if (_paused) {
    portEXIT_CRITICAL(&remoteInputMux);
    return true;
  }
  if (tagPairingActive && localNeutral && gCfg.flag_button_state.drawing_setup &&
      !(legacyActive && now - legacyLastRxMs < LEGACY_REMOTE_TIMEOUT_MS) &&
      (packet.key_state & TAG_REMOTE_FOLLOW_BIT)) {
    memcpy(previousTagMac, tagRemoteMac, sizeof(previousTagMac));
    previousTagRegistered = tagRemoteRegistered;
    memcpy(tagRemoteMac, mac, sizeof(tagRemoteMac));
    tagRemoteRegistered = true;
    tagPairingActive = false;
    tagPairStatus = TAG_PAIR_REGISTERED;
    tagWaitForRelease = true;
    tagKeyState = 0;
    tagLastRxMs = now;
    tagSequenceValid = false;
    newlyPaired = true;
  } else if (tagRemoteRegistered && memcmp(tagRemoteMac, mac, sizeof(tagRemoteMac)) == 0) {
    if (!tagSequenceValid || packet.session_id != tagSessionId ||
        (int16_t)(packet.sequence - tagSequence) > 0) {
      tagSessionId = packet.session_id;
      tagSequence = packet.sequence;
      tagSequenceValid = true;
      tagLastRxMs = now;
      if (tagWaitForRelease) {
        if (packet.key_state == 0) tagWaitForRelease = false;
        tagKeyState = 0;
      } else {
        tagKeyState = packet.key_state;
      }
    }
  }
  portEXIT_CRITICAL(&remoteInputMux);

  if (newlyPaired) {
    Preferences prefs;
    if (!prefs.begin("remctrl", false)) {
      portENTER_CRITICAL(&remoteInputMux);
      memcpy(tagRemoteMac, previousTagMac, sizeof(tagRemoteMac));
      tagRemoteRegistered = previousTagRegistered;
      tagPairStatus = previousTagRegistered ? TAG_PAIR_REGISTERED : TAG_PAIR_TIMEOUT;
      tagWaitForRelease = false;
      portEXIT_CRITICAL(&remoteInputMux);
      Serial.println("EZRT remote registration failed: NVS open failed");
      return true;
    }
    const size_t written = prefs.putBytes("tag_mac", mac, 6);
    prefs.end();
    if (written != 6) {
      portENTER_CRITICAL(&remoteInputMux);
      memcpy(tagRemoteMac, previousTagMac, sizeof(tagRemoteMac));
      tagRemoteRegistered = previousTagRegistered;
      tagPairStatus = previousTagRegistered ? TAG_PAIR_REGISTERED : TAG_PAIR_TIMEOUT;
      tagWaitForRelease = false;
      portEXIT_CRITICAL(&remoteInputMux);
      Serial.println("EZRT remote registration failed: NVS write failed");
      return true;
    }
    Serial.printf("EZRT remote registered: %02X:%02X:%02X:%02X:%02X:%02X; release all keys to arm\r\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  }
  return true;
}

RemoteESPNow::RemoteControlSnapshot RemoteESPNow::getRemoteControlSnapshot() const {
  RemoteControlSnapshot snapshot;
  const uint32_t now = millis();
  const bool correctChannel = WiFi.channel() == 1;
  portENTER_CRITICAL(&remoteInputMux);
  snapshot.legacyAction = legacyAction;
  snapshot.legacyActive = !_paused && correctChannel && legacyActive &&
                          (now - legacyLastRxMs < LEGACY_REMOTE_TIMEOUT_MS);
  snapshot.legacyFresh = !_paused && correctChannel && legacyConnectionSeen &&
                         (now - legacyConnectionLastRxMs < LEGACY_CONNECTION_TIMEOUT_MS);
  snapshot.tagRegistered = tagRemoteRegistered;
  snapshot.tagFresh = !_paused && correctChannel && tagRemoteRegistered && tagLastRxMs != 0 &&
                      now - tagLastRxMs < TAG_REMOTE_TIMEOUT_MS;
  snapshot.tagKeys = snapshot.tagFresh ? tagKeyState : 0;
  portEXIT_CRITICAL(&remoteInputMux);
  return snapshot;
}

bool RemoteESPNow::startTagRemotePairing(uint32_t timeout_ms) {
  if (!initialized || _paused || WiFi.channel() != 1 || timeout_ms == 0 ||
      gVehicleStatus.mode != YBCAR_LINE_REMOCON ||
      !gCfg.flag_button_state.drawing_setup ||
      gVehicleStatus.button_status.ff || gVehicleStatus.button_status.rr) {
    return false;
  }
  portENTER_CRITICAL(&remoteInputMux);
  if (legacyActive && millis() - legacyLastRxMs < LEGACY_REMOTE_TIMEOUT_MS) {
    portEXIT_CRITICAL(&remoteInputMux);
    return false;
  }
  tagPairingActive = true;
  tagPairStatus = TAG_PAIR_WAITING;
  tagPairStartedMs = millis();
  tagPairTimeoutMs = timeout_ms;
  portEXIT_CRITICAL(&remoteInputMux);
  Serial.printf("EZRT remote registration listening for %lu ms; turn other tags off and press FOLLOW\r\n",
                (unsigned long)timeout_ms);
  return true;
}

RemoteESPNow::TagRemotePairStatus RemoteESPNow::getTagRemotePairStatus() const {
  TagRemotePairStatus status;
  portENTER_CRITICAL(&remoteInputMux);
  status = static_cast<TagRemotePairStatus>(tagPairStatus);
  portEXIT_CRITICAL(&remoteInputMux);
  return status;
}

bool RemoteESPNow::startPairing(uint32_t timeout_ms) {
  if (!initialized)
    return false;
  pairingActive = true;
  pairingStartMs = millis();
  pairingTimeoutMs = timeout_ms;
  lastPairBroadcastMs = 0;
  printf("Pairing: started for %lu ms\r\n", (unsigned long)timeout_ms);
  // Debug print current pairing state and remaining
  printf("Pairing debug immediately after start: active=%d remainingMs=%lu\r\n", pairingActive,
         (unsigned long)getPairingRemainingMs());
  return true;
}

unsigned long RemoteESPNow::getPairingRemainingMs() const {
  if (!pairingActive)
    return 0;
  unsigned long now = millis();
  unsigned long end = pairingStartMs + pairingTimeoutMs;
  if (now >= end)
    return 0;
  return end - now;
}

void RemoteESPNow::stopPairing() {
  pairingActive = false;
  printf("Pairing: stopped\r\n");
}

bool RemoteESPNow::initializeAndStart(const uint8_t* mac) {
  if (!begin()) {
    printf("RemoteESPNow: begin() failed\n");
    return false;
  }
  // If caller provided MAC use it, otherwise try persisted receiver
  if (mac) {
    if (!setReceiver(mac)) {
      printf("RemoteESPNow: setReceiver() failed\n");
      return false;
    }
  } else {
    // try load from prefs
    Preferences prefs;
    prefs.begin("ybcar", true);
    uint8_t stored[6];
    size_t r = prefs.getBytes("receiver_mac", stored, sizeof(stored));
    prefs.end();
    if (r == sizeof(stored)) {
      printf("RemoteESPNow: loaded persisted receiver from prefs\r\n");
      setReceiver(stored);
    }
  }

  return startTask();
}

bool RemoteESPNow::startTask() {
  if (espNowTask)
    return true;  // already started
  espNowTask = new EspNowTask();
  if (!espNowTask)   return false;
  espNowTask->begin(this);
  if (!espNowTask->start()) {
    printf("RemoteESPNow: espNowTask start failed\n");
    delete espNowTask;
    espNowTask = nullptr;
    return false;
  }
  printf("RemoteESPNow: espNowTask started\n");
  return true;
}

void RemoteESPNow::stopTask() {
  // No stop API available on EspNowTask; implement if needed in the future
}

void RemoteESPNow::setReceiveCallback(ReceiveCallback callback) { receiveCallback = callback; }

void RemoteESPNow::onDataRecvStatic(const uint8_t* mac, const uint8_t* data, int len) {
  static uint32_t recvCallbackCount = 0;
  recvCallbackCount++;
  if (!instance) {
    printf("onDataRecvStatic: instance == nullptr (callback ignored)\r\n");
    return;
  }
  // Brief log every 10 packets to confirm callback is working
  if (recvCallbackCount % 10 == 0) {
    //printf("[ESP-NOW] onDataRecvStatic #%u len=%d\r\n", recvCallbackCount, len);
  }
  instance->onDataRecv(mac, data, len);
}

void RemoteESPNow::onDataRecvVehicle(const uint8_t* mac, const uint8_t* data, int len) {
  printf("#@#(xxxxxx) Vehicle data received (%d bytes) from: %02X:%02X:%02X:%02X:%02X:%02X\r\n", len, mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  gVehicleStatus.vehicleStatus.batteryInfo.v_now = ((vehicle_message*)data)->msg_vehicleStatus.batteryInfo.v_now;
  gVehicleStatus.vehicleStatus.velocity = ((vehicle_message*)data)->msg_vehicleStatus.velocity;
  gVehicleStatus.vehicleStatus.vehicleAction = ((vehicle_message*)data)->msg_vehicleStatus.vehicleAction;
  gVehicleStatus.vehicleStatus.motor_temperature = ((vehicle_message*)data)->msg_vehicleStatus.motor_temperature;
  gVehicleStatus.vehicleStatus.fet_temperature =   ((vehicle_message*)data)->msg_vehicleStatus.fet_temperature;
  gVehicleStatus.vehicleStatus.main_current =  ((vehicle_message*)data)->msg_vehicleStatus.main_current;
}

void RemoteESPNow::onDataRecv(const uint8_t* mac, const uint8_t* data, int len) {
  if (!receiveCallback) {
    unsigned long t = millis();
    printf("onDataRecv: receiveCallback == nullptr (ignoring) len=%d @%lu ms\r\n", len, t);
    return;
  }
  // Forward to registered receiver
  receiveCallback(mac, data, len);
}
