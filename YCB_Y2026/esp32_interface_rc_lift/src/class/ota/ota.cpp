// clang-format off
#include "ota.h"

#include <Arduino.h>
#include <Update.h>

#include "../espCan/espCan.h"
#include "../espnow/RemoteESPNow.h"
#include "../lcd/smLCD.h"
#include "../taskManager/TaskManager.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

// External global for OTA status
extern volatile bool otaInProgress;

OTAManager::OTAManager()
    : pLCD_(nullptr),
      pTaskManager_(nullptr),
      pEspNow_(nullptr),
      pCAN_(nullptr),
      otaInProgress_(false),
      initialized_(false),
      wifi_enabled_(false),
      espnow_channel_(1) {}

OTAManager::~OTAManager() {
  // Cleanup WiFi if enabled
  if (wifi_enabled_) {
    disableWiFi();
  }
}

void OTAManager::begin(const char* hostname, smLCD* lcd, TaskManager* taskManager,
                       RemoteESPNow* espNow, espCan* can,
                       const char* ssid, const char* password, const char* static_ip) {
  if (initialized_) {
    Serial.println("OTA: already initialized, skipping");
    return;
  }

  // Store peripheral pointers
  pLCD_ = lcd;
  pTaskManager_ = taskManager;
  pEspNow_ = espNow;
  pCAN_ = can;
  
  // Store WiFi credentials
  if (ssid && password) {
    wifi_ssid_ = String(ssid);
    wifi_password_ = String(password);
    Serial.printf("OTA: WiFi credentials stored (SSID: %s, PW length: %u)\r\n",
                  ssid, static_cast<unsigned>(wifi_password_.length()));
    if (wifi_password_.isEmpty()) {
      Serial.println("⚠️ OTA: Empty WiFi password. Protected AP will fail with AUTH_EXPIRE.");
    }
  }  if (static_ip && strlen(static_ip) > 0) {
    wifi_static_ip_ = String(static_ip);
    Serial.printf("OTA: Static IP configured: %s\r\n", static_ip);
  }
  // ✅ ESP-NOW 채널 백업
#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    espnow_channel_ = WiFi.channel();
    Serial.printf("OTA: ESP-NOW 채널 백업: %d\r\n", espnow_channel_);
  }
#endif

  // Register OTA callbacks
  ArduinoOTA.onStart([this]() { this->onStart(); });
  ArduinoOTA.onEnd([this]() { this->onEnd(); });
  ArduinoOTA.onError([this](ota_error_t error) { this->onError(error); });
  ArduinoOTA.onProgress(
      [this](unsigned int progress, unsigned int total) { this->onProgress(progress, total); });

  // Set hostname
  ArduinoOTA.setHostname(hostname);
  
  // ✅ WiFi 연결 없이 초기화만 (필요 시 enableWiFi() 호출)
  initialized_ = true;
  wifi_enabled_ = false;

  Serial.printf("OTA: initialized with hostname '%s' (WiFi: OFF)\r\n", hostname);
  Serial.println("ℹ️ OTA 사용 방법: enableWiFi() 호출 → OTA 업데이트 → disableWiFi() 호출");
}

void OTAManager::handle() {
  if (!initialized_) return;

  // WiFi/OTA service가 아직 올라오지 않았으면 주기적으로 재시도한다.
  // 초기 연결 실패 후 서버가 뜨지 않아 espota가 "No response"로 끝나는 상황 방지.
  if (!wifi_enabled_ && !wifi_ssid_.isEmpty()) {
    unsigned long now = millis();
    if (last_wifi_retry_ms_ == 0 || (now - last_wifi_retry_ms_) >= 5000UL) {
      last_wifi_retry_ms_ = now;
      Serial.println("OTA: WiFi not ready, retrying enableWiFi()...");
      enableWiFi();
    }
    return;
  }

  // If the dedicated FreeRTOS task (Core 0) is running, it already calls
  // ArduinoOTA.handle() — do NOT call it again from loop() (Core 1).
  // Concurrent calls from two cores cause socket/flash corruption → upload fails.
  if (ota_task_handle_ == nullptr) {
    ArduinoOTA.handle();
  }
}

void OTAManager::onStart() {
  if (pLCD_) {
    pLCD_->backlightOff();
  }

  Serial.println("OTA Start");
  last_progress_percent_ = -1;
  otaInProgress_ = true;
  otaInProgress = true;  // Set global flag
  Serial.printf("FreeHeap at OTA start: %u\r\n", ESP.getFreeHeap());

  printPartitionInfo();

  // Pause heavy tasks
  pauseTasks();

  Serial.println("OTA probe done; proceeding with ArduinoOTA-managed update.");
}

void OTAManager::onEnd() {
  Serial.println("\nOTA End");
  otaInProgress_ = false;
  otaInProgress = false;  // Clear global flag
  Serial.printf("FreeHeap at OTA end: %u\r\n", ESP.getFreeHeap());

  if (pLCD_) {
    pLCD_->backlightOn();
  }

  // Resume tasks
  resumeTasks();
}

void OTAManager::onError(ota_error_t error) {
  Serial.printf("OTA Error[%u]: ", error);
  if (error == OTA_AUTH_ERROR)
    Serial.println("Auth Failed");
  else if (error == OTA_BEGIN_ERROR)
    Serial.println("Begin Failed");
  else if (error == OTA_CONNECT_ERROR)
    Serial.println("Connect Failed");
  else if (error == OTA_RECEIVE_ERROR)
    Serial.println("Receive Failed");
  else if (error == OTA_END_ERROR)
    Serial.println("End Failed");

  otaInProgress_ = false;
  otaInProgress = false;  // Clear global flag
  Serial.printf("FreeHeap on error: %u\r\n", ESP.getFreeHeap());

  if (Update.isRunning()) {
    Serial.println("Update running during error - aborting internal update");
    Update.abort();
  }

  if (pLCD_) {
    pLCD_->backlightOn();
  }

  // Resume tasks after error
  resumeTasks();
}

void OTAManager::onProgress(unsigned int progress, unsigned int total) {
  if (total == 0) return;
  unsigned int percent = static_cast<unsigned int>((static_cast<uint64_t>(progress) * 100U) / total);
  if (percent > 100) percent = 100;
  if (last_progress_percent_ < 0 ||
      percent >= static_cast<unsigned int>(last_progress_percent_ + 5) ||
      (percent == 100 && last_progress_percent_ != 100)) {
    last_progress_percent_ = static_cast<int>(percent);
    Serial.printf("OTA Progress: %u%% FreeHeap=%u\r\n", percent, ESP.getFreeHeap());
  }
}

void OTAManager::pauseTasks() {
  if (pTaskManager_) {
    pTaskManager_->pause();
  }
#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    pEspNow_->pause();
  }
#endif
  if (pCAN_) {
    pCAN_->pause();
  }
}

void OTAManager::resumeTasks() {
  if (pTaskManager_) {
    pTaskManager_->resume();
  }
#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    pEspNow_->resume();
  }
#endif
  if (pCAN_) {
    pCAN_->resume();
  }
}

void OTAManager::printPartitionInfo() {
  const esp_partition_t* running = esp_ota_get_running_partition();
  const esp_partition_t* update = esp_ota_get_next_update_partition(NULL);

  if (running) {
    Serial.printf("Running partition: type=%d subtype=%d offset=0x%08x size=0x%08x\r\n",
                  running->type, running->subtype, running->address, running->size);
  }
  if (update) {
    Serial.printf("Update partition: type=%d subtype=%d offset=0x%08x size=0x%08x\r\n",
                  update->type, update->subtype, update->address, update->size);
  }
}

bool OTAManager::enableWiFi() {
  if (wifi_enabled_) {
    Serial.println("OTA: WiFi already enabled");
    return true;
  }
  
  if (wifi_ssid_.isEmpty()) {
    Serial.println("❌ OTA: WiFi SSID not set");
    return false;
  }
  
  Serial.println("🔌 OTA: Enabling WiFi for OTA...");
  if (wifi_password_.isEmpty()) {
    Serial.println("⚠️ OTA: Trying open-network connect (no password).");
  }

#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    Serial.println("OTA: Pausing ESP-NOW during WiFi scan and connection");
    pEspNow_->pause();
  }
#endif

  // 동일 SSID AP가 여러 개인 경우 가장 강한 AP(BSSID/채널)로 고정 연결
  int targetChannel = 0;
  uint8_t targetBssid[6] = {0, 0, 0, 0, 0, 0};
  bool hasTargetBssid = false;
  int bestRssi = -1000;

  int16_t found = WiFi.scanNetworks(false, true);
  if (found > 0) {
    Serial.printf("OTA: Scan found %d AP(s)\r\n", found);
    for (int16_t i = 0; i < found; ++i) {
      String ssid = WiFi.SSID(i);
      if (ssid != wifi_ssid_) {
        continue;
      }

      const int rssi = WiFi.RSSI(i);
      const int channel = WiFi.channel(i);
      Serial.printf("   └─ Match SSID '%s': RSSI=%d ch=%d BSSID=%s\r\n",
                    ssid.c_str(), rssi, channel, WiFi.BSSIDstr(i).c_str());

      if (rssi > bestRssi) {
        bestRssi = rssi;
        targetChannel = channel;
        const uint8_t* bssid = WiFi.BSSID(i);
        if (bssid != nullptr) {
          for (int j = 0; j < 6; ++j) {
            targetBssid[j] = bssid[j];
          }
          hasTargetBssid = true;
        }
      }
    }
  }

  if (hasTargetBssid) {
    Serial.printf("OTA: Selected AP channel=%d BSSID=%02X:%02X:%02X:%02X:%02X:%02X\r\n",
                  targetChannel,
                  targetBssid[0], targetBssid[1], targetBssid[2],
                  targetBssid[3], targetBssid[4], targetBssid[5]);
  } else {
    Serial.println("OTA: No matching SSID in scan, using default WiFi.begin()");
  }

  // ✅ 2. WiFi 연결 (짧은 타임아웃 다회 재시도)
  // 단일 2초 시도는 AP 응답 지연 시 OTA 서버가 뜨지 않아 "No response"가 빈번함.
  const uint8_t kMaxConnectTries = 5;        // 총 최대 약 10초
  const unsigned long kTryTimeoutMs = 2000;  // 요청: 1~2초
  bool connected = false;

  WiFi.mode(WIFI_STA);

  // 고정 IP가 설정된 경우 WiFi.begin() 전에 WiFi.config() 호출
  if (!wifi_static_ip_.isEmpty()) {
    IPAddress local_ip, gateway, subnet;
    local_ip.fromString(wifi_static_ip_);
    gateway.fromString(WIFI_GATEWAY);
    subnet.fromString("255.255.255.0");
    WiFi.config(local_ip, gateway, subnet);
    Serial.printf("OTA: Static IP set: %s\r\n", wifi_static_ip_.c_str());
  }

  for (uint8_t attempt = 1; attempt <= kMaxConnectTries; ++attempt) {
    Serial.printf("   └─ Connecting to WiFi: %s (try %u/%u)\r\n",
                  wifi_ssid_.c_str(), attempt, kMaxConnectTries);

    WiFi.disconnect(false);
    delay(80);

    if (hasTargetBssid && targetChannel > 0) {
      const char* passphrase = wifi_password_.isEmpty() ? nullptr : wifi_password_.c_str();
      WiFi.begin(wifi_ssid_.c_str(), passphrase, targetChannel, targetBssid, true);
    } else {
      if (wifi_password_.isEmpty()) {
        WiFi.begin(wifi_ssid_.c_str());
      } else {
        WiFi.begin(wifi_ssid_.c_str(), wifi_password_.c_str());
      }
    }

    unsigned long wifi_start = millis();
    while (WiFi.status() != WL_CONNECTED) {
      if (millis() - wifi_start > kTryTimeoutMs) {
        break;
      }
      delay(100);
      Serial.print(".");
    }

    if (WiFi.status() == WL_CONNECTED) {
      connected = true;
      break;
    }
    Serial.println("  retry");
  }

  if (!connected) {
    Serial.println("❌ OTA: WiFi connection timeout");

    // ESP-NOW 재개
#ifndef OTA_WIFI_ONLY
    if (pEspNow_) {
      WiFi.disconnect(false);
      esp_err_t channelResult = esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
      if (channelResult == ESP_OK) {
        pEspNow_->resume();
      } else {
        Serial.printf("OTA: cannot restore ESP-NOW channel 1: %s\r\n",
                      esp_err_to_name(channelResult));
      }
    }
#endif
    return false;
  }
  
  Serial.println();
  Serial.printf("✅ OTA: WiFi connected (IP: %s)\r\n", WiFi.localIP().toString().c_str());
#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    if (WiFi.channel() == 1) {
      pEspNow_->resume();
    } else {
      Serial.printf("OTA: ESP-NOW remains paused; AP channel must be 1 (current=%d)\r\n",
                    WiFi.channel());
    }
  }
#endif
  
  // ✅ 3. OTA 서비스 시작
  ArduinoOTA.begin();
  Serial.println("✅ OTA: Service started");

  // ✅ 4. 전용 FreeRTOS 태스크 시작 — ArduinoOTA.handle()을 10ms마다 폴링
  //    Core 0: 네트워크 스택과 같은 코어, 우선순위 2로 반응성 확보
  if (ota_task_handle_ == nullptr) {
    xTaskCreatePinnedToCore(
      OTAManager::otaTask_,   // 태스크 함수
      "ota_handle",           // 태스크 이름
      4096,                   // 스택
      this,                   // 파라미터
      2,                      // 우선순위 (loop = 1)
      &ota_task_handle_,
      0                       // Core 0 (네트워크 코어)
    );
    Serial.println("✅ OTA: FreeRTOS handle task started (Core 0, Pri 2)");
  }

  wifi_enabled_ = true;
  last_wifi_retry_ms_ = 0;
  return true;
}

void OTAManager::disableWiFi() {
  if (!wifi_enabled_) {
    Serial.println("OTA: WiFi already disabled");
    return;
  }

  // FreeRTOS OTA 태스크 종료
  if (ota_task_handle_ != nullptr) {
    vTaskDelete(ota_task_handle_);
    ota_task_handle_ = nullptr;
    Serial.println("   └─ OTA handle task deleted");
  }
  
  Serial.println("🔌 OTA: Disabling WiFi...");
  
  // ✅ 1. OTA 서비스 중단
  ArduinoOTA.end();
  Serial.println("   └─ OTA service stopped");
  
  // ✅ 2. WiFi 연결 해제
  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
  Serial.println("   └─ WiFi disconnected");
  
  delay(100);  // WiFi 종료 안정화 대기

  // ✅ 3. ESP-NOW 재활성화 (원래 채널로 복원)
#ifndef OTA_WIFI_ONLY
  if (pEspNow_) {
    Serial.printf("   └─ Restoring ESP-NOW channel: %d\r\n", espnow_channel_);
    
    // WiFi를 STA 모드로 설정 (ESP-NOW 필요)
    WiFi.mode(WIFI_STA);
    
    // 원래 채널로 복원
    esp_err_t ch_err = esp_wifi_set_channel(espnow_channel_, WIFI_SECOND_CHAN_NONE);
    if (ch_err == ESP_OK) {
      Serial.printf("   └─ ✅ ESP-NOW channel restored: %d\r\n", espnow_channel_);
    } else {
      Serial.printf("   └─ ❌ ESP-NOW channel restore failed: %s\r\n", esp_err_to_name(ch_err));
    }
    
    // ESP-NOW 재개
    pEspNow_->resume();
    Serial.println("   └─ ESP-NOW resumed");
  }
#endif
  
  wifi_enabled_ = false;
  Serial.println("✅ OTA: WiFi disabled, ESP-NOW restored");
}

// FreeRTOS OTA 핸들러 태스크 — ArduinoOTA.handle()을 10ms마다 폴링
void OTAManager::otaTask_(void* pv) {
  OTAManager* self = static_cast<OTAManager*>(pv);
  for (;;) {
    ArduinoOTA.handle();
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
