/*
 * ESP32 WROOM 리모컨 송신기
 *
 * 기능:
 * - 5버튼 입력 지원 (12512WS-08: SELECT, UP, DOWN, LEFT, RIGHT)
 * - ESP-NOW 무선 통신
 * - CAN 통신 (차량 설정)
 * - TFT LCD 디스플레이
 * - 설정 모드: SELECT + LEFT + RIGHT 동시 누름 (1초)
 */
// clang-format off
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "./inc/extern.h"
#include "class/lcd/menu_setting/menu_setting.h"   // ← gMenuSetting.loadSettings()

// 수신기 MAC 주소 (실제 수신기의 MAC 주소로 변경 필요)
uint8_t myAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t networkReceiverAddress[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
int8_t rxRSSI = -128;  // 초기값: 수신 없음
int8_t txRSSI = 0;
CAR_STATUS gVehicleStatus;
KEY_ACTION gKeyAction;
MAIN_BATTERY_INFO gMainBatteryInfo;
IO_SIGNAL gIoSignal;
SPEED_INFO gSpeedInfo;
BIT_SYSTEM_FLAG gSystemFlag;
SENSOR_DATA gSensorData;       // 센서 통합 데이터 (IMU·장애물 등, 추가 시 typedef.h SENSOR_DATA에 필드 추가)
// ✅ 주행 제어 파라미터 (기본값은 setup()에서 초기화)
DriveConfig_t gCfg;

// Definitions for extern globals declared in src/inc/extern.h
RemoteLED* pLED = nullptr;
OTAManager* pOTA = nullptr;
MPU6050* pMPU6050 = nullptr;
#ifdef OTA_WIFI_ONLY
RemoteESPNow* pEspNow = nullptr;
#endif
// pObstacle는 obstacle.cpp에 정의되어 있음 (extern 선언만 사용)
volatile bool otaInProgress = false;
bool gDisableUiOnRecv = false;

// NOTE: Update handling moved into TaskManager (TaskManager::onStatusUpdate)
void _getEfuseMac() {
  uint64_t mac = ESP.getEfuseMac();
    myAddress[5] = (uint8_t)(mac >> 40);
    myAddress[4] = (uint8_t)(mac >> 32);      
    myAddress[3] = (uint8_t)(mac >> 24);
    myAddress[2] = (uint8_t)(mac >> 16);
    myAddress[1] = (uint8_t)(mac >> 8);
    myAddress[0] = (uint8_t)mac; 
   printf("MY_MAC[%02X]:[%02X]:[%02X]:[%02X]:[%02X]:[%02X]\r\n", myAddress[0], myAddress[1], myAddress[2], myAddress[3], myAddress[4], myAddress[5]);
}

// Connect to WiFi and update LCD if available. Returns true if connected.
static bool connectToWiFi(const char* ssid, const char* password,
                          unsigned long timeout_ms = 5000) {
  Serial.printf("WiFi connecting to: %s\n", ssid);
  WiFi.begin(ssid, password);
  unsigned long wifi_start = millis();
  
  while (WiFi.status() != WL_CONNECTED) {
    unsigned long elapsed = millis() - wifi_start;
    if (elapsed > timeout_ms) {
      Serial.printf("\nWiFi connect timeout after %lu ms\n", elapsed);
      WiFi.disconnect(true);  // 연결 시도 중단
      return false;
    }
    delay(100);
    if ((elapsed / 500) % 2 == 0) {  // 0.5초마다 점 하나
      Serial.print(".");
    }
  }
  
  Serial.println("\nWiFi connected");
  IPAddress ip = WiFi.localIP();
  Serial.printf("IP: %s\r\n", ip.toString().c_str());
  return true;
}

// Load persisted vehicle mode from Preferences and set initial vehicle action.
static YBCAR_MODE loadPersistedMode() {
  Preferences prefs;
  prefs.begin("ybcar", false);  // 쓰기 모드로 열기
  
  YBCAR_MODE _mode = YBCAR_SELECT;
  bool needSave = false;
  
  // 모드가 저장되어 있는지 확인
  if (prefs.isKey("mode")) {
    // 저장된 모드 로드
    uint8_t stored = prefs.getUChar("mode", (uint8_t)YBCAR_SELECT);
    
    // 유효한 모드인지 검증 (0~4 범위)
    if (stored <= YBCAR_RF_REMOCON) {
      _mode = (YBCAR_MODE)stored;
      Serial.printf("✅ Loaded persisted mode: %d\r\n", (int)_mode);
    } else {
      // 잘못된 값 → SELECT 모드로 저장
      _mode = YBCAR_SELECT;
      needSave = true;
      Serial.printf("⚠️ Invalid mode value (%d), resetting to SELECT mode\r\n", stored);
    }
  } else {
    // 메모리 비어있음 → SELECT 모드로 저장
    _mode = YBCAR_SELECT;
    needSave = true;
    Serial.printf("⚠️ No mode saved, defaulting to SELECT mode: %d\r\n", (int)_mode);
  }
  
  // SELECT 모드로 저장이 필요한 경우
  if (needSave) {
    prefs.putUChar("mode", (uint8_t)_mode);
    Serial.printf("💾 Mode saved to Preferences: %d\r\n", (int)_mode);
  }
  
  // ✅ 무선 리모컨 모드인 경우 페어링 정보도 로드하여 글로벌 변수에 저장
  if (_mode == YBCAR_RF_REMOCON) {
    uint8_t stored[6];
    size_t r = prefs.getBytes("receiver_mac", stored, sizeof(stored));
    if (r == sizeof(stored)) {
      // 글로벌 변수에 페어링 정보 저장
      memcpy(networkReceiverAddress, stored, 6);
      Serial.printf("✅ Pairing info loaded: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                    networkReceiverAddress[0], networkReceiverAddress[1], 
                    networkReceiverAddress[2], networkReceiverAddress[3],
                    networkReceiverAddress[4], networkReceiverAddress[5]);
    } else {
      Serial.printf("⚠️ No pairing info saved - pairing required\r\n");
      // 브로드캐스트 MAC으로 초기화
      memset(networkReceiverAddress, 0xFF, 6);
    }
  }
  
  prefs.end();
  return _mode;
}

void setup() {
  // Add boot stabilization delay to prevent power-on instability
  delay(500);
  Serial.begin(115200);
  gVehicleStatus.button_status.u16 = 0;
  gVehicleStatus.button_status.emergency=1;
  gVehicleStatus.fnrDriveStandby = true;
  gIoSignal = {};  // 모든 멤버를 0으로 초기화
  esp_reset_reason_t rr = esp_reset_reason();
  const char* rrstr = "UNKNOWN";
  switch (rr) {
    case ESP_RST_UNKNOWN: rrstr = "UNKNOWN"; break;
    case ESP_RST_POWERON: rrstr = "POWERON_RESET"; break;
    case ESP_RST_EXT: rrstr = "EXTERNAL_RESET"; break;
    case ESP_RST_SW: rrstr = "SOFTWARE_RESET"; break;
    case ESP_RST_PANIC: rrstr = "PANIC_RESET"; break;
    case ESP_RST_INT_WDT: rrstr = "INT_WDT_RESET"; break;
    case ESP_RST_TASK_WDT: rrstr = "TASK_WDT_RESET"; break;
    case ESP_RST_WDT: rrstr = "WDT_RESET"; break;
    case ESP_RST_DEEPSLEEP: rrstr = "DEEPSLEEP_RESET"; break;
    case ESP_RST_BROWNOUT: rrstr = "BROWNOUT_RESET"; break;
    case ESP_RST_SDIO: rrstr = "SDIO_RESET"; break;
    default: rrstr = "OTHER"; break;
  }
  Serial.printf("Reset reason: %d (%s)\n", rr, rrstr);
  if (gDisableUiOnRecv) {
    Serial.println("Diagnostics: UI updates on receive are DISABLED (gDisableUiOnRecv=true)");
  }
  delay(2000);  // allow serial monitor to attach
  Serial.println("Startup delay done");
  _getEfuseMac();

   gMenuSetting.loadSettings();
  // 시스템 모드 로드 (메모리 비어있으면 YBCAR_SELECT)
  gVehicleStatus.mode = loadPersistedMode();

  //-------------------------------------------
  //asinterface Bd modes는 YBCAR_W_REMOCON로 고정
  gVehicleStatus.mode =YBCAR_LINE_REMOCON;
  //gVehicleStatus.mode = YBCAR_LINE_REMOCON;
  //gVehicleStatus.mode = YBCAR_W_REMOCON;
  //-------------------------------------------
  
  gVehicleStatus.vehicleStatus.vehicleAction = ACTION_STOP;
  gSystemFlag.bisang = false;  // 초기값: 비상 상태 아님

  // ── 누적 주행 시간 로드 (NVS "ybcar"/"driveSec") ─────────────
  {
    Preferences prefs;
    prefs.begin("ybcar", true);  // 읽기 전용
    gSpeedInfo.totalDriveTimeSec = prefs.getUInt("driveSec", 0);
    prefs.end();
    Serial.printf("💾 누적 주행시간 로드: %lu초 (%lu시간)\r\n", (unsigned long)gSpeedInfo.totalDriveTimeSec, (unsigned long)(gSpeedInfo.totalDriveTimeSec / 3600));
  }

   pLCD->begin();
  // printf("Initial vehicle mode: %d\r\n", (int)gVehicleStatus.mode);
  Serial.printf("\x1B[33mInitial vehicle mode: 0x%02d\x1B[0m\r\n", (int)gVehicleStatus.mode);

  // WiFi 연결은 OTA Manager가 담당
  uint8_t espnow_channel = 1;  // ESP-NOW 고정 채널 1
  bool espnowInitialized = false;

#ifndef OTA_WIFI_ONLY
  // ✅ ESP-NOW를 먼저 초기화 (채널 1 고정)
  pEspNow = new RemoteESPNow();

  // ESP-NOW 초기화 (모든 모드)
  espnowInitialized = pEspNow->begin(gVehicleStatus.mode);
  if (espnowInitialized && pEspNow->isInitialized()) {
    // WiFi 채널 확인
    espnow_channel = WiFi.channel();
    Serial.printf("✅ ESP-NOW 초기화 완료 - 고정 채널: %d\r\n", espnow_channel);
  } else {
    Serial.println("❌ ESP-NOW 초기화 실패 또는 스킵됨");
  }
#else
  Serial.println("OTA build: ESP-NOW excluded, WiFi-only mode enabled");
#endif
  
  // ✅ WiFi는 OTA 필요 시에만 연결 (평상시 OFF)
  // OTA Manager가 필요할 때 자동으로 WiFi 연결/해제
  if (gVehicleStatus.mode == YBCAR_LINE_REMOCON) {;
#ifndef OTA_WIFI_ONLY
    Serial.printf("✅ ESP-NOW 고정 채널(%d) 사용, WiFi는 비활성 상태\r\n", espnow_channel);
#else
    Serial.println("✅ OTA WiFi-only build: ESP-NOW disabled");
#endif
    
    // WiFi 설정 정보만 저장 (실제 연결은 안 함)
    #ifndef WIFI_SSID
    #define WIFI_SSID "DefaultSSID"
    #endif
    #ifndef WIFI_PASSWORD
    #define WIFI_PASSWORD "DefaultPassword"
    #endif
    
    // OTA 빌드는 OTAManager 초기화 직후 즉시 연결 시도
  #ifdef OTA_UPLOAD
    Serial.println("ℹ️ OTA build: OTAManager will connect WiFi immediately");
  #else
    Serial.println("ℹ️ WiFi 연결 스킵 - OTA Manager가 필요 시 자동 연결");
  #endif
    
  } else if (gVehicleStatus.mode == YBCAR_RF_REMOCON) {
    Serial.println("모드: 무선리모컨 - WiFi 연결 스킵 (ESP-NOW만 사용)");
  } else {
    Serial.println("모드: 기타 - WiFi 연결 스킵");
  }
  
  // Initialize Obstacle (PPM reader on GPIO35)
  if (pObstacle->begin(GPIO_NUM_35)) {
    printf("Obstacle: PPM reader initialized on GPIO35\r\n");
    // 백그라운드 태스크 시작 (Core 1, 우선순위 3)
    if (pObstacle->startTask()) {
      printf("Obstacle: ✅ Background task started\r\n");
    } else {
      printf("Obstacle: ❌ Failed to start background task\r\n");
    }
  } else {
    printf("Obstacle: PPM reader initialization failed\r\n");
  }

  // Initialize button independently (uses same I2C port but separate driver instance)
  pButton->begin(I2C_NUM_0, I2C_SDA, I2C_SCL, 100000, 0x21);
  pRelay->begin(pButton->getPca9555());

  // Initialize MPU6050 (I2C_NUM_0 must be installed by button->begin first)
  pMPU6050 = new MPU6050(0x68);  // I2C address 0x68
  if (pMPU6050->begin(I2C_NUM_0)) {  // Use existing I2C port
    if (pMPU6050->calibrate(500)) {  // 500 samples for faster calibration
      printf("MPU6050: Calibration complete!\r\n");
    } else {
      printf("MPU6050: Calibration failed\r\n");
    }
  } else {
    printf("MPU6050: Initialization failed\r\n");
  }

  // Initialize Buzzer (uses same PCA9555 driver)
  esp_err_t buzzer_init = pBuzzer->begin(pButton->getPca9555());
  if (buzzer_init != ESP_OK) {
    printf("Buzzer initialization failed: %d\r\n", buzzer_init);
  } else {
    printf("Buzzer initialized successfully\r\n");
  }
  gAlarmMan.init(pBuzzer);   // 경보 관리자 초기화

  // Initialize LED helper
  pLED = new RemoteLED();
  
  // ✅ ESP-NOW는 이미 초기화됨 (위에서 먼저 초기화했음)
  // ESP-NOW Task는 초기화가 성공한 경우에만 시작
#ifndef OTA_WIFI_ONLY
  if (espnowInitialized && pEspNow->isInitialized()) {
    if (!pEspNow->startTask()) {
      Serial.println("ESP-NOW Task 시작 실패");
    }
  } else {
    Serial.println("ESP-NOW Task 시작 스킵 (ESP-NOW 미초기화)");
  }
#else
  Serial.println("ESP-NOW Task skipped in OTA WiFi-only build");
#endif

  pCAN->begin(GPIO_NUM_17, GPIO_NUM_16);
  Serial.println("pCAN initialized (GPIO 17:TX, 16:RX)");
  
  // 배터리 정보 초기화 (설정 로드 후: gCfg.batt_voltage 기준)
  gMainBatteryInfo.full_runtime_h = 4.0f;   // 100%일 때 사용 가능 시간 (h)
  gMainBatteryInfo.temp_c         = 25.0f;  // 온도 보정용 (현재 미사용)
  pTaskManager->begin(pLCD, pLED, pButton, pEspNow, pCAN);
  pTaskManager->start();
  
  // OTA build에서는 차량 모드와 무관하게 OTA를 항상 활성화한다.
  // 기존 모드 조건 때문에 OTA 서비스가 뜨지 않아 espota가 "No response"로 오래 대기할 수 있다.
#ifdef OTA_UPLOAD
  const bool shouldInitOta = true;
#else
  const bool shouldInitOta = (gVehicleStatus.mode == YBCAR_LINE_REMOCON);
#endif
  if (shouldInitOta) {
    pOTA = new OTAManager();
    // ✅ WiFi 정보를 OTA Manager에 전달 (자동 연결/해제)
    pOTA->begin("esp32-ota", pLCD, pTaskManager, pEspNow, pCAN,
                WIFI_SSID, WIFI_PASSWORD, WIFI_STATIC_IP);
    Serial.println("✅ OTA Manager initialized (WiFi: immediate connect mode)");

    // 부팅 대기 없이 즉시 WiFi 켜기 → FreeRTOS 태스크에서 ArduinoOTA 상시 수신
    if (pOTA->enableWiFi()) {
      Serial.printf("✅ OTA: WiFi ready — IP: %s\r\n", WiFi.localIP().toString().c_str());
      Serial.println("ℹ️  OTA always available");
    } else {
      Serial.println("❌ OTA: WiFi connection failed");
    }
  } else {
    Serial.println("OTA Manager skipped (mode not compatible)");
    pOTA = nullptr;
  }
}

void loop() {
  // OTA 업데이트 처리 (WiFi 연결 시에만)
  if (pOTA) {
    pOTA->handle();
  }
  
  // 짧은 딜레이 (다른 태스크에게 CPU 양보)
  // 장애물 감지는 TaskManager의 100ms 주기에서 처리됨 (YBCAR_LINE_REMOCON 모드만)
  vTaskDelay(pdMS_TO_TICKS(10));
}