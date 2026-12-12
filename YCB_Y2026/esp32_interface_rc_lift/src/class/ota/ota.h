#pragma once

#include <ArduinoOTA.h>

// Forward declarations
class smLCD;
class TaskManager;
class RemoteESPNow;
class espCan;

/**
 * @brief OTA (Over-The-Air) Update Manager
 *
 * Handles OTA updates with proper pause/resume of system tasks
 * and diagnostic logging of partition information.
 */
class OTAManager {
 public:
  OTAManager();
  ~OTAManager();

  /**
   * @brief Initialize OTA manager and register callbacks
   * @param hostname Hostname for OTA device identification
   * @param lcd Pointer to LCD display (optional)
   * @param taskManager Pointer to TaskManager (optional)
   * @param espNow Pointer to ESP-NOW instance (optional)
   * @param can Pointer to CAN instance (optional)
   * @param rosBridge Pointer to RosBridge instance (optional)
   * @param ssid WiFi SSID (optional, for OTA-only WiFi)
   * @param password WiFi password (optional, for OTA-only WiFi)
   */
  void begin(const char* hostname = "esp32-ota", smLCD* lcd = nullptr,
             TaskManager* taskManager = nullptr, RemoteESPNow* espNow = nullptr,
             espCan* can = nullptr,
             const char* ssid = nullptr, const char* password = nullptr,
             const char* static_ip = nullptr);

  /**
   * @brief Handle OTA events (call in main loop)
   */
  void handle();

  /**
   * @brief Check if OTA update is in progress
   */
  bool isInProgress() const { return otaInProgress_; }
  
  /**
   * @brief Enable WiFi for OTA (connects to WiFi and starts OTA service)
   */
  bool enableWiFi();
  
  /**
   * @brief Disable WiFi after OTA (disconnects WiFi and restores ESP-NOW)
   */
  void disableWiFi();

 private:
  // Peripheral pointers
  smLCD* pLCD_;
  TaskManager* pTaskManager_;
  RemoteESPNow* pEspNow_;
  espCan* pCAN_;

  // State tracking
  volatile bool otaInProgress_;
  bool initialized_;
  bool wifi_enabled_;
  uint8_t espnow_channel_;  // ESP-NOW 채널 백업
  unsigned long last_wifi_retry_ms_ = 0;
  int last_progress_percent_ = -1;
  
  // WiFi credentials
  String wifi_ssid_;
  String wifi_password_;
  String wifi_static_ip_;  // 고정 IP (비어있으면 DHCP)

  // FreeRTOS 전용 OTA 핸들러 태스크
  TaskHandle_t ota_task_handle_ = nullptr;
  static void otaTask_(void* pv);   // 태스크 엔트리포인트

  // Callback handlers
  void onStart();
  void onEnd();
  void onError(ota_error_t error);
  void onProgress(unsigned int progress, unsigned int total);

  // Helper methods
  void pauseTasks();
  void resumeTasks();
  void printPartitionInfo();
};
