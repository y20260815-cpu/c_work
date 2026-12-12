#include "ota.h"

#include <Arduino.h>
#include <Update.h>

#include "class/espCan/espCan.h"
#include "class/espnow/RemoteESPNow.h"
#include "class/lcd/smLCD.h"
#include "class/ros_bridge/RosBridge.h"
#include "class/taskManager/TaskManager.h"
#include "esp_ota_ops.h"
#include "esp_system.h"

// External global for OTA status
extern volatile bool otaInProgress;

OTAManager* pOTA = nullptr;

OTAManager::OTAManager()
    : pLCD_(nullptr),
      pTaskManager_(nullptr),
      pEspNow_(nullptr),
      pCAN_(nullptr),
      pRosBridge_(nullptr),
      otaInProgress_(false),
      rosbridge_was_initialized_(false),
      initialized_(false) {}

OTAManager::~OTAManager() {}

void OTAManager::begin(const char* hostname, smLCD* lcd, TaskManager* taskManager,
                       RemoteESPNow* espNow, espCan* can, RosBridge* rosBridge) {
  if (initialized_) {
    Serial.println("OTA: already initialized, skipping");
    return;
  }

  // Store peripheral pointers
  pLCD_ = lcd;
  pTaskManager_ = taskManager;
  pEspNow_ = espNow;
  pCAN_ = can;
  pRosBridge_ = rosBridge;

  // Register OTA callbacks
  ArduinoOTA.onStart([this]() { this->onStart(); });
  ArduinoOTA.onEnd([this]() { this->onEnd(); });
  ArduinoOTA.onError([this](ota_error_t error) { this->onError(error); });
  ArduinoOTA.onProgress(
      [this](unsigned int progress, unsigned int total) { this->onProgress(progress, total); });

  // Set hostname and start OTA service
  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.begin();
  initialized_ = true;

  Serial.printf("OTA: initialized with hostname '%s'\r\n", hostname);
}

void OTAManager::handle() {
  if (initialized_) {
    ArduinoOTA.handle();
  }
}

void OTAManager::onStart() {
  if (pLCD_) {
    pLCD_->backlightOff();
  }

  Serial.println("OTA Start");
  otaInProgress_ = true;
  otaInProgress = true;  // Set global flag
  // Stop RosBridge if running
  if (pRosBridge_ && pRosBridge_->isInitialized()) {
    Serial.println("Pausing RosBridge for OTA (stopping RosBridge)");
    pRosBridge_->end();
    rosbridge_was_initialized_ = true;
  }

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

  // Restart RosBridge if it was running
  if (pRosBridge_ && rosbridge_was_initialized_) {
    Serial.println("Resuming RosBridge after OTA (re-initializing RosBridge)");
    esp_err_t rr = pRosBridge_->initialize("esp32_micro_hub", "vehicle/status");
    Serial.printf("RosBridge re-init returned: %d\r\n", rr);
    if (rr != ESP_OK) {
      Serial.printf("RosBridge re-init failed: %s\r\n", esp_err_to_name(rr));
    }
    rosbridge_was_initialized_ = false;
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

  // Resume tasks after error
  resumeTasks();

  // Resume RosBridge if it was running
  if (pRosBridge_ && rosbridge_was_initialized_) {
    Serial.println("Resuming RosBridge due to OTA error (re-initializing)");
    esp_err_t rr = pRosBridge_->initialize("esp32_micro_hub", "vehicle/status");
    Serial.printf("RosBridge re-init returned: %d\r\n", rr);
    if (rr != ESP_OK) {
      Serial.printf("RosBridge re-init failed: %s\r\n", esp_err_to_name(rr));
    }
    rosbridge_was_initialized_ = false;
  }
}

void OTAManager::onProgress(unsigned int progress, unsigned int total) {
  Serial.printf("OTA Progress: %u%%\r", (progress / (total / 100)));
  // Print free heap occasionally
  if (total > 0 && (progress % (total / 4)) == 0) {
    Serial.printf("  FreeHeap=%u\r\n", ESP.getFreeHeap());
  }
}

void OTAManager::pauseTasks() {
  if (pTaskManager_) {
    pTaskManager_->pause();
  }
  if (pEspNow_) {
    pEspNow_->pause();
  }
  if (pCAN_) {
    pCAN_->pause();
  }
}

void OTAManager::resumeTasks() {
  if (pTaskManager_) {
    pTaskManager_->resume();
  }
  if (pEspNow_) {
    pEspNow_->resume();
  }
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
