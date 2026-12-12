#include "obstacle.h"

static Obstacle _gObstacle;
Obstacle* pObstacle = &_gObstacle;

Obstacle::Obstacle() 
  : rxPin_(GPIO_NUM_35),
    initialized_(false),
    hasNewFrame_(false),
    byteCount_(0),
    minDistance_(-1.0f),
    taskHandle_(nullptr),
    taskRunning_(false),
    rmtRingBuffer_(nullptr) {
  memset(lastBytes_, 0, sizeof(lastBytes_));
  
  // 센서 데이터 초기화
  sensorA_ = {-1.0f, 0, false};
  sensorB_ = {-1.0f, 0, false};
  sensorC_ = {-1.0f, 0, false};
  sensorD_ = {-1.0f, 0, false};
}

Obstacle::~Obstacle() {
  stopTask();
  if (initialized_) {
    rmt_driver_uninstall(RMT_CHANNEL);
  }
}

bool Obstacle::begin(gpio_num_t rxPin) {
  rxPin_ = rxPin;
  
  // RMT RX 설정
  rmt_config_t rmt_rx_config = {
    .rmt_mode = RMT_MODE_RX,
    .channel = RMT_CHANNEL,
    .gpio_num = rxPin_,
    .clk_div = RMT_CLK_DIV,
    .mem_block_num = RMT_MEM_BLOCK_NUM,
    .flags = 0,
    .rx_config = {
      .idle_threshold = RMT_IDLE_THRESHOLD,
      .filter_ticks_thresh = 100,  // 100us 노이즈 필터
      .filter_en = true,
    }
  };
  
  esp_err_t err = rmt_config(&rmt_rx_config);
  if (err != ESP_OK) {
    Serial.printf("Obstacle: ❌ RMT config failed: %s\n", esp_err_to_name(err));
    return false;
  }
  
  // RMT 드라이버 설치
  err = rmt_driver_install(RMT_CHANNEL, 1000, 0);
  if (err != ESP_OK) {
    Serial.printf("Obstacle: ❌ RMT driver install failed: %s\n", esp_err_to_name(err));
    return false;
  }
  
  // 링 버퍼 가져오기
  err = rmt_get_ringbuf_handle(RMT_CHANNEL, &rmtRingBuffer_);
  if (err != ESP_OK) {
    Serial.printf("Obstacle: ❌ RMT get ringbuf failed: %s\n", esp_err_to_name(err));
    rmt_driver_uninstall(RMT_CHANNEL);
    return false;
  }
  
  // RX 시작
  err = rmt_rx_start(RMT_CHANNEL, true);
  if (err != ESP_OK) {
    Serial.printf("Obstacle: ❌ RMT RX start failed: %s\n", esp_err_to_name(err));
    rmt_driver_uninstall(RMT_CHANNEL);
    return false;
  }
  
  initialized_ = true;
  Serial.printf("Obstacle: ✅ RMT initialized on GPIO%d (channel=%d)\n", rxPin_, RMT_CHANNEL);
  return true;
}

String Obstacle::decodePulses(rmt_item32_t* items, size_t length) {
  String bitString = "";
  
  bool syncFound = false;
  int bitCount = 0;
  
  // 🔍 디버깅: 첫 10개 펄스 출력
  //Serial.printf("Obstacle: 📊 Total RMT items: %d\n", length);
 // Serial.println("Obstacle: First 10 pulses:");
  // for (size_t i = 0; i < length && i < 10; i++) {
  //   Serial.printf("  [%2d] LOW=%4d us, HIGH=%4d us\n", 
  //                 i, items[i].duration0, items[i].duration1);
  // }
  
  for (size_t i = 0; i < length; i++) {
    // duration0: LOW 펄스, duration1: HIGH 펄스
    uint32_t duration0 = items[i].duration0;  // LOW (us)
    uint32_t duration1 = items[i].duration1;  // HIGH (us)
    
    // LOW 펄스로 비트 구분
    if (duration0 > 0) {
      // SYNC 신호 감지 (긴 LOW 펄스)
      if (duration0 >= SYNC_MIN_US) {
        if (!syncFound) {
          syncFound = true;
          bitString += "[SYNC]";
          //Serial.printf("Obstacle: 🔵 SYNC found at index %d (duration=%u us)\n", i, duration0);
        }
      }
      // 데이터 비트 0 (짧은 LOW 펄스)
      else if (duration0 >= SHORT_MIN_US && duration0 <= SHORT_MAX_US) {
        if (syncFound) {
          bitString += "0";
          bitCount++;
        }
      }
      // 데이터 비트 1 (긴 LOW 펄스)
      else if (duration0 >= LONG_MIN_US && duration0 <= LONG_MAX_US) {
        if (syncFound) {
          bitString += "1";
          bitCount++;
        }
      }
    }
    
    // 32비트 수신 완료
    if (syncFound && bitCount >= 32) {
      //Serial.printf("Obstacle: ✅ 32 bits collected at index %d\n", i);
      break;
    }
  }
  
  //Serial.printf("Obstacle: Decoded bit string: %s\n", bitString.c_str());
  
  return bitString;
}

void Obstacle::convertBitsToBytes(const String& bits) {
  byteCount_ = 0;
  memset(lastBytes_, 0, sizeof(lastBytes_));
  
  // SYNC 제거
  String data = bits;
  data.replace("[SYNC]", "");
  data.trim();
  
  //Serial.printf("Obstacle: 📏 Total bits (after SYNC removal): %d\n", data.length());
  
  // 8비트씩 묶어서 바이트로 변환 (MSB first)
  int bitIdx = 0;
  while (bitIdx < data.length() && byteCount_ < MAX_BYTES) {
    uint8_t byte = 0;
    
    for (int i = 0; i < 8 && bitIdx < data.length(); i++) {
      if (data[bitIdx] == '1') {
        byte |= (1 << (7 - i));
      }
      bitIdx++;
    }
    
    lastBytes_[byteCount_++] = byte;
  }
  
  // 바이트 배열 출력
  //Serial.printf("Obstacle: 📦 Byte count: %d\n", byteCount_);
  if (byteCount_ > 0) {
    //Serial.print("Obstacle: Bytes [");
    // for (int i = 0; i < byteCount_; i++) {
    //   Serial.printf("0x%02X", lastBytes_[i]);
    //   if (i < byteCount_ - 1) Serial.print(", ");
    // }
    // Serial.println("]");
     // 센서 데이터 업데이트
    updateSensorData();
  } 
  // else {
  //   Serial.println("Obstacle: ⚠️ No bytes decoded!");
  // }
}

bool Obstacle::parseFrame() {
  if (!rmtRingBuffer_) return false;
  
  size_t rx_size = 0;
  rmt_item32_t* items = (rmt_item32_t*)xRingbufferReceive(
    rmtRingBuffer_, 
    &rx_size, 
    pdMS_TO_TICKS(10)  // 10ms timeout
  );
  
  if (items) {
    size_t length = rx_size / sizeof(rmt_item32_t);
    
    if (length > 10) {  // 최소 펄스 수
      // RMT 아이템을 비트로 디코딩
      String bitString = decodePulses(items, length);
      
      // 32비트 이상 수신되었는지 확인
      String data = bitString;
      data.replace("[SYNC]", "");
       if (data.length() >= 32) {
        // 바이트 배열로 변환
        convertBitsToBytes(bitString);
        hasNewFrame_ = true;
        //Serial.printf("Obstacle: ✅ Frame decoded (%d bits, %d items)\n",  data.length(), length);
        vRingbufferReturnItem(rmtRingBuffer_, (void*)items);
        return true;
      }
    }
     vRingbufferReturnItem(rmtRingBuffer_, (void*)items);
  }
  
  return false;
}

const uint8_t* Obstacle::getLastBytes(int* count) const {
  if (count) {
    *count = byteCount_;
  }
  return lastBytes_;
}

float Obstacle::getDistance() const {
  return minDistance_;
}

SensorData Obstacle::getSensorA() const {
  return sensorA_;
}

SensorData Obstacle::getSensorB() const {
  return sensorB_;
}

SensorData Obstacle::getSensorC() const {
  return sensorC_;
}

SensorData Obstacle::getSensorD() const {
  return sensorD_;
}

bool Obstacle::hasNewFrame() const {
  return hasNewFrame_;
}

void Obstacle::clearNewFrame() {
  hasNewFrame_ = false;
}

bool Obstacle::startTask() {
  if (taskRunning_) {
    Serial.println("Obstacle: Task already running");
    return true;
  }
  
  if (!initialized_) {
    Serial.println("Obstacle: Cannot start task - not initialized");
    return false;
  }
  
  Serial.println("Obstacle: Creating RMT background task...");
  
  taskRunning_ = true;
  
  BaseType_t result = xTaskCreatePinnedToCore(
    obstacleTask,
    "ObstacleRMT",
    4096,
    this,
    3,
    &taskHandle_,
    1  // Core 1에 고정
  );
  
  if (result == pdPASS) {
    Serial.printf("Obstacle: ✅ RMT task created (handle=%p)\n", taskHandle_);
    vTaskDelay(pdMS_TO_TICKS(100));
    return true;
  } else {
    taskRunning_ = false;
    Serial.printf("Obstacle: ❌ Failed to create task (result=%d)\n", result);
    return false;
  }
}

void Obstacle::stopTask() {
  if (taskHandle_) {
    taskRunning_ = false;
    vTaskDelete(taskHandle_);
    taskHandle_ = nullptr;
    Serial.println("Obstacle: RMT task stopped");
  }
}

void Obstacle::obstacleTask(void* param) {
  Obstacle* self = static_cast<Obstacle*>(param);
  
  Serial.println("Obstacle: 🟢 RMT task loop started");
  
  while (self->taskRunning_) {
    // RMT 데이터 파싱
    self->parseFrame();
    
    // 10ms 대기
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  
  vTaskDelete(NULL);
}

SensorData Obstacle::byteToDistance(uint8_t byte) const {
  SensorData data;
  data.rawValue = byte;
  
  // 거리 계산 로직 (데이터 분석 기반)
  if (byte == 0x0C || byte == 0x8C) {
    // 측정 불가 (센서 에러) → 기본값 2.0m
    data.distance = 2.0f;
    data.valid = false;
  } else if (byte <= 0x0B) {
    // A 센서 타입: 0x00~0x0B (직접 거리 값)
    // 0x03 = 0.3m, 0x04 = 0.9m (0.1m 단위로 추정)
    if (byte == 0x03) data.distance = 0.3f;
    else if (byte == 0x04) data.distance = 0.9f;
    else if (byte == 0x00) data.distance = 0.0f;
    else data.distance = byte * 0.1f;  // 기본 변환
    data.valid = true;
  } else if ((byte & 0x80) == 0x80) {
    // B, C, D 센서 타입: 0x80~0x8F (하위 4비트가 거리)
    uint8_t distCode = byte & 0x0F;
    
    if (distCode == 0x0C) {
      // 측정 불가 → 기본값 2.0m
      data.distance = 2.0f;
      data.valid = false;
    } else if (distCode == 0x00) {
      data.distance = 0.0f;
      data.valid = true;
    } else if (distCode == 0x01) {
      data.distance = 0.3f;
      data.valid = true;
    } else if (distCode == 0x02) {
      data.distance = 0.5f;
      data.valid = true;
    } else if (distCode == 0x03) {
      data.distance = 0.6f;
      data.valid = true;
    } else if (distCode == 0x04) {
      data.distance = 0.9f;
      data.valid = true;
    } else if (distCode == 0x05) {
      data.distance = 1.0f;
      data.valid = true;
    } else {
      data.distance = distCode * 0.1f;  // 기본 변환
      data.valid = true;
    }
  } else {
    // 알 수 없는 형식 → 기본값 2.0m
    data.distance = 2.0f;
    data.valid = false;
  }
  
  return data;
}

void Obstacle::updateSensorData() {
  if (byteCount_ < 4) {
    // 바이트가 4개 미만이면 모든 센서 무효
    sensorA_ = {-1.0f, 0, false};
    sensorB_ = {-1.0f, 0, false};
    sensorC_ = {-1.0f, 0, false};
    sensorD_ = {-1.0f, 0, false};
    minDistance_ = -1.0f;
    return;
  }
  
  // 센서별 데이터 업데이트
  sensorA_ = byteToDistance(lastBytes_[0]);  // Byte[0] → A 센서
  sensorD_ = byteToDistance(lastBytes_[1]);  // Byte[1] → D 센서
  sensorC_ = byteToDistance(lastBytes_[2]);  // Byte[2] → C 센서
  sensorB_ = byteToDistance(lastBytes_[3]);  // Byte[3] → B 센서
  
  // 가장 가까운 거리 찾기 (유효한 센서만 포함)
  float minDist = 999.0f;
  bool hasValidSensor = false;
  
  // A 센서
  if (sensorA_.valid) {
    minDist = min(minDist, sensorA_.distance);
    hasValidSensor = true;
  }
  
  // B 센서
  if (sensorB_.valid) {
    minDist = min(minDist, sensorB_.distance);
    hasValidSensor = true;
  }
  
  // C 센서
  if (sensorC_.valid) {
    minDist = min(minDist, sensorC_.distance);
    hasValidSensor = true;
  }
  
  // D 센서
  if (sensorD_.valid) {
    minDist = min(minDist, sensorD_.distance);
    hasValidSensor = true;
  }
  
  // 유효한 센서가 하나라도 있으면 최소 거리 저장, 없으면 -1.0 (측정 불가)
  minDistance_ = hasValidSensor ? minDist : -1.0f;
  
  // 디버깅 출력
  // Serial.println("Obstacle: 📡 Sensor Data:");
  // Serial.printf("  A[0x%02X]=%.1fm %s\n", sensorA_.rawValue, sensorA_.distance, sensorA_.valid ? "✓" : "✗");
  // Serial.printf("  B[0x%02X]=%.1fm %s\n", sensorB_.rawValue, sensorB_.distance, sensorB_.valid ? "✓" : "✗");
  // Serial.printf("  C[0x%02X]=%.1fm %s\n", sensorC_.rawValue, sensorC_.distance, sensorC_.valid ? "✓" : "✗");
  // Serial.printf("  D[0x%02X]=%.1fm %s\n", sensorD_.rawValue, sensorD_.distance, sensorD_.valid ? "✓" : "✗");
   Serial.printf("  ⭐ Min Distance: %.1fm %s\n", minDistance_, hasValidSensor ? "(유효)" : "(측정불가)");
}
