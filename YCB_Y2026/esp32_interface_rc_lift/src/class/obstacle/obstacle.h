#ifndef OBSTACLE_H
#define OBSTACLE_H

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/rmt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

// 센서 데이터 구조체
struct SensorData {
  float distance;     // 거리 (미터)
  uint8_t rawValue;   // 원본 바이트 값
  bool valid;         // 유효한 측정값인지
};

class Obstacle {
public:
  Obstacle();
  ~Obstacle();

  // 초기화 (GPIO 핀 번호 지정 가능)
  bool begin(gpio_num_t rxPin = GPIO_NUM_35);
  
  // 백그라운드 태스크 시작/정지
  bool startTask();
  void stopTask();
  
  // 바이트 배열로 변환된 데이터 가져오기
  const uint8_t* getLastBytes(int* count) const;
  
  // 거리 데이터 가져오기 (미터 단위) - 4개 센서 중 가장 가까운 거리
  float getDistance() const;
  
  // 개별 센서 데이터 가져오기
  SensorData getSensorA() const;  // 첫 번째 바이트
  SensorData getSensorB() const;  // 네 번째 바이트
  SensorData getSensorC() const;  // 세 번째 바이트
  SensorData getSensorD() const;  // 두 번째 바이트
  
  // 프레임 수신 여부
  bool hasNewFrame() const;
  
  // 프레임 읽음 플래그 초기화
  void clearNewFrame();

private:
  // PPM 신호 파라미터 (실측값 기준, us 단위)
  static constexpr uint32_t SYNC_MIN_US = 1000;      // SYNC 최소값
  static constexpr uint32_t SHORT_MIN_US = 80;       // 짧은 펄스(0) 최소값
  static constexpr uint32_t SHORT_MAX_US = 150;      // 짧은 펄스(0) 최대값
  static constexpr uint32_t LONG_MIN_US = 180;       // 긴 펄스(1) 최소값
  static constexpr uint32_t LONG_MAX_US = 250;       // 긴 펄스(1) 최대값
  
  // RMT 설정
  static constexpr rmt_channel_t RMT_CHANNEL = RMT_CHANNEL_0;
  static constexpr uint32_t RMT_CLK_DIV = 80;        // 1MHz (1us 분해능)
  static constexpr size_t RMT_MEM_BLOCK_NUM = 2;     // 메모리 블록 수
  static constexpr uint32_t RMT_IDLE_THRESHOLD = 5000; // 5ms idle threshold
  
  gpio_num_t rxPin_;
  bool initialized_;
  bool hasNewFrame_;
  
  // 바이트 배열 저장
  static constexpr int MAX_BYTES = 16;
  uint8_t lastBytes_[MAX_BYTES];
  int byteCount_;
  
  // 센서별 데이터
  SensorData sensorA_;  // Byte[0]
  SensorData sensorB_;  // Byte[3]
  SensorData sensorC_;  // Byte[2]
  SensorData sensorD_;  // Byte[1]
  float minDistance_;   // 4개 센서 중 가장 가까운 거리
  
  // FreeRTOS 태스크
  TaskHandle_t taskHandle_;
  bool taskRunning_;
  static void obstacleTask(void* param);
  
  // RMT 링 버퍼
  RingbufHandle_t rmtRingBuffer_;
  
  // 프레임 파싱
  bool parseFrame();
  
  // 비트 문자열을 바이트 배열로 변환
  void convertBitsToBytes(const String& bits);
  
  // RMT 아이템을 비트로 디코딩
  String decodePulses(rmt_item32_t* items, size_t length);
  
  // 바이트 값을 거리로 변환
  SensorData byteToDistance(uint8_t byte) const;
  
  // 4개 센서 데이터 업데이트
  void updateSensorData();
};

extern Obstacle* pObstacle;

#endif // OBSTACLE_H
