// clang-format off
#pragma once

#ifndef EXTERN_H_
#define EXTERN_H_

#include <Arduino.h>
//#include <Update.h>
#include <stdio.h>
#include <cstring>
#include <string.h>
#include <SPI.h>
#include "I2C.h"
#include "class/ota/ota.h"
#include "class/button/button.h"
#include "class/espCan/espCan.h"
#include "class/espnow/RemoteESPNow.h"
#include "class/lcd/smLCD.h"
#include "class/led/RemoteLED.h"
#include "class/taskManager/TaskManager.h"
#include "class/relay/relay.h"
#include "class/buzzer/buzzer.h"
#include "stdio.h"
#include "typedef.h"
#include "class/lcd/font/english.h"
#include "class/lcd/font/kssm_font.h"
//#include "class/button/button.h"
//#include "class/espnow/RemoteESPNow.h"
#include "class/espnowTask/EspNowTask.h"
#include "class/pca9555_driver/Pca9555Driver.h"
//#include "class/taskManager/TaskManager.h"
#include "driver/i2c.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "class/mpu6050/mpu6050.h"
#include "class/obstacle/obstacle.h"
#include "class/alarm/alarm.h"
#include "class/lcd/main_menu/main_menu.h"   // ← MainDisplayDriver

#define SWAPBYTE_US(X) ((((X) & 0xFF00) >> 8) | (((X) & 0x00FF) << 8))
#define BUILD_UINT16(loByte, hiByte) ((int)(((loByte) & 0x00FF) + (((hiByte) & 0x00FF) << 8)))
#define HI_UINT16(a) (((a) >> 8) & 0xFF)
#define LO_UINT16(a) ((a) & 0xFF)

#define _ClearBit(Data, loc) ((Data) &= ~(0x1 << (loc)))  // 한 bit Clear
#define _SetBit(Data, loc) ((Data) |= (0x01 << (loc)))    // 한 bit Set
#define _InvertBit(Data, loc) ((Data) ^= (0x1 << (loc)))  // 한 bit 반전
#define _CheckBit(Data, loc) ((Data) & (0x01 << (loc)))   // 비트 검사
#define ON 1
#define OFF 0

//----------------------------------
extern CAR_STATUS gVehicleStatus;
extern KEY_ACTION gKeyAction;
extern MAIN_BATTERY_INFO gMainBatteryInfo;
extern IO_SIGNAL gIoSignal;
extern BIT_SYSTEM_FLAG gSystemFlag;
extern SPEED_INFO gSpeedInfo;
//----------------------------------
extern espCan* pCAN;
extern TaskManager* pTaskManager;
extern smLCD* pLCD;
extern button* pButton;
extern RemoteESPNow* pEspNow;
extern RemoteLED* pLED;
extern OTAManager* pOTA;
extern Relay* pRelay;
extern Buzzer* pBuzzer;
extern MPU6050* pMPU6050;
extern Obstacle* pObstacle;
extern DriveConfig_t gCfg;
extern AlarmManager gAlarmMan;
//----------------------------------
extern volatile bool otaInProgress;
extern uint8_t myAddress[6];
extern uint8_t networkReceiverAddress[6];
extern int8_t rxRSSI;
extern int8_t txRSSI;
// Runtime toggle: disable UI updates on every received packet (helps test reboot/power issues)
extern bool gDisableUiOnRecv;
extern SENSOR_DATA gSensorData;   // IMU + 장애물 등 센서 통합 데이터
extern MainDisplayDriver gMainDisplay;           // ← 메인 화면 드라이버 전역 인스턴스
#endif
