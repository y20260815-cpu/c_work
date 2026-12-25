#ifndef TYPEDEF_H
#define TYPEDEF_H

#define WHEEL_DIAMETER_M  0.25f   // 바퀴 지름 (m)
#define GEAR_RATIO_DEFAULT 10.0f  // 감속비

#define REV_NUM 10

#define ADC_SENSITIVITY 0.1f

// Standard integer types
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define REMOCON_TIMEOUT 10
#define CANLIVE_TIMEOUT 10
// 화면 크기 (세로형)
#define SCREEN_WIDTH 240
#define SCREEN_HEIGHT 320
// 버튼 ID 정의 (5버튼)
#define BTN_SELECT 0  // IOI_0 (중앙)
#define BTN_DOWN 1    // IOI_1
#define BTN_RIGHT 2   // IOI_2
#define BTN_LEFT 3    // IOI_3
#define BTN_UP 4      // IOI_4
#define BTN_5 5       // IOI_5
#define BTN_6_BRAKE_RELEASE 6  // IOI_6
#define BTN_7_SETUP 7          // IOI_7
#define BTN_8 8       // IOI_8
#define BTN_9 9       // IOI_9
#define BUTTON_COUNT 10

#define I2C_SDA GPIO_NUM_32
#define I2C_SCL GPIO_NUM_19

#define BUZZER_PIN GPIO_NUM_25  // 버저 핀 (GPIO25)

#define PAN1_PIN GPIO_NUM_36  // Throttle ADC pin(엄지쓰로틀)
#define PAN2_PIN GPIO_NUM_39  // Throttle ADC pin(BDI 쓰로틀)
#define PAN3_PIN GPIO_NUM_34 // JVR1 ADC pin
#define PAN4_PIN GPIO_NUM_35 // JVR2 ADC pin

#define xENABLE_WARNING_LOW_BATTERY
#define WARNING_BATTERY 23.0f // 경고 배터리 전압
#define WARNING_TILT_PITCH  15.0f // 경고 배터리 전압
#define WARNING_TILT_ROLL  15.0f // 경고 배터리 전압


// 색상 정의
enum Color {
  BLACK = 0x0000,
  WHITE = 0xFFFF,
  RED = 0xF800,
  GREEN = 0x07E0,
  BLUE = 0x001F,
  YELLOW = 0xFFE0,
  CYAN = 0x07FF,
  MAGENTA = 0xF81F,
  GRAY = 0x8410,
  DARKGRAY = 0x39C7
};

typedef enum {
  YBCAR_SELECT = 0,
  YBCAR_LINE_REMOCON,
  YBCAR_RF_REMOCON,
} YBCAR_MODE;


typedef enum {
  MKEY_STOP = 0,
  MKEY_RR = 1,
  MKEY_RIGHT = 2,  //
  MKEY_LEFT = 3,   //
  MKEY_FF = 4,
  MKEY_BISANG = 5,
} KEY_ACTION;

typedef enum {
  ACTION_STOP = 0,
  ACTION_HUJIN = 1,
  ACTION_TURN_RIGHT = 2,  //
  ACTION_TURN_LEFT = 3,   //
  ACTION_JENJIN = 4,
  ACTION_BISANG = 5,
  ACTION_TURN_RIGHT_FF= 6,
  ACTION_TURN_LEFT_FF=7,
  ACTION_TURN_RIGHT_RR = 8,
  ACTION_TURN_LEFT_RR=9,
  ACTION_FF_SPIN=10,
  ACTION_RR_SPIN=11,
//  ACTION_CRUSE=10,
} VEHICLE_ACTION;




// ✅ VEHICLE_ACTION을 문자열로 변환하는 함수
inline const char* getVehicleActionString(VEHICLE_ACTION action) {
  switch (action) {
    case ACTION_STOP: return "STOP";
    case ACTION_HUJIN: return "HUJIN";
    case ACTION_TURN_RIGHT: return "TURN_RIGHT";
    case ACTION_TURN_LEFT: return "TURN_LEFT";
    case ACTION_JENJIN: return "JENJIN";
    case ACTION_BISANG: return "BISANG";
    case ACTION_TURN_RIGHT_FF: return "TURN_RIGHT_FF";
    case ACTION_TURN_LEFT_FF: return "TURN_LEFT_FF";
    case ACTION_TURN_RIGHT_RR: return "TURN_RIGHT_RR";
    case ACTION_TURN_LEFT_RR: return "TURN_LEFT_RR";
    case ACTION_FF_SPIN: return "SPIN_FF";
    case ACTION_RR_SPIN: return "SPIN_RR";
    default: return "UNKNOWN";
  }
}

typedef enum {
  LIFT_UP = 0,
  LIFT_DN,
  CAST_UP,
  CAST_DN,
} LIFT_ACTION;

typedef union _BUTTON_STATE {
  struct {
    uint8_t ff : 1;//IOI_0
    uint8_t rr : 1;//IOI_1
    uint8_t left : 1;//IOI_2
    uint8_t right : 1;//IOI_3
    uint8_t emergency : 1;//IOI_4
    uint8_t  cruse: 1;        //IOI_5
    uint8_t release_brake : 1;//IOI_6
    uint8_t setup : 1;//IOI_7
    uint8_t x8 : 1;//IOI_8
    uint8_t x9 : 1;////IOI_9
  } ;
    uint16_t u16;
} BUTTON_STATE;

typedef struct {
  float pitch;        // deg (피치, offset 보정 후)
  float roll;         // deg (롤,  offset 보정 후)
  float yaw;          // deg (요,  자이로 드리프트 있음)
  float velocity_x;   // m/s
  float velocity_y;   // m/s
  float velocity_z;   // m/s
} mpu6050_Data_t;

// ─────────────────────────────────────────────────────────────────────────────
// SENSOR_DATA — 센서 데이터 통합 구조체
//   센서가 추가될 때 이 구조체에 필드를 추가하면 됨
// ─────────────────────────────────────────────────────────────────────────────
typedef struct {
  // ─ IMU (MPU6050) ─────────────────────────────────────────
  mpu6050_Data_t imu;        // pitch/roll/yaw/velocity

  // ─ 장애물 센서 ────────────────────────────────────────────
  float obstacleDistance;    // m, -1 = 감지 없음

  // ─ 확장용 (추가 센서 시 안주석 해제) ─────────────────────
  // float temperature;      // °C
  // float batteryVoltage;   // V
} SENSOR_DATA;

typedef struct {
  // 입력/설정
  float v_now;           // 현재 배터리 전압 (V, CAN raw)  <-- CAN 수신 시 직접 갱신
  float v_display;       // EMA 필터 전압 (V) — LCD 표시 및 경보 기준 (BatteryInfo_update()에서 갱신)
  float v_rated;         // 배터리 정격전압 (V)   (예: 24.0)
  float ah_rated;        // 배터리 정격용량 (Ah)  (예: 120.0)
  float full_runtime_h;  // 100%일 때 사용 가능 시간 (h) (예: 4.0)
  float temp_c;          // 온도(°C), 모르면 25.0 권장

  // 출력(자동 계산)
  float soc_percent;    // SOC (%)
  float remain_time_h;  // 남은 사용시간 (h)
  bool need_charge;     // 충전 필요 플래그
} MAIN_BATTERY_INFO;

typedef struct {
  // 입력/설정
  uint16_t pwm_now;  // 현재 pwm 0-1024
  int16_t rpm1;
  int16_t rpm2;
  // 출력(자동 계산)
  float velocity;  // km/h
  float  angle_deg; // deg, 0이 직진, 양수 우회전, 음수 좌회전
  int16_t leftMotorPwm;   // CAN 전송 좌측 모터 출력 (-1000~1000)
  int16_t rightMotorPwm;  // CAN 전송 우측 모터 출력 (-1000~1000)
  float   throttle1;      // ADC 입력1 (페달1)
  float   throttle2;      // ADC 입력2 (페달2)
  float   volumeLimit;    // ADC 입력 속도제한 (0.0~1.0)
  // ── 누적 주행 시간 (PWM > 10 구간, 초 단위) ─────────────
  // max 100년 ≈ 3,153,600,000 초 < uint32_t 최대 4,294,967,295
  uint32_t totalDriveTimeSec;  // NVS "ybcar"/"driveSec" 에 저장/로드
} SPEED_INFO;

typedef struct {
  VEHICLE_ACTION vehicleAction;
  MAIN_BATTERY_INFO batteryInfo;
  int16_t main_current;
  int16_t fet_temperature;
  int16_t motor_temperature;
  int16_t velocity;
  int8_t tx_rssi;
  bool embrake_fault;
  bool motor1_fault;
  bool motor2_fault;
  bool FNR_fault;//전후진
  bool overheat_fault;
  bool lowVoltage_fault;
  bool highVoltage_fault;
  bool canFault;
  bool remoteFault;
  bool canAlive;
  bool remoteAlive;
} VEHICLE_STATUS;

typedef struct {
  VEHICLE_STATUS recvVehicleStatus;
  int8_t tx_rssi;
  int8_t rx_rssi;
  uint8_t batteryLevel;  // local device battery level (0-100)
  uint8_t lastButtonId;
  uint8_t lastButtonState;
  bool pairing;
  // uint16_t connectionTimeOut;
  unsigned long lastBeaconTime;
} REMOCON_STATUS;


typedef struct {
  YBCAR_MODE mode;
  VEHICLE_STATUS vehicleStatus;
  REMOCON_STATUS remoconStatus;
  LIFT_ACTION liftAction;
  BUTTON_STATE button_status;
  uint8_t liftCommandBits;  // CAN lift command: bit0=up, bit1=down
  bool fnrDriveStandby;     // cleared after FNR neutral is observed once after boot
  bool fnrTimedStandby;     // idle timeout; cleared by FNR neutral
} CAR_STATUS;

typedef struct {
  uint8_t leftSignal : 1;
  uint8_t rightSignal : 1;
  uint8_t hornSignal : 1;
  uint8_t lightSignal : 1;
  uint8_t motorBrake : 1;
  uint8_t pcb_beep : 1;
} IO_SIGNAL;


typedef struct
{
   union {
    struct {
      uint8_t ff : 1;
      uint8_t rr : 1;//IOI_1
      uint8_t left : 1;//IOI_2
      uint8_t right : 1;//IOI_3
      uint8_t emergency : 1;//IOI_4
      uint8_t  cruse: 1;        //IOI_5
      uint8_t release_brake : 1;//IOI_6
      uint8_t drawing_setup : 1;//IOI_7
     } ;
      uint8_t u8;
  } flag_button_state;

    // =============================
    // summery
    // =============================
    float batt_voltage;
    float MaxFetTemp;
    float MaxMotorTemp;
    float MaxCurrent;

    // =============================
    // 속도검출
    // =============================
    float velocity_K;
    uint8_t speedDisplaySource;
    uint8_t driveLockMinutes;
    // =============================
    // 조이스틱
    // =============================
    float deadband;          // 0.05~0.15
    float expo;              // 2.0~3.5

    // =============================
    // 가속/감속
    // =============================
    float accelRate;         // per ms
    float decelRate;         // per ms
    float brakeRate;         // 급정지 시 감속률
    float brekeDelay;        // 브레이크 지연 (100~1000 ms)
    // =============================
    // 스핀
    // =============================
    uint16_t spinHoldMs;     // 정지 유지 시간
    float pivotAngle;  // 피벗앵글
    float spinTorqueLimit;   // 0.6~0.9

    // =============================
    // 장애물
    // =============================
    float obstacleStopDist;  // 0.3m
    float obstacleSlowDist;  // 1.0m
    float obstacleMinRatio;  // 0.2

    // =============================
    // 경사 감속
    // =============================
    float slopeAngleStart;   // 예: 8도
    float slopeAngleMax;     // 예: 15도
    float slopeMaxReduce;    // 0.5 (최대 50% 감속)

    // =============================
    // RF 우선권
    // =============================
    uint16_t rfPriorityMs;   // RF 우선 유지 시간
    // =============================
    // 기울기 경보
    // =============================
    float tiltAlarm;    // 전후/좌우 공통 경보 각도 (deg)
    uint8_t tiltAlarmEnable; // 기울기 경보 활성 (1=ON, 0=OFF)
    uint8_t reverseBuzzerEnable; // 후진 부저 활성 (1=ON, 0=OFF)

    // =============================
    // 기울기 보정
    // =============================
    float pitchOffset;  // 전원 ON 시 pitch 초기 오프셋 (deg)
    float rollOffset;   // 전원 ON 시 roll  초기 오프셋 (deg)

    // =============================
    // 모터 방향
    // =============================
    uint8_t motor1_reverse;  // 0: 정방향, 1: 역방향 (좌측모터)
    uint8_t motor2_reverse;  // 0: 정방향, 1: 역방향 (우측모터)

    // =============================
    // 모터 트림 (-1.0 ~ +1.0)
    //   1.0 = 속도변화없음, 0.0 = 정지, -1.0 = 역방향 전속
    // =============================
    float driveTrim = 1.0f;    // 방향 트림 (좌우 대칭, 회전 시 적용)

    // =============================
    // 모터 좌우 교체
    // =============================
    uint8_t motorSwap = 0;     // 0: 정상, 1: 모터1↔모터2 스왑 (좌우 반전 설치 시)

    // =============================
    // 배터리 경고
    // =============================
    float battWarnSoc;        // 배터리 경고 SOC 기준 (%, 5~50)
    float battWarnDuration;   // 배터리 경고 지속 확인 시간 (sec, 10~120)
    float motorMinPwm;        // 모터 최소 구동 PWM 오프셋 (%, 5~50)

} DriveConfig_t;


typedef struct {
  uint8_t systemMode;
  uint8_t dirction;
  int8_t speed;
  int16_t main_batteryVoltage;
  int16_t main_batterySoc;
  int16_t remocon_batteryVoltage;
  int16_t remocon_batterySoc;
  int16_t motorTemp;
  int16_t fetTemp;
  uint16_t motorCurrent;
  int8_t tx_rssi;
  float pitch;
  float roll;
  float yaw;
  float velocity_x;
  float velocity_y;
  float velocity_z;
  //bool canAlive;
  uint8_t lastReceivedMac[6];
} LCD_DRAW;

typedef struct {
  int pwm_value;
  uint8_t pwm_dir;
  uint8_t pwm_run;
  uint8_t pwm_en;
} PWM_PWM;

typedef struct {
  PWM_PWM pwm1;
  PWM_PWM pwm2;
} PWM_DATA;

typedef struct {
  uint8_t TOGGLE_A : 2;
  uint8_t TOGGLE_B : 2;
  uint8_t TOGGLE_C : 2;
  uint8_t TOGGLE_D : 2;
} BIT_PORT_INPUT;

typedef union _PORT_INPUT {
  BIT_PORT_INPUT b;
  uint8_t u8;
} PORT_INPUT;

typedef struct _RELAY {
  uint8_t MC1 : 1;
  uint8_t MC2 : 1;
  uint8_t BRAKE : 1;
  uint8_t LLIGHT : 1;
  uint8_t RLIGHT : 1;
  uint8_t FAN1 : 1;
  uint8_t FAN2 : 1;
} RELAY;

typedef struct {
  int16_t adc1;                     // 2byte
  int16_t adc2;                     // 2byte
  BIT_PORT_INPUT remote_group_sw1;  // 1byte
  BIT_PORT_INPUT remote_group_sw2;  // 1byte
  RELAY remote_relay;
  uint8_t x7;
} STRUCT_TX_DATA;

//------------MAIN-----------

typedef union _BIT_SYSTEM_FLAG {
  struct {
    uint8_t emb_error : 1;
    uint8_t can_ready : 1;
    uint8_t bisang : 1;
    uint8_t emb : 1;
    uint8_t obstacle : 1;
    uint8_t tilt : 2;
    uint8_t spray : 1;
  };
  uint8_t u8;
} BIT_SYSTEM_FLAG;

typedef struct _BIT_FLAG {
  uint8_t flg_emegency : 1;
  uint8_t trot_zero1 : 1;
  uint8_t trot_zero2 : 1;
  uint8_t stop1 : 1;
  uint8_t stop2 : 1;
  uint8_t x5 : 1;
  uint8_t x6 : 1;
  uint8_t x7 : 1;
} BIT_FLAG;

typedef union _FLAG_STATE {
  BIT_FLAG b;
  uint8_t u8;
} FLAG_STATE;

typedef struct {
  int16_t pwm1;
  int16_t pwm2;
  uint8_t fet_temp;
  uint8_t motor_temp;
  FLAG_STATE state;
  PORT_INPUT in_port;
} RX_CAN_DATA;

typedef struct {
  PORT_INPUT quad_sw1;
  PORT_INPUT quad_sw2;
  FLAG_STATE m1_state_flg;
  FLAG_STATE m2_state_flg;
  int16_t cpu_temp;
  uint16_t battery_voltage;
  uint16_t InstantaneousVoltage;
  uint16_t charger_voltage;
  uint8_t fet_temp;
  uint8_t m2_fet_temp;
  uint8_t motor_temp;
  uint8_t m2_motor_temp;
  int16_t co2;
  int16_t protect_current;
  int16_t protect_temperature;
  int8_t rssi;
  RELAY relay;
  FLAG_STATE flag;
} MAIN_MAIN;

//-------------------------------

typedef struct {
  uint8_t r;
  uint8_t g;
  uint8_t b;
} color_t;

typedef struct {
  uint16_t crc;
  char build_date[28];
} SYSTEM_INFORMATION;

// Error codes
typedef enum {
  ACK_ERROR = 0x01,
  TIME_OUT_ERROR = 0x02,
  CHECKSUM_ERROR = 0x04,
  UNIT_ERROR = 0x08
} etError;

/////////////////

enum ENUM_KIND_SWITCH {
  SW_A = 0,
  SW_B,
  SW_C,
  SW_D,
  SW_1,
};

enum ENUM_JUHANG_STATE {
  cART_STOP = 0,
  cART_JENJIN,
  cART_HUJIN,
  cART_JENJIN_LEFT_TURN,
  cART_JENJIN_RIGHT_TURN,
  cART_HUJIN_LEFT_TURN,
  cART_HUJIN_RIGHT_TURN,
  cART_NONE_SPIN,
  cART_LEFT_SPIN,
  cART_RIGHT_SPIN,
  cART_BISANG,
};

enum ENUM_FUNCTION_STATE {
  cART_FUNCTION_NONE = 0,
  cART_CRUISE_ON,
  cART_LEAP_ON,
  fct_LIFT_UP,
  fct_LIFT_DN,
};

// typedef struct {
//   uint8_t jenhujin : 2;
//   uint8_t stop_lr : 2;
//   uint8_t lift_ud : 2;
//   uint8_t toggle_4 : 2;
// } bTOGGLE;
typedef union _MY_TOGGLE {
  struct {
    uint8_t jenhujin : 2;
    uint8_t t_sw : 2;
    uint8_t Llight : 1;
    uint8_t Rlight : 1;
    uint8_t Lembrake : 1;
    uint8_t Rembrake : 1;
  };
  uint8_t u8;
} MY_TOGGLE;

typedef union _MY_BUTTON {
  struct {
    uint8_t ioMsg : 2;
    uint8_t lift_Xud : 2;
    uint8_t lift_Wud : 2;
    uint8_t disablePID : 1;
    uint8_t emergency : 1;
  };
  uint8_t u8;
} MY_BUTTON;

typedef struct {
  int16_t orgspeed;
  int16_t speed1;
  int16_t speed2;
  int16_t limit;
  MY_TOGGLE toggle;
  MY_BUTTON btn;
  uint8_t checksum;
  uint8_t etx;
} VCU_SERVICE_DATA_UNIT;

typedef struct {
  uint8_t stx;
  uint8_t id;
  int16_t speed;
  int16_t limit;
  uint16_t tbd[3];
  MY_BUTTON btn1;
  MY_BUTTON btn2;
  uint8_t checksum;
  uint8_t etx;
} RCU_DATA_STRUCTURE;

typedef struct {
  int16_t speed;
  int16_t limit;
  MY_BUTTON btn1;
  MY_BUTTON btn2;
  uint8_t checksum;
  uint8_t etx;
} VCU_CAN_TX_RUN;

typedef struct {
  int16_t speed;
  int16_t limit;
  MY_BUTTON btn1;
  MY_BUTTON btn2;
  uint8_t checksum;
  uint8_t etx;
} VCU_CAN_TX_SET;

typedef struct {
  uint8_t stx;
  uint8_t id;
  int16_t speed;
  int16_t limit;
  int16_t Vbat;
  int8_t ntc_fet;
  int8_t ntc_mot;
  int8_t dummy1;
  MY_BUTTON dbtn1;
  MY_BUTTON dbtn2;
  uint8_t rssi;
  uint8_t checksum;
  uint8_t etx;
} DCU_DATA_STRUCTURE;

//==========================================================

typedef union _TX_CONFIG_BIT {
  struct {
    uint8_t retreve : 1;
    uint8_t saving : 1;
    uint8_t x2 : 1;
    uint8_t x3 : 1;
    uint8_t x4 : 1;
    uint8_t x5 : 1;
    uint8_t x6 : 1;
    uint8_t x7 : 1;
  };
  uint8_t u8;
} TX_COMAND_BYTE;

typedef struct {
  uint16_t idx;
  uint16_t battery_voltage;
  uint16_t limit_current;
  uint16_t limit_motor_temp;
  uint16_t limit_fet_temp;
  uint16_t alarm_Battery;
  uint16_t cart_type;
  uint16_t motor1_polarity;
  uint16_t motor2_polarity;
  uint16_t tbd;
} SYSTEM_CONF1;

typedef struct {
  uint16_t idx;
  uint16_t tottle_offset;
  uint16_t tottle_inflec;
  uint16_t foreward;
  uint16_t backward;
  uint16_t accel;
  uint16_t decel;
  uint16_t brake_delay;
  uint16_t brake_rate;
  uint16_t checkSum;
} SYSTEM_CONF2;

typedef struct {
  uint16_t idx;
  uint16_t battery_voltage;
  uint16_t limit_current;
  uint16_t limit_motor_temp;
  uint16_t limit_fet_temp;
  uint16_t alarm_Battery;
  uint16_t cart_type;
  uint16_t motor1_polarity;
  uint16_t motor2_polarity;
  uint16_t tbd;
} SYSTEM_CONF3;

typedef struct {
  char* str[10];
} MENU_ITEM_STRING;

typedef struct {
  char* str[10];
} MENU_SET_VALUE;

typedef struct {
  uint16_t idata[10];
} MENU_DATA;

typedef struct {
  uint8_t total_menu_cnt;
  uint8_t sub_menu_cnt[3];
  const MENU_ITEM_STRING* item_num_arry;
  const MENU_SET_VALUE* value_arry;
} MENU_STRING_INFO;

typedef struct {
  SYSTEM_CONF1 system_conf1;
  SYSTEM_CONF2 system_conf2;
  SYSTEM_CONF3 system_conf3;
} CONFIG_TOTAL;

const MENU_ITEM_STRING init_item_str[] = {
    {(char*)"VCU System", (char*)"구동 전압", (char*)"최대 전류", (char*)"허용 모터 온도",
     (char*)"허용 FET 온도", (char*)"Low BATTERY", (char*)"바퀴 Type", (char*)"MOTOR1 방향",
     (char*)"MOTOR2 방향", (char*)""},
    {(char*)"VCU Drive", (char*)"Trottle Offset", (char*)"Trottle Inflec.", (char*)"forward",
     (char*)"backward", (char*)"Accel(0-100)", (char*)"Decel(0-100)", (char*)"EMB Delay(ms)",
     (char*)"EMB Rate", (char*)""},
    {(char*)"모터 트림", (char*)"방향트림",
     (char*)"", (char*)"", (char*)"", (char*)"", (char*)"", (char*)"", (char*)"",
     (char*)""}}  ;

const MENU_SET_VALUE init_value_str[] = {
    {
        (char*)"[1/2]",
        (char*)"[%02dV]",  //
        (char*)"[%03dA]",  //
        (char*)"[%02d]",   //
        (char*)"[%02d]",   //
        (char*)"[%02dV]",  //
        (char*)"[%d]",     // 0:궤도 1:바퀴
        (char*)"[%d]",     //
        (char*)"[%d]",     //
        (char*)""          //
    },
    {
        (char*)"[%03d]",    //
        (char*)"[%02d%%]",  //
        (char*)"[%02d%%]",  //
        (char*)"[%d]",      //
        (char*)"[%d]",      //
        (char*)"[%03d]",    //
        (char*)"[%d]",      //
        (char*)""           //
    },
    {
        (char*)"[3/3]",
        (char*)"[%+d]",  // M1 트림 (표시는 Navi_MENU_updn_make_string 에서 float 처리)
        (char*)"[%+d]",  // M2 트림
        (char*)"",        //
        (char*)"",        //
        (char*)"",        //
        (char*)"",        //
        (char*)"",        //
        (char*)"",        //
        (char*)""         //
    },
};

const MENU_DATA init_data[] = {
    {
        0,    // 타이틀
        0,    // BATTERY VOLTAGE
        200,  // Limit_CURRENT
        90,   // Limit MOTOR Temp
        85,   // Limit FET Temp
        23,   // Low BATTERY
        1,    // cart type 0:궤도 1:바퀴
        0,    // MOTOR1 극성
        0,    // MOTOR2 극성
        99,
    },
    {1,    // 타이틀
     300,  // Trottle Offset
     900,  // Trottle Inflec
     100,  // forward
     80,   // backward
     5,    // Accel
     5,    // Decel
     300,  // Brake Delay(ms)
     1,    // Brake Rate
     99},
    {2,    // 세밀조절
     300,  // Trottle Offset
     900,  // Trottle Inflec
     100,  // forward
     80,   // backward
     5,    // Accel
     5,    // Decel
     300,  // Brake Delay(ms)
     1,    // Brake Rate
     99},
};

typedef struct {
  char A_str[64];
  char A_val[64];
  char B_str[64];
  char B_val[64];
  char C_str[64];
  char C_val[64];
} ITEM_DISPLAY_STRING;

typedef struct {
  MENU_DATA data_arry[3];
} MENU_SET_DATA;

const MENU_STRING_INFO UI_Info = {  //  total_menu_cnt
    3,                              //  total_menu_cnt
    {9, 9, 2},                      //  sub_menu_cnt (sub2=방향트림: title+driveTrim)
    init_item_str,                  //  item string array
    init_value_str};

typedef struct {
  uint8_t ex_pwm1;
  uint8_t ex_pwm2;
  uint16_t BatteryVolt;
  uint8_t fet_temp;
  uint8_t motor_temp;
  uint8_t motor_rpm;
  BIT_SYSTEM_FLAG flg_state;
} CAN_RESPONSE;

typedef enum {
  NO_PRESS = 0,
  KEY_UP,
  KEY_DN,
  KEY_LEFT,
  KEY_RIGHT,
  KEY_BISANG,
  KEY_CRUISE,
  KEY_LEAP,
  KEY_SETING,
  KEY_LIFT_UP,
  KEY_LIFT_DN,
  KEY_LEFT_STOP,
  KEY_RIGHT_STOP,
  KEY_ONLY_BEEP,
} eButtonEvent;

enum MENU_DRAW_EVENT {
  KEY_HOME_SETUP_EVENT = 0,
  KEY_SET_MODE_SETUP_NEXT_EVENT,  // 1
  KEY_TOP_MODE_SETUP_NEXT_EVENT,  // 2
  KEY_TOP_MODE_ITEM_EVENT,        // 3
  KEY_ITEM_VALUE_UPDN_EVENT,      // 4
  KEY_TOP_MODE_DN_EVENT,          // 5
  KEY_SELJUNG_UPDN_EVENT,
  KEY_TOP_MENU_CHANGE_EVENT,
  KEY_SET_MODE_DUMMY_EVENT,
  KEY_CANCEL_EVENT,
};

typedef struct _NAVI_BIT {
  uint16_t system_setup : 1;  // 0:main 1:setup
  uint16_t sub : 4;
  uint16_t item : 4;
} NAVI_BIT;

#define CHANNEL_COUNT 6

typedef struct {
  uint32_t rising_time;
  uint32_t pulse_width;
  uint8_t is_rising_captured;
} PulseCapture_t;

typedef enum { DIR_NEUTRAL = 0, DIR_LEFT, DIR_RIGHT } Direction;

typedef enum { LINEAR_NEUTRAL = 0, LINEAR_FORWARD, LINEAR_BACKWARD } LinearDirection;

#include <cstdarg>
#include <string>

inline std::string format(const char* fmt, ...) {
  int size = 512;
  char* buffer = 0;
  buffer = new char[size];
  va_list vl;
  va_start(vl, fmt);
  int nsize = vsnprintf(buffer, size, fmt, vl);
  if (size <= nsize) {  // fail delete buffer and try again
    delete[] buffer;
    buffer = 0;
    buffer = new char[nsize + 1];  //+1 for /0
    nsize = vsnprintf(buffer, size, fmt, vl);
  }
  std::string ret(buffer);
  va_end(vl);
  delete[] buffer;
  return ret;
}

#endif
