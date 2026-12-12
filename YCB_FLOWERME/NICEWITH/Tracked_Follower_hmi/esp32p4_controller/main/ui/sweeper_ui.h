/*
 * sweeper_ui.h
 * ─────────────────────────────────────────────────────────────
 *  청소차 자율추종 LVGL v8 대시보드 — SweeperUI 클래스 선언
 *  보드 : JC1060P470C_I_W  (ESP32-P4 + 1024×600 MIPI-DSI)
 *
 *  사용법 (main.cpp 측):
 *    1. bsp_display_lock(0) 안에서 g_ui.init(can_ok) 호출
 *    2. lv_timer 콜백 (LVGL 태스크) 에서 g_ui.update(snapshot) 호출
 *    3. 추가 잠금 불필요 — 항상 LVGL 태스크 컨텍스트에서 실행
 * ─────────────────────────────────────────────────────────────
 */
#pragma once
#include "../uwb_geometry.h"
#include "../espnow/sweeper_espnow.h"
#include "lvgl.h"
#include <atomic>

/* ═══════════════════════════════════════════════════════════
 *  로봇 상태 열거형  (main.cpp / sweeper_ui.cpp 공유)
 * ═══════════════════════════════════════════════════════════ */
typedef enum {
    S_IDLE   = 0,   /* 대기                   */
    S_FOLLOW,       /* 전진 추종              */
    S_ALIGN,        /* 제자리 정렬            */
    S_NEAR,         /* 근접 정지              */
    S_TURN_L,       /* 좌회전                 */
    S_TURN_R,       /* 우회전                 */
    S_ESTOP,        /* 비상정지               */
    S_NOSIG,        /* UWB 신호 없음          */
    S_MAN_FWD,
    S_MAN_REV,
    S_MAN_LEFT,
    S_MAN_RIGHT,
} robot_state_t;

typedef enum {
    CMD_NONE = 0,
    CMD_ESTOP,
    CMD_FOLLOW_START,
    CMD_STOP,
    CMD_FORWARD,
    CMD_REVERSE,
    CMD_LEFT,
    CMD_RIGHT,
    CMD_SETTINGS,
    CMD_TAP_FORWARD, CMD_TAP_REVERSE, CMD_TAP_LEFT, CMD_TAP_RIGHT,
    CMD_FORWARD_LEFT, CMD_FORWARD_RIGHT, CMD_REVERSE_LEFT, CMD_REVERSE_RIGHT,
} control_cmd_t;

/* ═══════════════════════════════════════════════════════════
 *  공유 데이터 구조체  (RTOS 태스크 ↔ LVGL 타이머)
 * ═══════════════════════════════════════════════════════════ */
typedef struct {
    int16_t       dL, dR;    /* UWB 좌/우 거리 (cm)          */
    uint8_t       mask;      /* 앵커 유효 비트 (bit0=L, 1=R) */
    int16_t       tag_distance_cm[4]; /* Raw tag ranges A0..A3; not control-filtered */
    uint8_t       tag_anchor_mask;    /* Fresh tag range bits, separate from control mask */
    uint8_t       tag_packet_version;
    float target_distance_cm, target_angle_deg;
    float target_distance_error_cm, target_angle_error_deg;
    bool target_pose_valid;
    float uwb_distance_cm;       /* Kalman estimate of A2-to-TAG slant distance */
    float uwb_angle_deg;
    bool uwb_pose_valid;
    bool uwb_pose_estimated;     /* Two fresh anchors, bounded by last complete fix */
    bool target_pose_corrected;
    bool target_ranges_held;
    bool target_geometry_shadow; /* direction line: branch selected by history */
    bool target_range_pair_error; /* filtered A0/A1 fail circle geometry */
    UwbGeometry::ProjectionStatus tag_projection_status;
    uint16_t      tag_adc0, tag_adc1; /* Tag ADC raw (GPIO35/36) */
    int16_t       sL, sR;    /* 좌/우 모터 목표 RPM (-2500~+2500) */
    int16_t       can_command_left;  /* actual 0x701 command, 10 = 1% */
    int16_t       can_command_right; /* actual 0x701 command, 10 = 1% */
    robot_state_t state;
    bool          can_ok;
    bool          can_rx_ok;             /* fresh STM32 0x5B8 response */
    uint16_t      can_voltage_decivolts; /* battery voltage in 0.1 V */
    uint16_t      can_current_deciamps;  /* battery current in 0.1 A */
    uint16_t      can_rx_age_ms;
    int16_t       can_motor1_rpm;
    int16_t       can_motor2_rpm;
    bool          can_brake_applied; // Driver-reported relay command
    bool          can_emergency;
    bool          gpio_emergency;
    bool          uart_command_valid;
    uint8_t       uart_command_type; /* 1=M motor, 2=D distance */
    int16_t       uart_command_left;
    int16_t       uart_command_right;
    uint8_t       uart_command_mask;
    bool          uart_command_enable;
    bool          follow_enabled;
    uint8_t       lift_bits;  /* Queued 0x701 data[6]: up=0x08, down=0x10 */
    bool          lidar_ok;
    uint16_t      lidar_distance_mm[36]; /* 10-degree sectors, 0 = no data */
    uint8_t       lidar_confidence[36];
    uint16_t      lidar_nearest_mm;
    int16_t       lidar_nearest_angle_deg;
    bool          lidar_person_locked;       /* LiDAR-only raw cluster track */
    bool          lidar_target_locked;       /* UWB-associated person cluster */
    bool          lidar_bridge_active;       /* LiDAR is temporarily driving FOLLOW */
    uint16_t      lidar_target_distance_mm;  /* tag-equivalent corrected distance */
    int16_t       lidar_target_angle_deg;
    uint16_t      lidar_person_distance_mm;  /* raw LiDAR person-cluster distance */
    int16_t       lidar_person_angle_deg;    /* raw LiDAR person-cluster angle */
    uint16_t      lidar_target_age_ms;
    uint16_t      remote_age_ms;       /* Last Tag ESP-NOW packet age */
    uint8_t       remote_keys;         /* F/R/L/R/STOP/ESTOP bits */
    int8_t        remote_rssi;
} robot_t;

/* ═══════════════════════════════════════════════════════════
 *  SweeperUI
 *
 *  LVGL 대시보드 위젯 전체를 캡슐화.
 *  생성/갱신 메서드만 외부에 공개하고 모든 핸들은 private.
 * ═══════════════════════════════════════════════════════════ */
class SweeperUI {
public:
    SweeperUI()  = default;
    ~SweeperUI() = default;

    /**
     * @brief LVGL 위젯 전체 생성 및 초기 레이아웃 구성
     *        반드시 bsp_display_lock() 내에서 호출
     * @param can_ok  CAN 초기화 성공 여부 (우측 패널 상태 표시)
     */
    void init(bool can_ok = false);

    /**
     * @brief 로봇 상태로 전체 위젯 값 갱신
     *        LVGL 타이머 콜백(LVGL 태스크 컨텍스트)에서만 호출
     * @param d  갱신할 로봇 상태 스냅샷 (const 참조)
     */
    void update(const robot_t &d);

    /** Return and clear the latest HMI control command. */
    static control_cmd_t takeCommand();
    static bool touchPoints(const uint16_t *x, const uint16_t *y, uint8_t count);
    static unsigned liftKeys();
    static void loadSettings();
    static float settingValue(int index);
    static float steeringStartAngleDeg();
    static int tagStopWaitMs();
    static UwbGeometry::Installation anchorInstallation();
    static bool takeAnchorMeasurementRequest();
    static void anchorMeasurementStatus(const ac_packet_t &packet, const char *status);
    static bool setFollowTurnRpm(float rpm);
    static bool setFollowSimulatorSettings(float max_speed_m_s,
                                           float stop_distance_mm,
                                           float max_estimate_distance_m,
                                           float near_speed_m_s,
                                           float decel_time_s,
                                           float accel_time_s,
                                           float turn_gain,
                                           float turn_pwm_percent);

    /* ── 상태 → 표현 변환 유틸리티 (외부 사용 가능) ────── */
    static lv_color_t  stateColor(robot_state_t s);  /* 상태별 강조 색       */
    static const char *stateText (robot_state_t s);  /* 상태 문자열          */
    static const char *stateSym  (robot_state_t s);  /* LVGL 방향 심볼       */

private:
    static void buttonEvent(lv_event_t *e);
    static void manualButtonEvent(lv_event_t *e);
    static void vehicleDrawEvent(lv_event_t *e);
    static std::atomic<control_cmd_t> s_pending_cmd;
    /* ── 헤더 ──────────────────────── */
    lv_obj_t *m_led_l    = nullptr;
    lv_obj_t *m_led_r    = nullptr;
    lv_obj_t *m_badge    = nullptr;

    /* ── 좌측 패널 : UWB SENSOR ───── */
    lv_obj_t *m_arc_l    = nullptr;
    lv_obj_t *m_arc_r    = nullptr;
    lv_obj_t *m_val_dl   = nullptr;
    lv_obj_t *m_val_dr   = nullptr;
    lv_obj_t *m_tag_distance = nullptr;
    lv_obj_t *m_tag_angle = nullptr;
    int64_t m_pose_display_us = 0;
    float m_pose_display_distance = 0;
    float m_pose_display_angle = 0;

    /* ── 중앙 패널 : HEADING ────────── */
    lv_obj_t *m_arrow    = nullptr;
    lv_obj_t *m_dir_txt  = nullptr;
    lv_obj_t *m_avg_val  = nullptr;
    lv_obj_t *m_diff_val = nullptr;
    lv_obj_t *m_dir_target = nullptr;
    lv_point_t m_dir_target_center = {-1, -1};
    lv_obj_t *m_dir_line = nullptr;
    lv_point_precise_t m_dir_line_points[2] = {};
    lv_obj_t *m_lidar_person_marker = nullptr;
    lv_obj_t *m_lidar_person_info = nullptr;
    bool m_lidar_person_value_valid = false;
    uint16_t m_lidar_person_distance_cm = 0;
    int16_t m_lidar_person_angle_deg = 0;
    bool m_uwb_value_valid = false;
    uint16_t m_uwb_distance_cm = 0;
    int16_t m_uwb_angle_deg = 0;
    bool m_lidar_bridge_value_valid = false;
    uint16_t m_lidar_bridge_distance_cm = 0;
    int16_t m_lidar_bridge_angle_deg = 0;
    lv_obj_t *m_vehicle = nullptr;
    lv_obj_t *m_vehicle_info = nullptr;
    int16_t m_vehicle_angle_tenths = 0;
    lv_obj_t *m_tag_remote = nullptr;
    lv_obj_t *m_tag_status_canvas = nullptr;
    const char *m_tag_status_text = nullptr;
    lv_obj_t *m_tag_a2_distance = nullptr;
    lv_obj_t *m_lidar_points[36] = {};
    lv_obj_t *m_lidar_rays[36] = {};
    lv_point_precise_t m_lidar_ray_points[36][2] = {};
    lv_obj_t *m_lidar_range_lines[2] = {};
    lv_point_precise_t m_lidar_range_line_points[2][2] = {};

    /* Main-screen telemetry and drive-state widgets. */
    lv_obj_t *m_battery_card = nullptr;
    lv_obj_t *m_battery_bar = nullptr;
    lv_obj_t *m_battery_voltage = nullptr;
    lv_obj_t *m_brake_status = nullptr;
    int m_brake_visual_state = -1;
    lv_obj_t *m_drive_card = nullptr;
    lv_obj_t *m_lift_buttons[2] = {};
    int m_lift_visual = -1;
    lv_obj_t *m_drive_distance = nullptr;
    lv_obj_t *m_drive_status = nullptr;
    lv_obj_t *m_pose_quality = nullptr;
    int8_t    m_follow_mode_value = -1;
    lv_obj_t *m_drive_l_pwm = nullptr;
    lv_obj_t *m_drive_r_pwm = nullptr;
    lv_obj_t *m_drive_m1_rpm = nullptr;
    lv_obj_t *m_estop_popup = nullptr;
    lv_obj_t *m_estop_source = nullptr;
    int8_t    m_follow_visual = -1;
    bool      m_rpm_visual_initialized = false;
    bool      m_rpm_visual_valid = false;
    int16_t   m_rpm_visual_m1 = 0;
    int16_t   m_rpm_visual_m2 = 0;
    bool      m_estop_visual_visible = false;
    int8_t    m_estop_visual_source = -1;
    bool      m_battery_visual_initialized = false;
    bool      m_battery_visual_valid = false;
    bool      m_battery_visual_low_voltage = false;
    uint16_t  m_battery_visual_voltage = 0;
    uint8_t   m_battery_visual_soc = 0;

    /* ── 하단 로그 바 ───────────────── */
    lv_obj_t *m_log      = nullptr;
    lv_obj_t *m_btn_follow = nullptr;
    lv_obj_t *m_lbl_follow = nullptr;
    lv_obj_t *m_icon_follow = nullptr;
};
