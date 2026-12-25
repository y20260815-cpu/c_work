/*
 * ============================================================
 *  main.cpp  —  ESP32-P4 청소차 자율추종 컨트롤러  (ESP-IDF v5.x)
 *
 *  환경  : ESP-IDF v5.x + LVGL v8 + BSP (JC1060P470C_I_W)
 *  보드  : JC1060P470C_I_W  (ESP32-P4 v1.x + 1024×600 MIPI-DSI)
 *
 *  클래스 구조
 *    ui/sweeper_ui     — LVGL v8 대시보드  (robot_t, robot_state_t 포함)
 *    can/sweeper_can   — TWAI 드라이브/E-STOP 송신
 *    uart/sweeper_uart — A0 앵커 UART 수신 & 파싱
 *
 *  main.cpp 담당
 *    - 추종 알고리즘 (calc_drive)
 *    - robot_task (FreeRTOS, Core 1)
 *    - app_main   (초기화 + LVGL 타이머 등록)
 * ============================================================
 */

#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <algorithm>
#include <cstring>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#include "nvs_flash.h"
#include "nvs.h"
extern "C" {
#include "esp_hosted_ota.h"
}

#include "bsp/esp-bsp.h"
#include "Buzzer.hpp"

#include "ui/sweeper_ui.h"      /* robot_t, robot_state_t, SweeperUI  */
#include "ota_update.h"
#include "can/sweeper_can.h"    /* SweeperCan                          */
#include "can/drive_timing.h"
#include "can/jerk_limited_ramp.h"
#include "manual_input.h"
#include "InputManager.hpp"
#include "remote_drive.h"
#include "follow_startup.h"
#include "follow_filter.h"
#include "uwb_geometry.h"
#include "uwb_pair_tracking.h"
#include "uwb_kalman.h"
#include "uwb_ranging.h"
#include "follow_stop.h"
#include "follow_turn_limit.h"
#include "follow_steering.h"
#include <atomic>
#include "follow_direction.h"
#include "uart/sweeper_uart.h"  /* SweeperUart, SweeperUart::Frame     */
#include "lidar/lidar.h"
#include "camera/camera_vision.h"
#include "pedestrian_detect.hpp"
#include "human_face_detect.hpp"
#include "espnow/sweeper_espnow.h"

static const char *TAG = "sweeper";
static uint8_t g_cir_source_mac[6] = {};
static bool g_cir_source_valid = false;
static esp_reset_reason_t g_boot_reset_reason = ESP_RST_UNKNOWN;

static const char *reset_reason_text(esp_reset_reason_t reason)
{
    switch (reason) {
    case ESP_RST_POWERON:  return "POWERON";
    case ESP_RST_EXT:      return "EXTERNAL";
    case ESP_RST_SW:       return "SOFTWARE";
    case ESP_RST_PANIC:    return "PANIC";
    case ESP_RST_INT_WDT:  return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT:      return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP:return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO:     return "SDIO";
    default:               return "UNKNOWN";
    }
}

/* ════════════════════════════════════════════════════════════
 *  핀 / 포트 상수
 * ════════════════════════════════════════════════════════════ */
#define UART_RX_GPIO    45          /* Legacy UART input only; GPIO46 is PCA9555 SCL. */
#define CAN_TX_GPIO     32          /* Actual board wiring -> CAN transceiver TXD */
#define CAN_RX_GPIO     33          /* Actual board wiring <- CAN transceiver RXD */
#define LIDAR_RX_GPIO    2          /* GPIO2_LIDAR_RXD: LD06 TXD -> P4 UART RX */
#define LIDAR_PWM_GPIO   1          /* GPIO1_PWM: P4 PWM -> LD06 PWM */

/* ════════════════════════════════════════════════════════════
 *  추종 파라미터
 * ════════════════════════════════════════════════════════════ */
#define FOLLOW_DIST     100     /* cm : 이 거리 초과 → 전진        */
#define STOP_DIST       20      /* cm : 테스트 목표 도달 정지      */
#define MAX_DIST        250     /* cm : 최고속 포화 거리            */
#define MOTOR_RPM_PER_MPS 2500.0f  /* 1.0 m/s = 2500 rpm = CAN 1000 */
#define MOTOR_MAX_RPM     2500
#define CAN_COMMAND_MAX   1000
#define SPD_INPLACE_RPM    500
#define TURN_K          12      /* 조향 게인 (speed/cm)             */
#define DIFF_DZ         5       /* 방향 데드존 (cm)                 */
#define DATA_TO_MS       300    /* Legacy UART timeout and diagnostic freshness */
#define UWB_HOLD_TO_MS   300    /* Range-only dropout: retain the last command */
#define UWB_LOSS_TO_MS   800    /* Then decelerate to zero by this deadline */
#define LIDAR_BRIDGE_TO_MS 1000 /* Maximum UWB-shadow bridge after last UWB seed */
#define LIDAR_TARGET_AGE_MS 500 /* Allow short body/leg occlusion without dropping PERSON */
#define LIDAR_BRIDGE_SPEED_PERCENT 40

/* ════════════════════════════════════════════════════════════
 *  전역 인스턴스
 * ════════════════════════════════════════════════════════════ */
#define MONITOR_MS      500
#define MANUAL_SPD      300

/* ════════════════════════════════════════════════════════════
 *  ADS1115 아날로그 입력(pAN0~3) 정규화 범위: raw count → 0.00~1.00
 * ════════════════════════════════════════════════════════════ */
#define ADC_THROTTLE_RAW_LOW   8000   /* pAN1(AIN1): 운반차 쓰로틀 레버 raw 하한 */
#define ADC_THROTTLE_RAW_HIGH  30000  /* pAN1(AIN1): 운반차 쓰로틀 레버 raw 상한 */
#define ADC_DEFAULT_RAW_LOW    1000   /* pAN0/pAN2/pAN3(AIN0,2,3) raw 하한      */
#define ADC_DEFAULT_RAW_HIGH   30000  /* pAN0/pAN2/pAN3(AIN0,2,3) raw 상한      */
#define PCA_ESTOP_NORMAL_MASK  0x10   /* PCA9555 IN4: NC 비상정지, high=정상 / low=비상정지 */
#define ESTOP_CLEAR_CONFIRM_US 300000LL

static SweeperCan        g_can;
static LiftControl       g_lift;
static SweeperUart       g_uart;
static SweeperUI         g_ui;
static Lidar             g_lidar;
static CameraVision      g_camera;
static SweeperEspNow     g_espnow;

static robot_t           g_bot  = { .state = S_IDLE };
static SemaphoreHandle_t g_lock = NULL;
static bool              g_follow_enabled = false;
static ManualJog g_manual_jog;
static int64_t g_last_complete_ranges_us = 0;
static bool g_range_sample_substituted = false;
static bool g_raw_shadow_crossed = false;
static bool g_raw_balance_valid = false;
static float g_previous_raw_balance = 0.0f;
static float g_previous_raw_left = 0.0f;
static float g_previous_raw_right = 0.0f;
static float g_previous_raw_balance_delta = 0.0f;
static bool g_jog_force_zero = false;
static bool g_manual_stop_pending = false;
static bool g_drive_follow_timing = false;
static bool              g_remote_estop_latched = false;
static UwbKalman::ConstantVelocity g_range_kalman_a0;
static UwbKalman::ConstantVelocity g_range_kalman_a1;
static UwbKalman::Angle g_angle_kalman;
static bool              g_usb_serial_ready = false;
/* USB Serial/JTAG console command decoder. The same M/D line format is
   accepted here and on the product UART1 input (GPIO45). */
static SweeperUart::Frame poll_usb_console()
{
    static char line[64] = {};
    static size_t index = 0;
    SweeperUart::Frame result;
    if (!g_usb_serial_ready) return result;
    uint8_t bytes[64];
    const int count = usb_serial_jtag_read_bytes(bytes, sizeof(bytes), 0);
    if (count <= 0) return result;

    for (int i = 0; i < count; ++i) {
        const uint8_t ch = bytes[i];
        if (ch == '\n') {
            line[index] = '\0';
            SweeperUart::Frame parsed;
            if (SweeperUart::parseLine(line, parsed)) result = parsed;
            index = 0;
        } else if (ch != '\r') {
            if (index < sizeof(line) - 1) line[index++] = (char)ch;
            else index = 0;
        }
    }
    return result;
}

static int64_t g_last_valid_ranges_us = 0;
static int16_t g_display_range_l = 0, g_display_range_r = 0;
static UwbGeometry::Ranges g_last_geometry_pair{0,0,false,false};
static int64_t g_last_geometry_pair_us = 0;
static bool g_range_pair_error = false;
static std::atomic_bool g_uwb_filter_reset{false};
static std::atomic_bool g_follow_control_reset{false};
static std::atomic<int64_t> g_lidar_target_update_us{0};
static std::atomic_bool g_lidar_reverse_blocked{false};
static bool g_uwb_geometry_shadow=false;
static UwbGeometry::PlanarPose g_projected_pose;
static UwbRanging::Estimator g_ranging;
static int g_pair_command_ceiling = 0;
static UwbGeometry::Installation g_projected_installation;
static bool g_three_anchor_source = false;
static bool g_anchor_measurement_active = false;
static int64_t g_projected_pose_us = 0;
static UwbGeometry::ProjectionStatus g_projection_status =
    UwbGeometry::ProjectionStatus::MissingRanges;
static float g_projection_residual_cm = 0;
static float g_projection_pair_scale = 1;
static float g_input_a2_cm = 0;
static bool g_projected_pose_new = false;
static bool g_projected_angle_held = false;
static bool g_range_measurement_new = false;
static uint32_t g_range_measurements = 0, g_range_repeats = 0;

static std::atomic<int64_t> g_front_person_frame_us{0};
static std::atomic_bool g_pair_front_confirmed{false};
static constexpr int64_t kCameraDetectionMaxAgeUs = 500000;
static constexpr int64_t kPairDropoutHoldUs = 300000;
static TaskHandle_t g_camera_detection_task = nullptr;
static std::atomic_bool g_camera_detection_busy{false};
static uint16_t *g_detection_pixels = nullptr;
static constexpr uint32_t kDetectionWidth = 448, kDetectionHeight = 254;
static uint32_t g_detection_source_width = 0, g_detection_source_height = 0;
static int64_t g_detection_frame_us = 0;
static portMUX_TYPE g_detection_result_lock = portMUX_INITIALIZER_UNLOCKED;
static SweeperUI::PersonBox g_detection_boxes[8];
static size_t g_detection_count = 0;

static void camera_detection_worker(void *)
{
    PedestrianDetect detector;
    detector.set_score_thr(0.55f);
    HumanFaceDetect face_detector(HumanFaceDetect::MSRMNP_S8_V1);
    face_detector.set_score_thr(0.45f, 1);
    int64_t last_report_us = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const int64_t inference_start_us = esp_timer_get_time();
        dl::image::img_t image = {
            .data = g_detection_pixels,
            .width = kDetectionWidth,
            .height = kDetectionHeight,
            .pix_type = dl::image::DL_IMAGE_PIX_TYPE_RGB565LE,
        };
        SweeperUI::PersonBox boxes[8];
        size_t count = 0;
        auto collect_boxes = [&](const auto &detections) {
            for (const auto &detection : detections) {
                if (count == sizeof(boxes) / sizeof(boxes[0])) break;
                const int width = g_detection_source_width;
                const int height = g_detection_source_height;
                boxes[count++] = {
                    detection.box[0] * width / int(kDetectionWidth),
                    detection.box[1] * height / int(kDetectionHeight),
                    detection.box[2] * width / int(kDetectionWidth),
                    detection.box[3] * height / int(kDetectionHeight),
                };
            }
        };
        if (SweeperUI::cameraEnabled()) {
            collect_boxes(detector.run(image));
            if (count == 0 && SweeperUI::cameraEnabled())
                collect_boxes(face_detector.run(image));
        }
        if (!SweeperUI::cameraEnabled()) count = 0;
        portENTER_CRITICAL(&g_detection_result_lock);
        std::copy_n(boxes, count, g_detection_boxes);
        g_detection_count = count;
        g_front_person_frame_us.store(count > 0 ? g_detection_frame_us : 0);
        portEXIT_CRITICAL(&g_detection_result_lock);
        const int64_t finished_us = esp_timer_get_time();
        if (!last_report_us || finished_us - last_report_us >= 5000000) {
            ESP_LOGI("CAMERA", "Detection: %u candidates, %lld ms",
                     static_cast<unsigned>(count),
                     static_cast<long long>((finished_us - inference_start_us) / 1000));
            last_report_us = finished_us;
        }
        g_camera_detection_busy.store(false);
    }
}

static void camera_frame_handler(const uint16_t *rgb565, uint32_t width,
                                 uint32_t height, void *)
{
    if (!SweeperUI::cameraEnabled()) {
        g_front_person_frame_us.store(0);
        return;
    }
    static int64_t next_preview_us = 0;
    static int64_t next_detection_us = 0;
    static int64_t preview_report_us = 0;
    static unsigned preview_frames = 0;
    const int64_t now = esp_timer_get_time();
    if (now >= next_detection_us && g_camera_detection_task &&
        !g_camera_detection_busy.exchange(true)) {
        next_detection_us = now + 125000;
        uint32_t source_x[kDetectionWidth];
        for (uint32_t x = 0; x < kDetectionWidth; ++x) {
            source_x[x] = x * width / kDetectionWidth;
        }
        for (uint32_t y = 0; y < kDetectionHeight; ++y) {
            const auto *row = rgb565 + (y * height / kDetectionHeight) * width;
            for (uint32_t x = 0; x < kDetectionWidth; ++x) {
                g_detection_pixels[y * kDetectionWidth + x] = row[source_x[x]];
            }
        }
        g_detection_source_width = width;
        g_detection_source_height = height;
        g_detection_frame_us = now;
        xTaskNotifyGive(g_camera_detection_task);
    }

    if (now < next_preview_us) return;
    constexpr int64_t preview_period_us = 1000000 / 24;
    if (now - next_preview_us >= preview_period_us) next_preview_us = now;
    next_preview_us += preview_period_us;
    SweeperUI::PersonBox boxes[8];
    size_t count = 0;
    portENTER_CRITICAL(&g_detection_result_lock);
    const int64_t frame_us = g_front_person_frame_us.load();
    if (frame_us > 0 && now - frame_us <= kCameraDetectionMaxAgeUs) {
        count = g_detection_count;
        std::copy_n(g_detection_boxes, count, boxes);
    }
    portEXIT_CRITICAL(&g_detection_result_lock);
    static int64_t last_camera_perf_log_us = 0;
    const int64_t prepare_start_us = esp_timer_get_time();
    if (!g_ui.prepareCameraFrame(rgb565, width, height, boxes, count)) return;
    const int64_t prepare_duration_us = esp_timer_get_time() - prepare_start_us;
    const int64_t lock_start_us = esp_timer_get_time();
    if (!bsp_display_lock(5)) return;
    const int64_t lock_wait_us = esp_timer_get_time() - lock_start_us;
    g_ui.commitCameraFrame();
    if (!preview_report_us) {
        preview_report_us = now;
    } else {
        ++preview_frames;
        if (now - preview_report_us >= 1000000) {
            const unsigned fps = (preview_frames * 1000000LL +
                                  (now - preview_report_us) / 2) / (now - preview_report_us);
            g_ui.updateCameraFps(fps);
            preview_report_us = now;
            preview_frames = 0;
        }
    }
    bsp_display_unlock();
    const int64_t camera_done_us = esp_timer_get_time();
    if ((prepare_duration_us >= 12000 || lock_wait_us >= 3000) &&
        camera_done_us - last_camera_perf_log_us >= 1000000) {
        ESP_LOGW("UI_PERF", "camera preview prep=%lld ms display-lock-wait=%lld ms",
                 static_cast<long long>(prepare_duration_us / 1000),
                 static_cast<long long>(lock_wait_us / 1000));
        last_camera_perf_log_us = camera_done_us;
    }
}

static uint8_t process_projected_ranges(const TagRemoteProtocol::Sample &sample,
                                       int64_t received_us,
                                       int16_t &left, int16_t &right)
{
    const int64_t now = esp_timer_get_time();
    const auto previous_projection_status = g_projection_status;
    const auto installation = SweeperUI::anchorInstallation();
    const bool restart = g_uwb_filter_reset.exchange(false);
    if (!g_three_anchor_source || restart) g_ranging.reset();
    const auto &result = g_ranging.update(sample, received_us, now, installation,
        SweeperUI::settingValue(16), SweeperUI::settingValue(17));
    if (result.reset) {
        g_range_kalman_a0.reset(); g_range_kalman_a1.reset();
        g_angle_kalman.reset();
        g_pair_command_ceiling = 0;
        g_last_complete_ranges_us = g_last_valid_ranges_us = 0;
        g_last_geometry_pair = {0,0,false,false};
        g_last_geometry_pair_us = 0;
        g_raw_shadow_crossed = g_raw_balance_valid = g_uwb_geometry_shadow = false;
    }
    g_projected_installation = installation;
    g_three_anchor_source = true;
    g_range_measurement_new = result.new_measurement;
    g_range_measurements = g_ranging.measurements();
    g_range_repeats = g_ranging.repeats();
    g_range_sample_substituted = result.held;
    g_input_a2_cm = result.ranges_cm[2];
    g_range_pair_error = false;
    g_projection_status = result.pose.status;
    g_projection_residual_cm = result.extracted.max_residual_cm;
    g_projection_pair_scale = result.extracted.pair_scale;
    g_projected_pose = result.pose;
    g_projected_pose_new = result.pose_updated;
    g_projected_angle_held = result.angle_held;
    g_projected_pose_us = result.pose.valid ? result.sampled_us : 0;
    g_last_complete_ranges_us = g_projected_pose_us;
    if (result.pose.valid && !result.angle_held)
        g_last_valid_ranges_us = result.sampled_us;
    if (g_projection_status != previous_projection_status) {
        ESP_LOGI("UWB_POSE", "state=%s raw_mask=0x%02X complete_age_ms=%lld",
                 UwbGeometry::projectionStatusText(g_projection_status), result.raw_mask,
                 result.sampled_us > 0 ? (long long)((now-result.sampled_us)/1000) : -1LL);
    }
    left = g_display_range_l = (int16_t)result.ranges_cm[0];
    right = g_display_range_r = (int16_t)result.ranges_cm[1];
    return g_projected_pose.valid ? 3 : 0;
}

static uint8_t valid_range_mask(uint8_t mask, int left, int right) {
    if (left <= 0) mask &= ~1u;
    if (right <= 0) mask &= ~2u;
    return mask;
}

static uint8_t filter_uwb_ranges(int16_t raw_l, int16_t raw_r, uint8_t mask,
                              int16_t &filtered_l, int16_t &filtered_r)
{
    const int64_t now = esp_timer_get_time();
    const float baseline = SweeperUI::anchorInstallation().baseline_cm;
    if (g_three_anchor_source) {
        g_three_anchor_source = false;
        g_uwb_filter_reset.store(true);
    }
    const uint8_t raw_valid_mask=valid_range_mask(mask,raw_l,raw_r);
    if (g_uwb_filter_reset.exchange(false)) {
        g_range_kalman_a0.reset();g_range_kalman_a1.reset();g_angle_kalman.reset();
        g_last_valid_ranges_us = 0;
        g_last_complete_ranges_us=0;g_range_sample_substituted=false;
        g_range_pair_error=false;
        g_raw_shadow_crossed=false;g_raw_balance_valid=false;
        g_previous_raw_left=g_previous_raw_right=0.0f;
        g_previous_raw_balance_delta=0.0f;
        g_display_range_l = g_display_range_r = 0;
        g_last_geometry_pair={0,0,false,false};g_last_geometry_pair_us=0;
    }
    if(raw_valid_mask==3)g_last_complete_ranges_us=now;

    // Signal processing order is deliberately fixed: independent Kalman
    // filters first, then pair geometry, then the bearing Kalman in
    // update_target_pose(). No median or EWMA stage remains in this path.
    const float kRangeMeasurementStdCm=std::clamp(
        SweeperUI::settingValue(16),5.0f,100.0f);
    const float kRangeAccelerationStdCmS2=std::clamp(
        SweeperUI::settingValue(17),5.0f,300.0f);
    if(raw_valid_mask&1)g_range_kalman_a0.update(
        raw_l,now,kRangeMeasurementStdCm,kRangeAccelerationStdCmS2);
    else if(g_range_kalman_a0.ready())g_range_kalman_a0.predict(
        now,kRangeAccelerationStdCmS2);
    if(raw_valid_mask&2)g_range_kalman_a1.update(
        raw_r,now,kRangeMeasurementStdCm,kRangeAccelerationStdCmS2);
    else if(g_range_kalman_a1.ready())g_range_kalman_a1.predict(
        now,kRangeAccelerationStdCmS2);

    const bool both_filtered=g_range_kalman_a0.ready()&&g_range_kalman_a1.ready();
    const float kalman_l=both_filtered?g_range_kalman_a0.value():0.0f;
    const float kalman_r=both_filtered?g_range_kalman_a1.value():0.0f;
    const auto pair=both_filtered
        ?UwbGeometry::reconcile(kalman_l,kalman_r,baseline,3)
        :UwbGeometry::Ranges{kalman_l,kalman_r,false,false};
    const bool missing=raw_valid_mask!=3;
    g_range_pair_error=!missing&&!pair.valid;
    if(!missing&&pair.valid){
        // Shadow crossing classification also uses only Kalman-filtered
        // distances. Interpolation catches a strip crossed between packets.
        const float balance=UwbGeometry::branchBalance(pair.left,pair.right,baseline);
        if(std::isfinite(balance)){
            const float band=UwbGeometry::kAmbiguityErrorMultiplier*
                UwbGeometry::kDw3000RangeErrorCm;
            bool crossed=fabsf(balance)<=band;
            if(g_raw_balance_valid){
                for(int i=1;i<8&&!crossed;++i){
                    const float t=i/8.0f;
                    const float il=g_previous_raw_left+(pair.left-g_previous_raw_left)*t;
                    const float ir=g_previous_raw_right+(pair.right-g_previous_raw_right)*t;
                    const float ib=UwbGeometry::branchBalance(il,ir,baseline);
                    crossed=std::isfinite(ib)&&fabsf(ib)<=band;
                }
                crossed=crossed||
                    (g_previous_raw_balance*balance<0.0f&&
                     fabsf(g_previous_raw_balance)>band&&fabsf(balance)>band);
                const float magnitude_delta=fabsf(balance)-fabsf(g_previous_raw_balance);
                crossed=crossed||
                    (g_previous_raw_balance_delta<0.0f&&magnitude_delta>0.0f&&
                     fabsf(g_previous_raw_balance)<=band);
                g_previous_raw_balance_delta=magnitude_delta;
            }
            if(crossed)g_raw_shadow_crossed=true;
            g_previous_raw_balance=balance;g_raw_balance_valid=true;
            g_previous_raw_left=pair.left;g_previous_raw_right=pair.right;
        }
        g_last_geometry_pair=pair;g_last_geometry_pair_us=now;
        g_range_sample_substituted=false;
        g_last_valid_ranges_us=now;
        filtered_l=g_display_range_l=(int16_t)lroundf(pair.left);
        filtered_r=g_display_range_r=(int16_t)lroundf(pair.right);
        return 3;
    }

    // A missing sensor or an impossible filtered pair may briefly use the
    // last valid geometry. Repeated missing data still reaches the existing
    // 500 ms motor stop; pair errors expire after 300 ms.
    const int64_t hold_limit_us=missing?UWB_LOSS_TO_MS*1000LL:300000LL;
    const bool can_hold=g_last_geometry_pair.valid&&now>=g_last_geometry_pair_us&&
        now-g_last_geometry_pair_us<=hold_limit_us;
    if(can_hold){
        g_range_sample_substituted=true;
        filtered_l=g_display_range_l=(int16_t)lroundf(g_last_geometry_pair.left);
        filtered_r=g_display_range_r=(int16_t)lroundf(g_last_geometry_pair.right);
        return 3;
    }
    g_range_sample_substituted=false;
    filtered_l=filtered_r=0;
    return 0;
}

static bool simulation_enabled()
{
    /* Browser simulation is detected from USB Serial frames. The former menu
       switch is now the automatic-follow inner-wheel percentage. */
    return false;
}

static void write_serial_response(bool via_usb, const char *line)
{
    if (via_usb) {
        printf("%s", line);
        fflush(stdout);
    } else {
        g_uart.writeLine(line);
    }
}

/* Clamped linear map from an ADS1115 raw count to a 0.00~1.00 fraction. */
static float adc_normalize(int raw, int low, int high)
{
    if (high <= low) return 0.0f;
    const float value = float(raw - low) / float(high - low);
    return value < 0.0f ? 0.0f : value > 1.0f ? 1.0f : value;
}

static void send_follow_config(bool via_usb)
{
    char line[96];
    const float max_speed_m_s = SweeperUI::settingValue(2);
    const float stop_distance_mm = SweeperUI::settingValue(0) * 10.0f;
    snprintf(line, sizeof(line),
             "CFG,%.1f,%.0f,%.0f,%.1f,%.1f,%.1f,%.1f,%.0f\n",
             (double)max_speed_m_s, (double)stop_distance_mm,
             (double)(SweeperUI::settingValue(1) / 100.0f),
             (double)SweeperUI::settingValue(3),
             (double)SweeperUI::settingValue(4),
             (double)SweeperUI::settingValue(5),
             (double)SweeperUI::settingValue(23),
             (double)SweeperUI::settingValue(24));
    write_serial_response(via_usb, line);
    snprintf(line, sizeof(line), "GEOM,%.1f,%.1f,%.2f,%.1f,%.0f\n",
             (double)SweeperUI::anchorInstallation().baseline_cm, (double)UwbGeometry::kLongitudinalGapCm,
             (double)SweeperUI::settingValue(16), (double)SweeperUI::settingValue(17),
             (double)UwbGeometry::kAmbiguityErrorMultiplier);
    write_serial_response(via_usb, line);
    const auto installation = SweeperUI::anchorInstallation();
    snprintf(line, sizeof(line), "ANCHORCFG,%.0f,%.0f,%.0f,%.0f,%.0f,%u\n",
             (double)installation.baseline_cm, (double)installation.a0_a2_cm,
             (double)installation.a1_a2_cm, (double)installation.a2_height_cm,
             (double)installation.tag_height_cm, installation.configured ? 1u : 0u);
    write_serial_response(via_usb, line);
    snprintf(line, sizeof(line), "TURN,%.0f\n", (double)SweeperUI::settingValue(25));
    write_serial_response(via_usb, line);
}

/* Publish control/UWB state without overwriting the independently updated
 * LiDAR scan.  Whole-structure assignment caused fresh scans to disappear
 * whenever robot_ctrl committed an older snapshot. */
static void store_control_state(const robot_t &src)
{
    xSemaphoreTake(g_lock, portMAX_DELAY);
    g_bot.dL = src.dL;
    g_bot.dR = src.dR;
    g_bot.mask = src.mask;
    for (size_t i = 0; i < TagRemoteProtocol::kAnchorSlots; ++i)
        g_bot.tag_distance_cm[i] = src.tag_distance_cm[i];
    g_bot.tag_anchor_mask = src.tag_anchor_mask;
    g_bot.tag_packet_version = src.tag_packet_version;
    g_bot.uwb_two_anchor_mode = src.uwb_two_anchor_mode;
    g_bot.uwb_pair_sample_us = src.uwb_pair_sample_us;
    g_bot.target_distance_cm = src.target_distance_cm;
    g_bot.target_angle_deg = src.target_angle_deg;
    g_bot.target_distance_error_cm = src.target_distance_error_cm;
    g_bot.target_angle_error_deg = src.target_angle_error_deg;
    g_bot.target_pose_valid = src.target_pose_valid;
    g_bot.uwb_distance_cm = src.uwb_distance_cm;
    g_bot.uwb_angle_deg = src.uwb_angle_deg;
    g_bot.uwb_pose_valid = src.uwb_pose_valid;
    g_bot.uwb_pose_estimated = src.uwb_pose_estimated;
    g_bot.uwb_angle_held = src.uwb_angle_held;
    g_bot.target_ranges_held = src.target_ranges_held;
    g_bot.target_geometry_shadow = src.target_geometry_shadow;
    g_bot.target_range_pair_error = src.target_range_pair_error;
    g_bot.tag_projection_status = src.tag_projection_status;
    g_bot.target_pose_corrected = src.target_pose_corrected;
    g_bot.tag_adc0 = src.tag_adc0;
    g_bot.tag_adc1 = src.tag_adc1;
    g_bot.sL = src.sL;
    g_bot.sR = src.sR;
    g_bot.state = src.state;
    g_bot.uart_command_valid = src.uart_command_valid;
    g_bot.uart_command_type = src.uart_command_type;
    g_bot.uart_command_left = src.uart_command_left;
    g_bot.uart_command_right = src.uart_command_right;
    g_bot.uart_command_mask = src.uart_command_mask;
    g_bot.uart_command_enable = src.uart_command_enable;
    g_bot.follow_enabled = src.follow_enabled;
    g_bot.lidar_bridge_active = src.lidar_bridge_active;
    g_bot.remote_age_ms = src.remote_age_ms;
    g_bot.remote_keys = src.remote_keys;
    g_bot.remote_rssi = src.remote_rssi;
    if (OtaUpdate::requested()) {
        g_bot.sL = g_bot.sR = 0;
        g_bot.follow_enabled = false;
        g_bot.state = S_IDLE;
    }
    if (g_bot.estop_hold) {
        g_bot.sL = g_bot.sR = 0;
        g_bot.follow_enabled = false;
        g_bot.state = S_ESTOP;
    }
    xSemaphoreGive(g_lock);
}

static void limit_lidar_bridge_command(robot_t *b)
{
    if (!b->lidar_bridge_active) return;
    const int limit = MOTOR_MAX_RPM * LIDAR_BRIDGE_SPEED_PERCENT / 100;
    /* No blind in-place pivot: opposing wheel directions stop the vehicle. */
    if ((int32_t)b->sL * (int32_t)b->sR < 0) {
        b->sL = b->sR = 0;
        b->state = S_NOSIG;
        return;
    }
    b->sL = (int16_t)std::clamp((int)b->sL, 0, limit);
    b->sR = (int16_t)std::clamp((int)b->sR, 0, limit);
}

/* ════════════════════════════════════════════════════════════
 *  LVGL 타이머 콜백  (10 Hz)
 *  공유 데이터 스냅샷 → g_ui.update()
 * ════════════════════════════════════════════════════════════ */
static void lvgl_tick_cb(lv_timer_t *t)
{
    (void)t;
    static bool first_tick = true;
    static int64_t last_slow_update_log_us = 0;
    static int64_t previous_tick_us = 0;
    if (first_tick) ESP_LOGI("LCD_DIAG", "UI timer entered");
    const int64_t tick_now_us = esp_timer_get_time();
    if (previous_tick_us && tick_now_us - previous_tick_us > 75000 &&
        tick_now_us - last_slow_update_log_us >= 1000000) {
        ESP_LOGW("UI_PERF", "dashboard timer gap was %lld ms",
                 static_cast<long long>((tick_now_us - previous_tick_us) / 1000));
        last_slow_update_log_us = tick_now_us;
    }
    previous_tick_us = tick_now_us;
    robot_t snap;
    if (xSemaphoreTake(g_lock, 0) == pdTRUE) {
        snap = g_bot;
        xSemaphoreGive(g_lock);
        const InputManager::Snapshot input_state = InputManager::instance().read();
        const float throttle = input_state.adc.valid ? adc_normalize(input_state.adc.raw[1],
            ADC_THROTTLE_RAW_LOW, ADC_THROTTLE_RAW_HIGH) : 0.0f;
        const float speed_limit = input_state.adc.valid ? adc_normalize(input_state.adc.raw[2],
            ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH) : 0.0f;
        g_ui.updatePriorityInputs(input_state.direction_keys, speed_limit, throttle);
        snap.pca_input_bits = input_state.direction_keys;
        snap.pca_emergency = !input_state.pca.valid ||
                             (input_state.pca.inputs & PCA_ESTOP_NORMAL_MASK) == 0;
        snap.adc_norm1 = throttle;
        snap.adc_norm2 = speed_limit;
        // Keep CAN brake and FNR feedback updating during held touch input.
        const int64_t update_start_us = esp_timer_get_time();
        g_ui.update(snap);
        const int64_t update_duration_us = esp_timer_get_time() - update_start_us;
        const int64_t update_now_us = esp_timer_get_time();
        if (update_duration_us >= 20000 &&
            update_now_us - last_slow_update_log_us >= 1000000) {
            ESP_LOGW("UI_PERF", "dashboard update took %lld ms",
                     (long long)(update_duration_us / 1000));
            last_slow_update_log_us = update_now_us;
        }
        if (first_tick) {
            ESP_LOGI("LCD_DIAG", "UI update completed");
            first_tick = false;
        }
    }
}

static void direction_ui_tick_cb(lv_timer_t *t)
{
    (void)t;
    const InputManager::Snapshot input_state = InputManager::instance().read();
    const float throttle = input_state.adc.valid ? adc_normalize(input_state.adc.raw[1],
        ADC_THROTTLE_RAW_LOW, ADC_THROTTLE_RAW_HIGH) : 0.0f;
    const float speed_limit = input_state.adc.valid ? adc_normalize(input_state.adc.raw[2],
        ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH) : 0.0f;
    g_ui.updatePriorityInputs(input_state.direction_keys, speed_limit, throttle);
    robot_t latest;
    if (xSemaphoreTake(g_lock, 0) == pdTRUE) {
        latest = g_bot;
        xSemaphoreGive(g_lock);
        latest.pca_input_bits = input_state.direction_keys;
        latest.pca_emergency = !input_state.pca.valid ||
                               (input_state.pca.inputs & PCA_ESTOP_NORMAL_MASK) == 0;
        latest.adc_norm1 = throttle;
        latest.adc_norm2 = speed_limit;
        g_ui.setLatestRobotSnapshot(latest);
    }
    g_ui.updateLidarChunk();
}

static void display_diagnostic_cb(lv_event_t *event)
{
    static bool render_logged = false, flush_logged = false, finish_logged = false;
    static int64_t flush_started_us = 0, last_slow_flush_log_us = 0;
    const lv_event_code_t code = lv_event_get_code(event);
    if (code == LV_EVENT_RENDER_START && !render_logged) {
        render_logged = true;
        ESP_LOGI("LCD_DIAG", "First render started");
    } else if (code == LV_EVENT_FLUSH_START && !flush_logged) {
        flush_logged = true;
        ESP_LOGI("LCD_DIAG", "First display flush started");
        flush_started_us = esp_timer_get_time();
    } else if (code == LV_EVENT_FLUSH_FINISH && !finish_logged) {
        finish_logged = true;
        ESP_LOGI("LCD_DIAG", "First display flush returned");
        flush_started_us = 0;
    } else if (code == LV_EVENT_FLUSH_START) {
        flush_started_us = esp_timer_get_time();
    } else if (code == LV_EVENT_FLUSH_FINISH && flush_started_us > 0) {
        const int64_t now = esp_timer_get_time();
        const int64_t flush_duration_us = now - flush_started_us;
        if (flush_duration_us >= 20000 && now - last_slow_flush_log_us >= 1000000) {
            ESP_LOGW("UI_PERF", "display flush took %lld ms",
                     (long long)(flush_duration_us / 1000));
            last_slow_flush_log_us = now;
        }
        flush_started_us = 0;
    }
}

/* ════════════════════════════════════════════════════════════
 *  추종 주행 계산 (스키드 스티어링)
 *
 *  diff = dR - dL
 *    > 0 : 타겟이 로봇 왼쪽  → 좌회전
 *    < 0 : 타겟이 로봇 오른쪽 → 우회전
 * ════════════════════════════════════════════════════════════ */
static void update_target_pose(robot_t *b, bool three_anchors = false)
{
    b->target_ranges_held = g_range_sample_substituted;
    b->target_geometry_shadow = false;
    b->target_range_pair_error = g_range_pair_error;
    b->uwb_pose_estimated = false;
    b->uwb_angle_held = false;
    if (three_anchors) {
        b->tag_projection_status = g_projection_status;
        b->uwb_angle_held = g_projected_angle_held;
        b->target_pose_valid = b->uwb_pose_valid = false;
        b->target_pose_corrected = false;
        if (!g_projected_pose.valid) return;
        const auto &pose = g_projected_pose;
        b->uwb_pose_estimated = pose.status == UwbGeometry::ProjectionStatus::Estimated;
        if (g_projected_pose_new) {
            b->uwb_angle_deg = pose.angle_deg;
        }
        b->target_distance_cm = b->uwb_distance_cm = pose.distance_cm;
        b->target_angle_deg = b->uwb_angle_deg;
        b->target_distance_error_cm = pose.distance_error_cm;
        b->target_angle_error_deg = pose.angle_error_deg;
        b->target_pose_valid = b->uwb_pose_valid = true;
        return;
    }
    b->tag_packet_version = 0;
    b->tag_anchor_mask = 0;
    if (g_range_sample_substituted && b->uwb_pose_valid) {
        b->target_distance_cm = b->uwb_distance_cm;
        b->target_angle_deg = b->uwb_angle_deg;
        b->target_pose_valid = true;
        return;
    }
    b->target_pose_valid = false;
    b->uwb_pose_valid = false;
    b->target_pose_corrected = false;
    if ((b->mask & 3) != 3 || b->dL <= 0 || b->dR <= 0) return;
    const int64_t now = esp_timer_get_time();
    // Solve the front intersection. Real two-anchor following gates the
    // resulting pose on an initial camera detection in select_follow_pose().
    const float baseline = SweeperUI::anchorInstallation().baseline_cm;
    const auto pair = UwbGeometry::reconcile(b->dL, b->dR, baseline, b->mask);
    if (!pair.valid || g_range_sample_substituted) return;
    b->target_pose_corrected = pair.corrected;
    // Horizontal rear anchors: A0=left (0,-width/2), A1=right
    // (0,+width/2). Their midpoint is the vehicle ranging/control origin.
    const float along=(pair.left*pair.left+baseline*baseline-pair.right*pair.right)/(2.0f*baseline);
    const float normal=sqrtf(std::max(0.0f,pair.left*pair.left-along*along));
    const float forward=UwbGeometry::kAnchorForwardCm+normal;
    const float lateral=-baseline*.5f+along;
    g_uwb_geometry_shadow=normal<
        UwbGeometry::kAmbiguityErrorMultiplier*UwbGeometry::kDw3000RangeErrorCm||
        g_raw_shadow_crossed;
    g_raw_shadow_crossed=false;
    b->target_geometry_shadow=g_uwb_geometry_shadow;
    const float center_dist = hypotf(forward, lateral);
    const float raw_target_angle_rad = atan2f(lateral, forward);
    const auto uncertainty=UwbGeometry::poseUncertainty(pair.left,pair.right,forward,lateral,
        UwbGeometry::kDw3000RangeErrorCm,baseline);
    b->target_distance_cm = center_dist;
    const float angle_measurement_std_rad=std::max(2.0f,uncertainty.angle_deg)*
        UwbKalman::kPi/180.0f;
    const float filtered_angle_deg = g_angle_kalman.update(raw_target_angle_rad,now,
        angle_measurement_std_rad,UwbKalman::kPi)*57.2957795f;
    // The two-anchor intersection is always in front. Limit filter
    // overshoot at the sides without mirroring the lateral direction.
    b->target_angle_deg = b->uwb_two_anchor_mode
        ? std::clamp(filtered_angle_deg, -90.0f, 90.0f) : filtered_angle_deg;
    b->uwb_distance_cm = b->target_distance_cm;
    b->uwb_angle_deg = b->target_angle_deg;
    b->uwb_pose_valid = true;
    b->target_distance_error_cm = uncertainty.distance_cm;
    b->target_angle_error_deg = uncertainty.angle_deg;
    b->target_pose_valid = true;
}

enum class FollowSource : int { Lidar = 0, Uwb = 1, Bridge = 2 };

static FollowSource selected_follow_source()
{
    const int value = (int)lroundf(SweeperUI::settingValue(21));
    return value <= 0 ? FollowSource::Lidar :
           value >= 2 ? FollowSource::Bridge : FollowSource::Uwb;
}

struct FollowUwbPose {
    float distance_cm;
    float steering_deg;
    bool front_corrected = false;
};

static FollowUwbPose lidar_centered_uwb_pose(const robot_t &b)
{
    if (b.uwb_two_anchor_mode) return {b.uwb_distance_cm, -b.uwb_angle_deg};
    if (b.tag_packet_version == 0) return {b.uwb_distance_cm, b.uwb_angle_deg};
    const auto installation = SweeperUI::anchorInstallation();
    const auto a2 = UwbGeometry::frontAnchor(installation);
    const auto offset = UwbGeometry::lidarTagOffset(installation, a2,
        b.uwb_distance_cm, b.uwb_angle_deg, !b.uwb_pose_estimated);
    const float forward_cm = std::fabs(offset.forward_cm);
    // The motor controller uses right-positive steering; the HMI uses left-positive.
    return {std::hypot(offset.left_cm, offset.forward_cm),
            std::atan2(-offset.left_cm, forward_cm) * 57.2957795f, offset.forward_cm < 0.0f};
}

/* Select exactly one pose source before the common motor controller runs.
   UWB range is relative to the LiDAR center; LIDAR is the independent PERSON,
   and BRIDGE is the LiDAR person pose corrected by its UWB association. */
static bool select_follow_pose(robot_t *b)
{
    const FollowSource source = selected_follow_source();
    const int64_t update_us = g_lidar_target_update_us.load();
    const bool lidar_fresh = update_us > 0 &&
        esp_timer_get_time() - update_us <= LIDAR_TARGET_AGE_MS * 1000LL;

    b->target_pose_valid = false;
    b->lidar_bridge_active = false;
    const bool fresh_uwb = b->uwb_pose_valid && !b->target_ranges_held &&
        !b->uwb_angle_held &&
        !b->uwb_pose_estimated &&
        (b->mask & 3) == 3 && b->dL > 0 && b->dR > 0;
    if (source != FollowSource::Lidar && b->tag_packet_version > 0 &&
        b->uwb_two_anchor_mode != (SweeperUI::anchorCount() == 2)) return false;
    if (b->uwb_two_anchor_mode && source != FollowSource::Lidar) {
        const int64_t now = esp_timer_get_time();
        const int64_t person_us = g_front_person_frame_us.load();
        const bool front_confirmed = !SweeperUI::cameraEnabled() || g_pair_front_confirmed.load() ||
            (person_us > 0 && now - person_us <= kCameraDetectionMaxAgeUs);
        const int64_t pose_age_us = now - b->uwb_pair_sample_us;
        // A single missing A0/A1 reply may reuse the last complete pair
        // briefly. A rejected geometry or an unconfirmed start may not.
        const bool short_hold = b->uwb_pose_valid && (b->mask & 3) == 3 &&
            b->target_ranges_held && !b->target_range_pair_error &&
            g_pair_front_confirmed.load() && pose_age_us <= kPairDropoutHoldUs;
        if (SweeperUI::anchorCount() != 2 || !(fresh_uwb || short_hold) ||
            b->uwb_pair_sample_us <= 0 || pose_age_us > 300000 ||
            !front_confirmed) return false;
        b->target_distance_cm = b->uwb_distance_cm;
        // Match the screen-down travel axis: a positive displayed TAG angle
        // must produce L positive / R negative during pivot alignment.
        b->target_angle_deg = -b->uwb_angle_deg;
        b->target_pose_valid = true;
        return true;
    }
    if (source == FollowSource::Uwb) {
        if (!b->uwb_pose_valid) return false;
        const auto pose = lidar_centered_uwb_pose(*b);
        b->target_distance_cm = pose.distance_cm;
        b->target_angle_deg = pose.steering_deg;
        b->target_pose_valid = true;
        b->target_pose_corrected = pose.front_corrected;
        return true;
    }
    if (source == FollowSource::Lidar) {
        if (!lidar_fresh || !b->lidar_person_locked ||
            b->lidar_person_distance_mm == 0) return false;
        b->target_distance_cm = b->lidar_person_distance_mm * 0.1f;
        b->target_angle_deg = -b->lidar_person_angle_deg;
        b->target_distance_error_cm = 30.0f;
        b->target_angle_error_deg = 10.0f;
        b->target_pose_valid = true;
        b->target_pose_corrected = false;
        return true;
    }
    /* BRIDGE uses the projected UWB pose while all three ranges are fresh. */
    if (fresh_uwb) {
        const auto pose = lidar_centered_uwb_pose(*b);
        b->target_distance_cm = pose.distance_cm;
        b->target_angle_deg = pose.steering_deg;
        b->target_pose_valid = true;
        b->target_pose_corrected = pose.front_corrected;
        return true;
    }
    if (!lidar_fresh || !b->lidar_target_locked ||
        b->lidar_target_distance_mm == 0) return false;
    b->target_distance_cm = b->lidar_target_distance_mm * 0.1f;
    b->target_angle_deg = -b->lidar_target_angle_deg;
    b->target_distance_error_cm = 30.0f;
    b->target_angle_error_deg = 10.0f;
    b->target_pose_valid = true;
    b->target_pose_corrected = true;
    b->lidar_bridge_active = true;
    return true;
}

static bool tag_position_within_stop_wait(int64_t now_us, int stop_wait_ms)
{
    return g_last_valid_ranges_us > 0 && now_us >= g_last_valid_ranges_us &&
           now_us - g_last_valid_ranges_us < (int64_t)stop_wait_ms * 1000;
}

static void calc_drive(robot_t *b, bool keep_uwb_command = false)
{
    const bool estimated_follow = b->uwb_pose_estimated &&
        selected_follow_source() == FollowSource::Uwb;
    if (estimated_follow &&
        (b->sL < 0 || b->sR < 0 || (b->sL == 0 && b->sR == 0)))
        g_pair_command_ceiling = 0;

    /* Keep alignment hysteresis separate from the UI drive state.  S_TURN_L/R
       is also used for ordinary forward steering and must not re-enter pivot
       mode merely because the previous command contained steering. */
    static FollowDirection::Alignment alignment;
    static bool steering_active = false;
    if(g_follow_control_reset.exchange(false)){
        alignment = {};
        steering_active=false;
    }
    const int stop_dist = (int)lroundf(SweeperUI::settingValue(0));
    const int max_dist = (int)lroundf(SweeperUI::settingValue(1));
    const float max_mps = SweeperUI::settingValue(2);
    const float min_mps = std::min(SweeperUI::settingValue(3), max_mps);
    const float decel_time_s = SweeperUI::settingValue(4);
    const int speed_max = (int)lroundf(max_mps * MOTOR_RPM_PER_MPS);
    const int speed_min = (int)lroundf(min_mps * MOTOR_RPM_PER_MPS);
    /* 앵커 유효성 */

    const float center_dist = b->target_distance_cm;
    const float target_angle_deg = b->target_angle_deg;
    const int avg = (int)lroundf(center_dist);
    constexpr int travel_sign = -1;

    /* In UWB mode LiDAR is an independent protective stop channel. The Tag
       remains the steering target, but a closer PERSON inside the configured
       stop distance always wins, including when the Tag itself is farther. */
    const bool lidar_obstacle_inside_stop = b->lidar_nearest_mm > 0 &&
        fabsf((float)b->lidar_nearest_angle_deg) <= 20.0f &&
        b->lidar_nearest_mm <= stop_dist * 10;
    const bool lidar_person_inside_stop = b->lidar_person_locked &&
        b->lidar_person_distance_mm > 0 &&
        fabsf((float)b->lidar_person_angle_deg) <= 20.0f &&
        b->lidar_person_distance_mm <= stop_dist * 10;
    if (g_lidar_reverse_blocked.load() ||
        (selected_follow_source() == FollowSource::Uwb &&
         (lidar_obstacle_inside_stop || lidar_person_inside_stop))) {
        alignment.cancel();
        steering_active = false;
        b->sL = b->sR = 0;
        b->state = S_NEAR;
        return;
    }
    if (!b->target_pose_valid) {
        if (keep_uwb_command) return;
        alignment.cancel();
        steering_active = false;
        b->sL = b->sR = 0;
        b->state = S_NOSIG;
        return;
    }
    // Screen-down is the reverse travel axis. Positive error steers the tail left.
    const float tracking_angle = FollowDirection::wrap(-target_angle_deg);
    const float tracking_limit_deg =
        selected_follow_source() == FollowSource::Uwb
            ? SweeperUI::uwbFollowHalfWidthDeg()
            : FollowDirection::kTrackingHalfWidthDeg;
    if (!(fabsf(tracking_angle) <= tracking_limit_deg)) {
        alignment.cancel();
        steering_active = false;
        b->sL = b->sR = 0;
        b->state = S_NOSIG;
        return;
    }


    /* Outside the configured estimate range, do not drive on an extrapolated
       UWB position. */
    if (avg > max_dist) {
        alignment.cancel();
        steering_active = false;
        b->sL = b->sR = 0;
        b->state = S_NOSIG;
        return;
    }

    // Once the requested distance is reached, do not chase noisy close-range
    // bearing measurements. The approach alignment below has already faced
    // the vehicle toward TAG before entering this stop zone.
    if (center_dist <= (float)stop_dist) {
        alignment.cancel();
        steering_active = false;
        const int stop_step = std::max(1, (int)lroundf(
            speed_max * 0.1f / std::max(decel_time_s, 0.1f)));
        auto ramp_zero = [stop_step](int16_t value) -> int16_t {
            if (value > 0) return (int16_t)std::max(0, (int)value - stop_step);
            if (value < 0) return (int16_t)std::min(0, (int)value + stop_step);
            return 0;
        };
        b->sL = ramp_zero(b->sL);
        b->sR = ramp_zero(b->sR);
        b->state = S_NEAR;
        return;
    }

    int base = 0, turn = 0;

    /* Cruise at maximum speed, then limit it with the time-based braking
       profile near the stop distance. */
    if (avg > stop_dist) {
        base = speed_max;
        /* Smooth time-based approach curve.  The near-speed term controls
           the low-speed end of the curve but is multiplied by x, so the
           target remains continuous and reaches zero at the stop distance. */
        const float remaining_m = (float)(avg - stop_dist) * 0.01f;
        const float braking_distance_m =
            0.5f * max_mps * std::max(decel_time_s, 0.1f);
        const float x = std::clamp(remaining_m / braking_distance_m,
                                   0.0f, 1.0f);
        const float smooth_x = x * x * (3.0f - 2.0f * x);
        const float limited_approach_mps =
            min_mps * x + (max_mps - min_mps) * smooth_x;
        const int approach_rpm = (int)lroundf(
            limited_approach_mps * MOTOR_RPM_PER_MPS);
        if (base > approach_rpm) base = approach_rpm;
        if (base > speed_max) base = speed_max;
    }

    /* 조향 */
    const float steering_angle = std::clamp(tracking_angle, -45.0f, 45.0f);
    const float turn_gain = SweeperUI::settingValue(23);
    const float curvature_ratio=SweeperUI::anchorInstallation().baseline_cm /
        std::max(center_dist,20.0f)*sinf(steering_angle*0.01745329252f)*turn_gain;
    turn=(int)lroundf(-curvature_ratio*std::max(base,1));
    const float steering_error = fabsf(tracking_angle);
    // Normal steering keeps its distance-scaled band. Geometry uncertainty is
    // used for final alignment; allowing a weak far-field solution to widen
    // this band could suppress the turn needed to approach the target.
    const float steering_setting = SweeperUI::steeringStartAngleDeg();
    const float steering_enter = FollowFilter::steeringEntry(center_dist, steering_setting);
    const float steering_exit = FollowFilter::steeringExit(center_dist, steering_setting);
    if (steering_error >= steering_enter) steering_active = true;
    else if (steering_error <= steering_exit) steering_active = false;
    if (!steering_active) turn = 0;

    int lS, rS;
    bool in_place_alignment_output = false;
    const float abs_target_angle = fabsf(tracking_angle);
    /* Near the TAG, forward steering has a very small turn radius and can orbit
       forever. Enter a pivot before the stop boundary, then resume the final
       straight approach only after a much smaller exit angle. */
    const float terminal_zone_cm = (float)stop_dist + std::max(
        50.0f, 2.0f * b->target_distance_error_cm);
    const bool allow_pre_arrival_pivot = center_dist <= terminal_zone_cm;
    const int64_t control_now=esp_timer_get_time();
    if (alignment.update(tracking_angle, allow_pre_arrival_pivot, control_now)) {
        in_place_alignment_output = true;
        /* Face the target before translating. Keeping forward speed during a
           large heading error creates a circular orbit around the tag. */
        // Separate sustained pivot drive from translational speed and remove
        // the previous turn/4 attenuation. Taper near alignment to avoid hunting.
        const int t4 = followPivotCommand(alignment.turn_sign, abs_target_angle,
            (int)lroundf(SweeperUI::settingValue(25)));
        lS = -t4;
        rS = t4;
        b->state = (alignment.turn_sign > 0) ? S_TURN_L : S_TURN_R;
    } else {
        /* 전진 + 조향 */
        if (abs_target_angle > 10.0f) {
            const float heading_scale = std::clamp(
                1.0f - 0.60f * (abs_target_angle - 10.0f) / 35.0f,
                0.65f, 1.0f);
            base = (int)lroundf((float)base * heading_scale);
        }
        /* Keep both sides in the selected travel direction until the stop
           distance is reached.  Steering remains differential, while final
           heading alignment is handled by the arrival branch above. */
        const int max_travel_turn = (int)lroundf((float)base * 0.75f);
        turn = std::clamp(turn, -max_travel_turn, max_travel_turn);
        // Setting 08 scales the differential steering component as well as
        // limiting an in-place pivot. 100% preserves the previous response.
        turn = FollowTurnLimit::scale(turn, SweeperUI::settingValue(24));
        lS = travel_sign * base - turn;
        rS = travel_sign * base + turn;
        /* Derive the ratio from commands after their physical speed cap, so
           the outer-wheel reference is the value that CAN can really send. */
        lS = std::clamp(lS, -speed_max, speed_max);
        rS = std::clamp(rS, -speed_max, speed_max);
        const FollowSteering::MotorPair adjusted =
            FollowSteering::applyInnerPercent(lS, rS,
                                              SweeperUI::settingValue(15));
        lS = std::min(adjusted.left, 0);
        rS = std::min(adjusted.right, 0);
        b->state = turn != 0
                    ? ((turn > 0) ? S_TURN_L : S_TURN_R)
                    : S_FOLLOW;
    }

    // Only the explicit alignment branch is an in-place turn. A negative
    // inner wheel from travelling steering keeps the translational limit.
    const int configured_turn_limit = FollowTurnLimit::rpm(
        SweeperUI::settingValue(24),MOTOR_MAX_RPM);
    const int output_limit = in_place_alignment_output ?
                             configured_turn_limit : speed_max;
    lS = std::clamp(lS, -output_limit, output_limit);
    rS = std::clamp(rS, -output_limit, output_limit);

    // Send the target once; STM32 owns acceleration through startup/cruise.
    // The near-target approach envelope above still limits the target.
    b->sL = (int16_t)lS;
    b->sR = (int16_t)rS;
}

/* ESP-NOW can remain healthy while one or both DW3000 ranges are shadowed by
   the operator's body. Keep the last valid motion for a short dropout, then
   reduce it linearly instead of changing from full command to zero at once.
   A complete TAG/ESP-NOW link loss uses the configured TAG stop wait. */
static void apply_uwb_dropout_deceleration(robot_t *b)
{
    if (g_three_anchor_source && b->uwb_pose_estimated) {
        const bool blocked_turn = b->sL < 0 || b->sR < 0;
        const auto command = UwbGeometry::limitPairCommand(
            b->sL, b->sR, g_pair_command_ceiling,
            esp_timer_get_time()-g_projected_pose_us);
        b->sL = (int16_t)command.left;
        b->sR = (int16_t)command.right;
        if (blocked_turn) {
            b->state = S_NOSIG;
            g_pair_command_ceiling = 0;
            g_follow_control_reset.store(true);
        }
        return;
    }
    if (!g_follow_enabled || g_last_complete_ranges_us == 0) return;
    const int64_t age_ms =
        (esp_timer_get_time() - g_last_complete_ranges_us) / 1000;
    if (age_ms <= UWB_HOLD_TO_MS) return;
    if (age_ms >= UWB_LOSS_TO_MS) {
        b->sL = b->sR = 0;
        return;
    }

    const int remaining_ms = UWB_LOSS_TO_MS - (int)age_ms;
    const int ramp_ms = UWB_LOSS_TO_MS - UWB_HOLD_TO_MS;
    b->sL = (int16_t)((int32_t)b->sL * remaining_ms / ramp_ms);
    b->sR = (int16_t)((int32_t)b->sR * remaining_ms / ramp_ms);
}

static void apply_hmi_command(control_cmd_t cmd)
{
    if (OtaUpdate::requested() && cmd != CMD_STOP && cmd != CMD_ESTOP) return;
    if (g_anchor_measurement_active && cmd != CMD_STOP && cmd != CMD_ESTOP &&
        cmd != CMD_NONE) {
        ESP_LOGW(TAG, "Motion/control request blocked during anchor measurement");
        return;
    }
    if (cmd == CMD_NONE) return;
    if (cmd == CMD_STOP || cmd == CMD_ESTOP) g_manual_stop_pending = true;
    bool tap = false;
    switch (cmd) {
    case CMD_TAP_FORWARD: cmd = CMD_FORWARD; tap = true; break;
    case CMD_TAP_REVERSE: cmd = CMD_REVERSE; tap = true; break;
    case CMD_TAP_LEFT: cmd = CMD_LEFT; tap = true; break;
    case CMD_TAP_RIGHT: cmd = CMD_RIGHT; tap = true; break;
    default: break;
    }
    if (g_manual_jog.active()) g_jog_force_zero = true;
    g_manual_jog.cancel();

    robot_t local;
    xSemaphoreTake(g_lock, portMAX_DELAY);
    local = g_bot;
    xSemaphoreGive(g_lock);
    // E-stop key active or STM32 still reporting its latched E-stop:
    // accept only stop-type commands so nothing can change drive/follow state.
    const bool hw_emergency = local.pca_emergency ||
                              local.can_emergency || local.estop_hold;
    if (hw_emergency && cmd != CMD_STOP && cmd != CMD_ESTOP &&
        cmd != CMD_MANUAL_RELEASE && cmd != CMD_SETTINGS) return;
    if (tap && (local.can_emergency || local.state == S_ESTOP))
        return;
    if (tap) g_manual_jog.begin();
    int manual_full_rpm = MOTOR_MAX_RPM * SweeperUI::manualSpeedLimitPercent() / 100;
    if (tap) manual_full_rpm = std::min(manual_full_rpm,
        (cmd == CMD_LEFT || cmd == CMD_RIGHT) ? ManualJog::TurnRpm : ManualJog::Rpm);

    switch (cmd) {
    case CMD_ESTOP:
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = local.sR = 0;
        local.state = S_ESTOP;
        break;
    case CMD_FOLLOW_START:
        g_pair_front_confirmed.store(false);
        g_follow_enabled = !g_follow_enabled;
        if(g_follow_enabled){
            // Keep the live A0/A1 filters warm when arming two-anchor follow.
            if (SweeperUI::anchorCount() != 2) g_uwb_filter_reset.store(true);
            g_follow_control_reset.store(true);
        }
        local.follow_enabled = g_follow_enabled;
        local.sL = local.sR = 0;
        local.state = S_IDLE;
        break;
    case CMD_STOP:
        g_remote_estop_latched = false;
        [[fallthrough]];
    case CMD_MANUAL_RELEASE:
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = local.sR = 0;
        if ((cmd == CMD_STOP && !hw_emergency) || local.state != S_ESTOP)
            local.state = S_IDLE;
        break;
    case CMD_FORWARD:
        /* Do not insert a zero command here. If the same direction is pressed
           again while release deceleration is still in progress, the 100 ms
           Jerk-Limited ramp continues from its current value. Direction
           changes decelerate through zero before accelerating in reverse. */
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = local.sR = (int16_t)manual_full_rpm;
        local.state = S_MAN_FWD;
        break;
    case CMD_REVERSE:
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = local.sR = (int16_t)-manual_full_rpm;
        local.state = S_MAN_REV;
        break;
    case CMD_LEFT:
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = (int16_t)-manual_full_rpm;
        local.sR = (int16_t)manual_full_rpm;
        local.state = S_MAN_LEFT;
        break;
    case CMD_RIGHT:
        g_follow_enabled = false;
        local.follow_enabled = false;
        local.sL = (int16_t)manual_full_rpm;
        local.sR = (int16_t)-manual_full_rpm;
        local.state = S_MAN_RIGHT;
        break;
    default:
        return;
    }

    store_control_state(local);
}

/* ════════════════════════════════════════════════════════════
 *  robot_task  —  UART 수신 + 추종 로직  (Core 1)
 * ════════════════════════════════════════════════════════════ */
enum : uint8_t {
    REMOTE_RELEASE   = 0x00,
    REMOTE_FRONT     = 0x01,
    REMOTE_REAR      = 0x02,
    REMOTE_RIGHT     = 0x08,
    REMOTE_LEFT      = 0x04,
    REMOTE_FOLLOW    = 0x10,
};

static bool is_remote_direction(uint8_t code)
{
    return (code & 0x0F) != 0;
}

static bool is_manual_drive_state(robot_state_t state)
{
    return state == S_MAN_FWD || state == S_MAN_REV ||
           state == S_MAN_LEFT || state == S_MAN_RIGHT;
}

/* Controller targets are motor RPM. Convert with the common vehicle scale:
   1.0 m/s = 2500 rpm = CAN 1000 (100%). Keep whole-percent CAN steps so a
   displayed 0% always corresponds to an exact zero command. */
static int16_t rpm_to_can_command(int16_t rpm)
{
    const int limited_rpm = std::clamp((int)rpm, -MOTOR_MAX_RPM,
                                       MOTOR_MAX_RPM);
    const int command = (int)lroundf((float)limited_rpm * CAN_COMMAND_MAX /
                                     MOTOR_RPM_PER_MPS);
    const int percent = command >= 0 ? (command + 5) / 10
                                     : (command - 5) / 10;
    return (int16_t)(percent * 10);
}

/* Codes are edge-triggered here. Repeated ESP-NOW packets while a key is held
   must not repeatedly toggle FOLLOW or restart a manual command. speed_scale
   additionally derates the settings-based manual RPM ceiling (0.0~1.0); it
   defaults to 1.0 so ESP-NOW/touch callers are unaffected. */
static void apply_remote_code(uint8_t code, uint8_t previous_code, float speed_scale = 1.0f)
{
    if (OtaUpdate::requested()) return;
    const unsigned direction = code & 15;
    if (direction) {
        const int rpm = (int)(MOTOR_MAX_RPM * SweeperUI::manualSpeedLimitPercent() / 100.0f *
                              std::clamp(speed_scale, 0.0f, 1.0f));
        const auto mixed = RemoteDrive::mix(direction, rpm,
            (int)lroundf(SweeperUI::settingValue(14)));
        if (!mixed.valid) { apply_hmi_command(CMD_STOP); return; }
        const control_cmd_t base = (direction & REMOTE_FRONT) ? CMD_FORWARD :
            (direction & REMOTE_REAR) ? CMD_REVERSE :
            (direction & REMOTE_LEFT) ? CMD_LEFT : CMD_RIGHT;
        robot_t local;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        local = g_bot;
        xSemaphoreGive(g_lock);
        if (local.can_emergency || local.state == S_ESTOP ||
            local.pca_emergency) return;
        const robot_state_t desired = base == CMD_FORWARD ? S_MAN_FWD :
            base == CMD_REVERSE ? S_MAN_REV : base == CMD_LEFT ? S_MAN_LEFT : S_MAN_RIGHT;
        // Adding/removing steering while travelling does not restart startup assist.
        if (local.state != desired) apply_hmi_command(base);
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.sL = mixed.left;
        g_bot.sR = mixed.right;
        xSemaphoreGive(g_lock);
        return;
    }
    if (is_remote_direction(previous_code)) apply_hmi_command(CMD_MANUAL_RELEASE);
    if ((code & REMOTE_FOLLOW) && !(previous_code & REMOTE_FOLLOW))
        apply_hmi_command(CMD_FOLLOW_START);
}

static bool service_update_mode()
{
    if (!OtaUpdate::requested()) {
        if (g_can.updatePaused()) {
            if (!g_can.resumeAfterUpdate()) return true;
            OtaUpdate::setCanPaused(false);
        }
        return false;
    }
    g_lift.update(0, true);
    if (!g_can.updatePaused()) {
        xSemaphoreTake(g_lock, portMAX_DELAY);
        const bool emergency = g_bot.can_emergency || g_bot.pca_emergency ||
                               g_bot.estop_hold;
        g_bot.sL = g_bot.sR = 0;
        g_bot.can_command_left = g_bot.can_command_right = 0;
        g_bot.lift_bits = 0;
        g_bot.follow_enabled = false;
        g_bot.can_rx_ok = false;
        g_bot.can_rx_age_ms = 65535;
        g_bot.state = emergency ? S_ESTOP : S_IDLE;
        xSemaphoreGive(g_lock);
        g_can.pauseForUpdate(emergency, SweeperUI::settingValue(9));
    }
    OtaUpdate::setCanPaused(true);
    if (OtaUpdate::restartDue()) esp_restart();
    return true;
}

static void update_stop_task(void *)
{
    while (true) {
        service_update_mode();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

static void robot_task(void *arg)
{
    int64_t last_monitor = 0;
    int64_t last_i2c_report_us = 0;
    int64_t last_gpio_report_us = 0;
    InputManager::Snapshot input_state = InputManager::instance().read();
    Buzzer::PortStatus i2c_status = input_state.pca;
    uint32_t last_i2c_report_sequence = 0;
    int64_t last_adc_report_us = 0;
    Buzzer::AdcStatus adc_status = input_state.adc;
    uint32_t last_adc_report_sequence = 0;
    int64_t last_rx = 0;
    uint8_t last_remote_code = REMOTE_RELEASE;
    uint8_t last_pca_code = REMOTE_RELEASE;
    bool last_pca_emergency = false;
    int64_t estop_key_release_us = 0;
    uint16_t last_sequence = 0;
    bool have_sequence = false;
    bool remote_motion_active = false;
    bool remote_release_required = false;
    bool last_sim_enabled = simulation_enabled();
    int64_t last_uart_motor_rx = 0;
    bool uart_motor_active = false;
    bool uart_timeout_reported = false;
    int64_t last_can_status_rx = 0;
    int64_t last_can_command_tx = esp_timer_get_time();
    uint8_t last_lift_bits_tx = 0;
    int16_t can_output_left = 0;
    int16_t can_output_right = 0;
    JerkLimitedRamp::Axis left_command_ramp;
    JerkLimitedRamp::Axis right_command_ramp;
    bool motion_ramp_active = false;
    float published_follow_config[8] = {
        -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, -1.0f
    };
    bool config_usb_subscribed = false;
    bool config_uart_subscribed = false;
    ac_packet_t calibration_request = {};
    int64_t calibration_started = 0, calibration_last_send = 0;
    bool calibration_settling = false;

    while (1) {
        if (service_update_mode()) {
            g_follow_enabled = false;
            g_manual_jog.cancel();
            SweeperUI::takeCommand();
            remote_release_required = true;
            remote_motion_active = false;
            uart_motor_active = false;
            can_output_left = can_output_right = 0;
            left_command_ramp.reset();
            right_command_ramp.reset();
            motion_ramp_active = false;
            last_can_status_rx = 0;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        input_state = InputManager::instance().read();
        i2c_status = input_state.pca;
        adc_status = input_state.adc;
        const int64_t calibration_now = esp_timer_get_time();
        if (SweeperUI::takeAnchorMeasurementRequest()) {
            if (g_anchor_measurement_active) {
                ESP_LOGW(TAG, "Calibration already running");
            } else {
                apply_hmi_command(CMD_STOP);
                remote_release_required = true;
                remote_motion_active = false;
                uart_motor_active = false;
                ac_packet_t discard;
                while (g_espnow.pollCalibration(discard)) {}
                calibration_request = {};
                calibration_request.request_id = esp_random();
                if (!calibration_request.request_id) calibration_request.request_id = 1;
                calibration_request.type = AC_REQUEST;
                if (SweeperUI::anchorCount() == 2)
                    calibration_request.valid_mask = AC_PAIR_01_MASK;
                ac_seal(&calibration_request);
                calibration_started = calibration_now;
                calibration_last_send = 0;
                calibration_settling = true;
                g_anchor_measurement_active = true;
                ESP_LOGI(TAG, "Anchor measurement: stop commanded; CAN feedback not required");
            }
        }
        if (g_anchor_measurement_active) {
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.sL = g_bot.sR = 0;
            g_bot.follow_enabled = false;
            xSemaphoreGive(g_lock);
            g_follow_enabled = false;
            // Allow the stop command to settle without requiring a motor controller.
            if (calibration_settling && calibration_now - calibration_started >= 500000) {
                calibration_settling = false;
                SweeperUI::anchorMeasurementStatus({}, "측정 중: 태그와 앵커 응답을 기다립니다.");
            }
            if (calibration_now - calibration_started > (int64_t)AC_TIMEOUT_MS * 1000) {
                g_anchor_measurement_active = false;
                remote_release_required = true;
                SweeperUI::anchorMeasurementStatus({},
                    "측정 시간 초과\n태그와 앵커의 전원 및 통신을 확인하세요.");
                ESP_LOGW(TAG, "Anchor measurement timeout waiting for Tag / Anchors");
            } else if (!calibration_settling &&
                       calibration_now - calibration_last_send >= 500000) {
                calibration_last_send = calibration_now;
                if (!g_espnow.sendCalibration(calibration_request))
                    SweeperUI::anchorMeasurementStatus({}, "중계기 전송 실패: 다시 시도합니다.");
            }
            ac_packet_t result;
            if (g_anchor_measurement_active && !calibration_settling &&
                g_espnow.pollCalibration(result) &&
                result.request_id == calibration_request.request_id) {
                if (result.type == AC_RESULT || result.type == AC_FAILED) {
                    g_anchor_measurement_active = false;
                    remote_release_required = true;
                    const bool applicable = ac_requested_pair_mask(&calibration_request) == AC_PAIR_01_MASK
                        ? ac_pair01_result_applicable(&result) : ac_result_applicable(&result);
                    SweeperUI::anchorMeasurementStatus(result,
                        applicable ? "측정 완료: 확인 후 적용하세요." : "측정값 검증 실패");
                    ESP_LOGI(TAG, "ANCHORCAL,%lu,%u,%u,%u,%u,mask=%u,error=%u,n=%u/%u/%u,spread=%u/%u/%u",
                        (unsigned long)result.request_id, result.type,
                        result.distance_cm[0], result.distance_cm[1], result.distance_cm[2],
                        result.valid_mask, result.error, result.samples[0], result.samples[1], result.samples[2],
                        result.spread_cm[0], result.spread_cm[1], result.spread_cm[2]);
                }
            }
        }
        const control_cmd_t hmi_command = SweeperUI::takeCommand();
        uint8_t touch_direction = 0;
        switch (hmi_command) {
        case CMD_FORWARD: touch_direction = 1; break;
        case CMD_REVERSE: touch_direction = 2; break;
        case CMD_LEFT: touch_direction = 4; break;
        case CMD_RIGHT: touch_direction = 8; break;
        case CMD_FORWARD_LEFT: touch_direction = 5; break;
        case CMD_FORWARD_RIGHT: touch_direction = 9; break;
        case CMD_REVERSE_LEFT: touch_direction = 6; break;
        case CMD_REVERSE_RIGHT: touch_direction = 10; break;
        default: break;
        }
        if (touch_direction) apply_remote_code(touch_direction, 0);
        else apply_hmi_command(hmi_command);
        if (hmi_command != CMD_NONE) remote_motion_active = false;
        if (hmi_command != CMD_NONE)
            ESP_LOGI("HMI_INPUT", "APPLIED cmd=%d t_ms=%lld", (int)hmi_command,
                     (long long)(esp_timer_get_time() / 1000));

        /* PCA9555 IN4 is normally closed (high = normal). An invalid
           expander read also inhibits motion. The P4 sends 0x701 byte7 bit7 while E-stop is
           active; the STM32 latches HOLD_Emergency. After key release the
           P4 keeps E-stop (estop_hold) until a fresh 0x5B8 received at
           least ESTOP_CLEAR_CONFIRM_US after the release reports no
           E-stop. A missing 0x5B8 never clears it: the STM32 does not send
           0x5B8 when it latched E-stop before its CAN link became ready
           (e.g. power-up with the key held). */
        const bool pca_emergency = !i2c_status.valid ||
                                   (i2c_status.inputs & PCA_ESTOP_NORMAL_MASK) == 0;
        const bool key_emergency = pca_emergency;
        if (pca_emergency && !last_pca_emergency) {
            g_manual_stop_pending = true; // send 0x701 byte7 bit7 now
            ESP_LOGW(TAG, "E-STOP: %s", i2c_status.valid ?
                     "PCA9555 IN4 low" : "PCA9555 input unavailable");
        }
        if (key_emergency) estop_key_release_us = 0;
        else if (last_pca_emergency)
            estop_key_release_us = esp_timer_get_time();
        last_pca_emergency = pca_emergency;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.pca_emergency = pca_emergency;
        if (key_emergency) g_bot.estop_hold = true;
        if (key_emergency || g_bot.estop_hold) {
            g_follow_enabled = false;
            g_bot.follow_enabled = false;
            g_bot.sL = g_bot.sR = 0;
            g_bot.state = S_ESTOP;
        }
        xSemaphoreGive(g_lock);

        const SweeperCan::Status can_status = g_can.pollStatus();
        if (can_status.valid) {
            const int64_t status_rx_us = esp_timer_get_time();
            last_can_status_rx = status_rx_us;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.can_voltage_decivolts = can_status.battery_decivolts;
            g_bot.can_current_deciamps = can_status.current_deciamps;
            g_bot.can_motor1_rpm = can_status.motor1_rpm;
            g_bot.can_motor2_rpm = can_status.motor2_rpm;
            g_bot.can_brake_applied = can_status.brake_applied;
            g_bot.can_emergency = can_status.emergency;
            g_bot.can_rx_ok = true;
            g_bot.can_rx_age_ms = 0;
            if (can_status.emergency) {
                g_follow_enabled = false;
                g_bot.follow_enabled = false;
                g_bot.sL = g_bot.sR = 0;
                g_bot.state = S_ESTOP;
                g_bot.estop_hold = true;
            } else if (g_bot.estop_hold && !key_emergency &&
                       estop_key_release_us != 0 &&
                       status_rx_us - estop_key_release_us >= ESTOP_CLEAR_CONFIRM_US) {
                // Key released and a fresh STM32 status reports no latched
                // E-stop (STM32 was restarted): leave S_ESTOP.
                g_bot.estop_hold = false;
                estop_key_release_us = 0;
                if (g_bot.state == S_ESTOP) g_bot.state = S_IDLE;
            }
            xSemaphoreGive(g_lock);
        }
        const int64_t can_age_ms = last_can_status_rx == 0 ? 65535 :
            (esp_timer_get_time() - last_can_status_rx) / 1000;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.can_rx_age_ms = can_age_ms > 65535 ? 65535 : (uint16_t)can_age_ms;
        g_bot.can_rx_ok = last_can_status_rx != 0 && can_age_ms <= 500;
        const bool lift_inhibited = g_bot.pca_emergency || g_bot.can_emergency ||
                                    g_bot.state == S_ESTOP;
        xSemaphoreGive(g_lock);
        bool lift_touch_timed_out = false;
        const unsigned touch_lift_keys = SweeperUI::liftKeys(&lift_touch_timed_out);
        const unsigned pca_lift_keys = i2c_status.valid
            ? ((i2c_status.inputs >> 2) & 0x03u) : 0u;
        const unsigned lift_keys = g_lift.update(
            touch_lift_keys | pca_lift_keys, lift_inhibited);

        /* Setting 15 changes only the ranging input source:
           SIMULATION = UART D frames, REAL = ESP-NOW Tag frames. */
        const bool sim_enabled = simulation_enabled();
        if (sim_enabled != last_sim_enabled) {
                g_three_anchor_source = false;
            g_range_kalman_a0.reset();g_range_kalman_a1.reset();g_angle_kalman.reset();
            last_rx = 0;
            g_last_valid_ranges_us = 0;
            g_last_complete_ranges_us = 0;
            g_range_sample_substituted = false;
            g_range_pair_error = false;
            g_raw_shadow_crossed = false;
            g_raw_balance_valid = false;
            g_previous_raw_left = g_previous_raw_right = 0.0f;
            g_previous_raw_balance_delta = 0.0f;
            g_last_geometry_pair={0,0,false,false};g_last_geometry_pair_us=0;
            g_display_range_l = g_display_range_r = 0;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.sL = g_bot.sR = 0;
            g_bot.mask = 0;
            memset(g_bot.tag_distance_cm, 0, sizeof(g_bot.tag_distance_cm));
            g_bot.tag_anchor_mask = 0;
            g_bot.tag_packet_version = 0;
            g_bot.uwb_two_anchor_mode = false;
            g_bot.uwb_pair_sample_us = 0;
            g_pair_front_confirmed.store(false);
            g_bot.target_pose_valid = false;
            g_bot.uwb_pose_estimated = false;
            g_bot.uwb_angle_held = false;
            g_bot.target_ranges_held = false;
            g_bot.target_geometry_shadow = false;
            g_bot.target_range_pair_error = false;
            g_bot.state = g_follow_enabled ? S_NOSIG : S_IDLE;
            xSemaphoreGive(g_lock);
            last_sim_enabled = sim_enabled;
            ESP_LOGI(TAG, "Follow input changed to %s",
                     sim_enabled ? "UART_SIMULATOR" : "ESPNOW_TAG");
        }

        SweeperUart::Frame uart_frame = poll_usb_console();
        const bool uart_from_usb = uart_frame.valid;
        if (!uart_frame.valid) uart_frame = g_uart.poll(0);
        if (uart_frame.valid &&
            uart_frame.type == SweeperUart::Frame::Type::ConfigGet) {
            if (uart_from_usb) config_usb_subscribed = true;
            else config_uart_subscribed = true;
            send_follow_config(uart_from_usb);
        }
        if (uart_frame.valid && uart_frame.type == SweeperUart::Frame::Type::TurnSet) {
            SweeperUI::setFollowTurnRpm(uart_frame.turn_rpm);
            send_follow_config(uart_from_usb);
        }
        if (uart_frame.valid &&
            uart_frame.type == SweeperUart::Frame::Type::ConfigSet) {
            if (uart_from_usb) config_usb_subscribed = true;
            else config_uart_subscribed = true;
            const bool saved = SweeperUI::setFollowSimulatorSettings(
                uart_frame.config_max_speed_m_s,
                uart_frame.config_stop_distance_mm,
                uart_frame.config_max_estimate_distance_m,
                uart_frame.config_near_speed_m_s,
                uart_frame.config_decel_time_s,
                uart_frame.config_accel_time_s,
                uart_frame.config_turn_gain,
                uart_frame.config_turn_pwm_percent);
            if (saved) {
                write_serial_response(uart_from_usb, "ACK,CFG,SAVED\n");
                send_follow_config(uart_from_usb);
            } else {
                write_serial_response(uart_from_usb, "ERR,CFG,RANGE\n");
            }
        }

        /* Push settings changed from the EZEV menu to both serial paths. */
        const float current_follow_config[8] = {
            SweeperUI::settingValue(2), SweeperUI::settingValue(0),
            SweeperUI::settingValue(1), SweeperUI::settingValue(3),
            SweeperUI::settingValue(4), SweeperUI::settingValue(5),
            SweeperUI::settingValue(23),
            SweeperUI::settingValue(24)
        };
        bool follow_config_changed = false;
        for (int i = 0; i < 8; ++i) {
            if (current_follow_config[i] != published_follow_config[i]) {
                follow_config_changed = true;
                published_follow_config[i] = current_follow_config[i];
            }
        }
        if (follow_config_changed) {
            if (config_usb_subscribed) send_follow_config(true);
            if (config_uart_subscribed) send_follow_config(false);
        }
        if (uart_frame.valid &&
            uart_frame.type == SweeperUart::Frame::Type::Distance) {
            char ack[64];
            snprintf(ack, sizeof(ack), "ACK,D,%d,%d,%u\n",
                     uart_frame.dL, uart_frame.dR,
                     (unsigned)uart_frame.mask);
            if (uart_from_usb) {
                printf("%s", ack);
                fflush(stdout);
            } else {
                g_uart.writeLine(ack);
            }

            robot_t local;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            local = g_bot;
            xSemaphoreGive(g_lock);
            local.uart_command_valid = true;
            local.uart_command_type = 2;
            local.uart_command_left = uart_frame.dL;
            local.uart_command_right = uart_frame.dR;
            local.uart_command_mask = uart_frame.mask;

            /* Web Serial arrives through USB Serial/JTAG and is always the
               simulator source. Product UART1 remains selectable by setting
               15 so changing to a real Tag only changes the input source. */
            const bool use_uart_distance = uart_from_usb || sim_enabled;
            if (use_uart_distance) {
                last_rx = esp_timer_get_time();
                int16_t filtered_l = uart_frame.dL;
                int16_t filtered_r = uart_frame.dR;
                const uint8_t filtered_mask = filter_uwb_ranges(uart_frame.dL, uart_frame.dR,
                                  uart_frame.mask, filtered_l, filtered_r);
                local.dL = filtered_l;
                local.dR = filtered_r;
                local.mask = filtered_mask;
                local.tag_adc0 = uart_frame.adc0;
                local.tag_adc1 = uart_frame.adc1;
                local.remote_age_ms = 0;
                update_target_pose(&local);
                select_follow_pose(&local);
                if (g_follow_enabled) {
                    calc_drive(&local);
                    if (selected_follow_source() == FollowSource::Uwb)
                        apply_uwb_dropout_deceleration(&local);
                    limit_lidar_bridge_command(&local);
                }
                local.follow_enabled = g_follow_enabled;

                /* Output feedback is published by the periodic CAN producer. */
            }
            store_control_state(local);
        }
        if (uart_frame.valid &&
            uart_frame.type == SweeperUart::Frame::Type::Motor) {
            uart_timeout_reported = false;
            char ack[48];
            snprintf(ack, sizeof(ack), "ACK,M,%d,%d,%u\n",
                     uart_frame.motor_left, uart_frame.motor_right,
                     uart_frame.motor_enable ? 1u : 0u);
            if (uart_from_usb) {
                printf("%s", ack);
                fflush(stdout);
            } else {
                g_uart.writeLine(ack);
            }

            robot_t local;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            local = g_bot;
            xSemaphoreGive(g_lock);
            local.uart_command_valid = true;
            local.uart_command_type = 1;
            local.uart_command_left = uart_frame.motor_left;
            local.uart_command_right = uart_frame.motor_right;
            local.uart_command_mask = 0;
            local.uart_command_enable = uart_frame.motor_enable;

            /* Direct simulator motor values are allowed only while FOLLOW is
               armed. Receiving an M frame must never turn FOLLOW back off. */
            if (g_follow_enabled) {
                last_uart_motor_rx = esp_timer_get_time();
                last_rx = last_uart_motor_rx;
                uart_motor_active = uart_frame.motor_enable;
                local.sL = uart_frame.motor_enable ? uart_frame.motor_left : 0;
                local.sR = uart_frame.motor_enable ? uart_frame.motor_right : 0;
                local.state = uart_frame.motor_enable ? S_FOLLOW : S_IDLE;
            } else {
                uart_motor_active = false;
            }
            local.follow_enabled = g_follow_enabled;
            store_control_state(local);
        }

        if (uart_motor_active &&
            esp_timer_get_time() - last_uart_motor_rx > DATA_TO_MS * 1000LL) {
            uart_motor_active = false;
            if (!uart_timeout_reported) {
                ESP_LOGW(TAG, "UART motor command timeout - E-STOP");
                uart_timeout_reported = true;
            }
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.sL = g_bot.sR = 0;
            g_bot.state = S_NOSIG;
            xSemaphoreGive(g_lock);
        }

        /* ── UART 폴링 (SweeperUart가 버퍼 관리) ──────── */
        static CirDiagnostics::Receiver cir_receiver;
        const int64_t cir_now = esp_timer_get_time();
        if (cir_receiver.expire(cir_now))
            ESP_LOGW("CIR", "Incomplete capture expired");
        SweeperEspNow::CirFrame cir_frame;
        for (int count = 0; count < 4 && g_espnow.pollCir(cir_frame); ++count) {
            if (cir_now-cir_frame.received_us > CirDiagnostics::kTimeoutUs) {
                ESP_LOGW("CIR", "Queued chunk expired");
                continue;
            }
            const auto event = cir_receiver.accept(cir_frame.relay,cir_frame.received_us);
            if (event == CirDiagnostics::Receiver::Event::Complete) {
                const auto &m = cir_receiver.metadata();
                const auto a = cir_receiver.analyze();
                const auto *mac = cir_receiver.source();
                ESP_LOGI("CIR", "id=%lu session=%lu A%u frame=RESULT raw=%d samples=%u noise=%.1f peak=%.1f peak_index=%u fp=%.2f early=%d usable=%u read_us=%lu",
                    (unsigned long)m.capture_id,(unsigned long)m.session_id,m.anchor,m.raw_cm,
                    CIR_SAMPLES,(double)a.noise,(double)a.peak,a.peak_index,
                    (double)a.first_path,a.early_index,a.usable,(unsigned long)m.read_us);
                // Only the active TAG session may influence ranging quality.
                if (SweeperUI::anchorCount() == 3 &&
                    !memcmp(mac,g_cir_source_mac,6) && g_cir_source_valid)
                    g_ranging.observeCir(m,a,cir_frame.received_us);
            } else if (event == CirDiagnostics::Receiver::Event::Invalid ||
                       event == CirDiagnostics::Receiver::Event::Conflict ||
                       event == CirDiagnostics::Receiver::Event::Stale) {
                ESP_LOGW("CIR","Rejected chunk reason=%u",(unsigned)event);
            }
        }
        SweeperEspNow::Frame frame = g_espnow.poll(pdMS_TO_TICKS(10));

        if (!sim_enabled && frame.valid &&
            (!have_sequence || frame.packet.sequence != last_sequence)) {
            memcpy(g_cir_source_mac,frame.source_mac,6);
            g_cir_source_valid = true;
            last_rx = esp_timer_get_time();

            const uint16_t sequence_delta =
                (uint16_t)(frame.packet.sequence - last_sequence);
            const bool new_sequence = !have_sequence || sequence_delta != 0;
            last_sequence = frame.packet.sequence;
            have_sequence = true;
            int16_t frame_filtered_l = frame.packet.distance_cm[0];
            int16_t frame_filtered_r = frame.packet.distance_cm[1];
            const bool two_anchors = SweeperUI::anchorCount() == 2;
            static TagRemoteProtocol::MeasurementClock pair_clock;
            static bool previous_two_anchors = false;
            static uint8_t pair_mask = 0;
            static const char *last_pair_result = nullptr;
            bool new_pair = false;
            if (previous_two_anchors != two_anchors) {
                pair_clock = {};
                pair_mask = 0;
                last_pair_result = nullptr;
                g_pair_front_confirmed.store(false);
                g_uwb_filter_reset.store(true);
                g_follow_control_reset.store(true);
                previous_two_anchors = two_anchors;
            }
            uint8_t filtered_mask = 0;
            if (two_anchors) {
                new_pair = pair_clock.observe(frame.packet, frame.received_us);
                if (pair_clock.session_changed) {
                    g_uwb_filter_reset.store(true);
                    g_pair_front_confirmed.store(false);
                }
                if (new_pair && pair_clock.fresh(last_rx)) {
                    pair_mask = filter_uwb_ranges(frame_filtered_l, frame_filtered_r,
                        frame.packet.valid_mask & 3, frame_filtered_l, frame_filtered_r);
                }
                if (pair_clock.fresh(last_rx) && !g_uwb_filter_reset.load()) {
                    filtered_mask = pair_mask;
                    frame_filtered_l = g_display_range_l;
                    frame_filtered_r = g_display_range_r;
                }
            } else {
                filtered_mask = process_projected_ranges(frame.packet, frame.received_us,
                                                        frame_filtered_l, frame_filtered_r);
            }
            static int64_t last_range_diagnostic = 0;
            if (!two_anchors && last_rx - last_range_diagnostic >= 500000) {
                last_range_diagnostic = last_rx;
                ESP_LOGI("UWB_RANGE", "raw=%d,%d,%d mask=0x%02X kalman=%d,%d,%.1f valid=%u held=%u projection=%s residual=%.1fcm configured=%u pair_scale=%.6f processing=POSE_KALMAN",
                    frame.packet.distance_cm[0], frame.packet.distance_cm[1],
                    frame.packet.distance_cm[2],
                    frame.packet.valid_mask, frame_filtered_l, frame_filtered_r,
                    (double)g_input_a2_cm,
                    filtered_mask == 3, g_range_sample_substituted,
                    UwbGeometry::projectionStatusText(g_projection_status),
                    (double)g_projection_residual_cm,
                    g_projected_installation.configured,
                    (double)g_projection_pair_scale);
                ESP_LOGI("UWB_SAMPLE", "v=%u session=%lu measurement=%u age=%lldms new=%u updates=%lu repeats=%lu",
                    frame.packet.version, (unsigned long)frame.packet.session_id,
                    frame.packet.measurement_sequence,
                    (long long)((last_rx - g_ranging.clock().sampled_us) / 1000),
                    g_range_measurement_new,
                    (unsigned long)g_range_measurements, (unsigned long)g_range_repeats);
                char diagnostic_line[768];
                int diagnostic_length = snprintf(diagnostic_line, sizeof(diagnostic_line),
                    "UWB_DIAG,%u", frame.packet.measurement_sequence);
                for (int i = 0; i < 3 && diagnostic_length > 0 &&
                     diagnostic_length < (int)sizeof(diagnostic_line); ++i) {
                    diagnostic_length += snprintf(diagnostic_line + diagnostic_length,
                        sizeof(diagnostic_line) - diagnostic_length,
                        ",%d,%d,%d,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu",
                        frame.packet.sts_quality[i],
                        frame.packet.first_path_cdbm[i],
                        frame.packet.received_cdbm[i],
                        frame.packet.last_result[i],
                        (unsigned long)frame.packet.success[i],
                        (unsigned long)frame.packet.failure[i],
                        (unsigned long)frame.packet.timeout[i],
                        (unsigned long)frame.packet.crc_error[i],
                        (unsigned long)frame.packet.sts_error[i],
                        (unsigned long)frame.packet.responder_poll_rx[i],
                        (unsigned long)frame.packet.responder_response_tx_ok[i],
                        (unsigned long)frame.packet.responder_response_tx_fail[i],
                        (unsigned long)frame.packet.responder_final_rx[i],
                        (unsigned long)frame.packet.responder_result_tx_ok[i],
                        (unsigned long)frame.packet.responder_result_tx_fail[i]);
                }
                if (diagnostic_length > 0 && diagnostic_length < (int)sizeof(diagnostic_line)-1) {
                    diagnostic_line[diagnostic_length++] = '\n';
                    diagnostic_line[diagnostic_length] = 0;
                    printf("%s", diagnostic_line);
                    fflush(stdout);
                }
                const auto &ranging = g_ranging.result();
                ESP_LOGI("UWB_MIN", "policy=MIN5_200MS values=%.1f,%.1f,%.1f counts=%u,%u,%u ages=%lld,%lld,%lldms",
                    (double)ranging.minimum_cm[0],(double)ranging.minimum_cm[1],
                    (double)ranging.minimum_cm[2],ranging.minimum_count[0],
                    ranging.minimum_count[1],ranging.minimum_count[2],
                    ranging.minimum_sampled_us[0] > 0 ?
                        (long long)((last_rx-ranging.minimum_sampled_us[0])/1000) : -1LL,
                    ranging.minimum_sampled_us[1] > 0 ?
                        (long long)((last_rx-ranging.minimum_sampled_us[1])/1000) : -1LL,
                    ranging.minimum_sampled_us[2] > 0 ?
                        (long long)((last_rx-ranging.minimum_sampled_us[2])/1000) : -1LL);
                ESP_LOGI("UWB_FILTER", "quality=%s,%s,%s diagnostics=0x%02X rejected=0x%02X reacquired=0x%02X corrected=%u predicted=%u angle_held=%u extracted=%.1f,%+.1f filtered=%.1f,%+.1f correction=%+.1f,%+.1f fit_rms=%.1f angle_sigma=%.1f limit=%.0f bias=%.1f,%.1f model=POSITIVE_PATH cir=0x%02X",
                    UwbRanging::pathQualityText(ranging.quality[0]),
                    UwbRanging::pathQualityText(ranging.quality[1]),
                    UwbRanging::pathQualityText(ranging.quality[2]),
                    ranging.diagnostic_mask, ranging.rejected_mask, ranging.reacquired_mask,
                    ranging.corrected, ranging.predicted,
                    ranging.angle_held,
                    (double)ranging.extracted.distance_cm, (double)ranging.extracted.angle_deg,
                    (double)ranging.pose.distance_cm, (double)ranging.pose.angle_deg,
                    (double)ranging.correction_cm[0], (double)ranging.correction_cm[1],
                    (double)ranging.fit_rms_cm, (double)ranging.extracted.angle_error_deg,
                    (double)UwbGeometry::kRearCorrectionLimitCm,
                    (double)ranging.reflection_bias_cm[0],
                    (double)ranging.reflection_bias_cm[1],ranging.cir_mask);
            }

            /* 로컬 복사 후 계산 */
            robot_t local;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            local = g_bot;
            xSemaphoreGive(g_lock);

            local.dL = frame_filtered_l;
            local.dR = frame_filtered_r;
            local.mask = filtered_mask;
            local.tag_adc0 = frame.packet.adc0_raw;
            local.tag_adc1 = frame.packet.adc1_raw;
            local.remote_age_ms = 0;
            local.remote_keys = frame.packet.key_state;
            local.remote_rssi = frame.rssi;

            const uint8_t remote_code = frame.packet.key_state;
            if ((remote_code & 15) == 0) remote_release_required = false;
            if (!remote_release_required && new_sequence && remote_code != last_remote_code) {
                ESP_LOGI(TAG,
                         "TAG RX mac=%02X:%02X:%02X:%02X:%02X:%02X rssi=%d seq=%u keys=0x%02X A0=%dcm A1=%dcm A2=%dcm A3=%dcm valid=0x%02X",
                         frame.source_mac[0], frame.source_mac[1], frame.source_mac[2],
                         frame.source_mac[3], frame.source_mac[4], frame.source_mac[5],
                         frame.rssi, frame.packet.sequence, remote_code,
                         frame.packet.distance_cm[0], frame.packet.distance_cm[1],
                         two_anchors ? 0 : frame.packet.distance_cm[2],
                         two_anchors ? 0 : frame.packet.distance_cm[3],
                         frame.packet.valid_mask & (two_anchors ? 3 : 0xff));
                const uint8_t previous_code = last_remote_code;
                last_remote_code = remote_code;
                apply_remote_code(remote_code, previous_code);
                remote_motion_active = RemoteDrive::mix(remote_code, 1).valid;
                xSemaphoreTake(g_lock, portMAX_DELAY);
                local = g_bot;
                xSemaphoreGive(g_lock);
                local.dL = frame_filtered_l;
                local.dR = frame_filtered_r;
                local.mask = filtered_mask;
                local.tag_adc0 = frame.packet.adc0_raw;
                local.tag_adc1 = frame.packet.adc1_raw;
            }
            for (size_t i = 0; i < TagRemoteProtocol::kAnchorSlots; ++i)
                local.tag_distance_cm[i] = two_anchors && i >= 2 ? 0 : frame.packet.distance_cm[i];
            local.tag_anchor_mask = frame.packet.valid_mask & (two_anchors ? 3 : 0xff);
            if (!(two_anchors ? pair_clock : g_ranging.clock()).fresh(esp_timer_get_time()))
                local.tag_anchor_mask = 0;
            for (size_t i = 0; i < TagRemoteProtocol::kAnchorSlots; ++i) {
                if (local.tag_distance_cm[i] <= 0)
                    local.tag_anchor_mask &= (uint8_t)~(1U << i);
            }
            local.tag_packet_version = frame.packet.version;
            local.remote_age_ms = 0;
            local.remote_keys = frame.packet.key_state;
            local.remote_rssi = frame.rssi;
            const bool same_pair_tracking = local.uwb_two_anchor_mode && two_anchors &&
                !pair_clock.session_changed;
            if (!same_pair_tracking) {
                local.uwb_pair_sample_us = 0;
                if (two_anchors) local.uwb_pose_valid = false;
            }
            local.uwb_two_anchor_mode = two_anchors;
            const uint8_t tag_anchor_mask = local.tag_anchor_mask;
            update_target_pose(&local, !two_anchors);
            if (two_anchors && new_pair && local.uwb_pose_valid && !local.target_ranges_held)
                local.uwb_pair_sample_us = pair_clock.sampled_us;
            local.tag_anchor_mask = tag_anchor_mask;
            local.tag_packet_version = frame.packet.version;
            select_follow_pose(&local);
            if (g_follow_enabled) {
                if (two_anchors && selected_follow_source() != FollowSource::Lidar) {
                    const char *pair_result = local.target_pose_valid ?
                        (local.target_ranges_held ? "HOLD" : "OK") :
                        !pair_clock.fresh(last_rx) ? "STALE" :
                        g_uwb_filter_reset.load() ? "FILTER_RESET" :
                        !((frame.packet.valid_mask & 1) && frame.packet.distance_cm[0] > 0) ? "A0_MISSING" :
                        !((frame.packet.valid_mask & 2) && frame.packet.distance_cm[1] > 0) ? "A1_MISSING" :
                        local.target_range_pair_error ? "GEOMETRY" :
                        local.target_ranges_held ? "HELD" :
                        !local.uwb_pose_valid ? "INVALID_POSE" : "FRONT_WAIT";
                    if (!last_pair_result || strcmp(last_pair_result, pair_result) != 0) {
                        ESP_LOGI("UWB_PAIR", "%s pkt=%u seq=%u new=%u age=%lldms raw=%d/%d mask=0x%02X ds=%u/%u held=%u",
                                 pair_result, (unsigned)frame.packet.sequence,
                                 (unsigned)frame.packet.measurement_sequence, (unsigned)new_pair,
                                 (long long)((last_rx - pair_clock.sampled_us) / 1000),
                                 frame.packet.distance_cm[0], frame.packet.distance_cm[1],
                                 (unsigned)(frame.packet.valid_mask & 3),
                                 (unsigned)frame.packet.last_result[0],
                                 (unsigned)frame.packet.last_result[1],
                                 (unsigned)local.target_ranges_held);
                        last_pair_result = pair_result;
                    }
                } else {
                    last_pair_result = nullptr;
                }
                if (two_anchors && local.target_pose_valid && !local.target_ranges_held &&
                    selected_follow_source() != FollowSource::Lidar)
                    g_pair_front_confirmed.store(true);
                const bool uwb_follow = selected_follow_source() == FollowSource::Uwb;
                const bool keep_uwb_command = !two_anchors && uwb_follow && !local.target_pose_valid &&
                    tag_position_within_stop_wait(esp_timer_get_time(), SweeperUI::tagStopWaitMs()) &&
                    (local.state == S_FOLLOW || local.state == S_ALIGN ||
                     local.state == S_TURN_L || local.state == S_TURN_R);
                calc_drive(&local, keep_uwb_command);
                if (uwb_follow && local.uwb_pose_estimated)
                    apply_uwb_dropout_deceleration(&local);
                limit_lidar_bridge_command(&local);
                /* Reaching the stop distance stops only the motors (S_NEAR).
                   FOLLOW stays armed and resumes when the Tag moves away;
                   only an explicit remote/touch command may toggle it. */
                local.follow_enabled = g_follow_enabled;
            } else last_pair_result = nullptr;

            /* 결과 저장 */
            store_control_state(local);

        }

        /* Active input-source dead-man timeout. Manual HMI motion is stopped
           by the button release/STOP event, not by UWB freshness. */
        const int tag_stop_wait_ms = SweeperUI::tagStopWaitMs();
        const int64_t elapsed_ms = last_rx == 0 ? UINT16_MAX :
                                   (esp_timer_get_time() - last_rx) / 1000;
        const bool tag_link_lost = elapsed_ms >= tag_stop_wait_ms;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.remote_age_ms = elapsed_ms > 65535 ? 65535 : (uint16_t)elapsed_ms;
        if (tag_link_lost) g_bot.tag_anchor_mask = 0;
        xSemaphoreGive(g_lock);
        if (remote_motion_active && tag_link_lost) {
            apply_hmi_command(CMD_STOP);
            remote_motion_active = false;
            remote_release_required = true;
            last_remote_code = REMOTE_RELEASE;
            ESP_LOGW(TAG, "Remote timeout: stopped; release direction keys to rearm");
        }
        const int64_t follow_now=esp_timer_get_time();
        if (g_three_anchor_source && g_projected_pose.valid &&
            !g_ranging.fresh(follow_now)) {
            const bool estimated =
                g_projected_pose.status == UwbGeometry::ProjectionStatus::Estimated;
            g_projected_pose.valid = false;
            g_projected_angle_held = false;
            g_projection_status = estimated ? UwbGeometry::ProjectionStatus::EstimateExpired :
                                             UwbGeometry::ProjectionStatus::MissingRanges;
            const bool uwb_selected = selected_follow_source() == FollowSource::Uwb;
            if (uwb_selected) g_follow_control_reset.store(true);
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.uwb_pose_valid = false;
            g_bot.uwb_pose_estimated = false;
            g_bot.uwb_angle_held = false;
            g_bot.tag_projection_status = g_projection_status;
            if (uwb_selected) {
                g_bot.target_pose_valid = false;
            }
            xSemaphoreGive(g_lock);
            ESP_LOGW(TAG, "UWB pose expired: %s",
                     UwbGeometry::projectionStatusText(g_projection_status));
        }
        const bool uwb_ranges_lost = g_three_anchor_source
            ? !tag_position_within_stop_wait(follow_now, tag_stop_wait_ms)
            : g_last_complete_ranges_us == 0 ||
              follow_now - g_last_complete_ranges_us > UWB_LOSS_TO_MS * 1000LL;
        robot_t loss_snapshot;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        loss_snapshot = g_bot;
        xSemaphoreGive(g_lock);
        const int64_t lidar_update_us = g_lidar_target_update_us.load();
        const bool lidar_fresh = lidar_update_us > 0 &&
            follow_now-lidar_update_us <= LIDAR_TARGET_AGE_MS*1000LL;
        const FollowSource follow_source = selected_follow_source();
        const bool bridge_uwb_ok = !tag_link_lost &&
            (loss_snapshot.uwb_two_anchor_mode
                ? (loss_snapshot.target_pose_valid && loss_snapshot.uwb_pair_sample_us > 0 &&
                   follow_now - loss_snapshot.uwb_pair_sample_us <=
                       (loss_snapshot.target_ranges_held ? kPairDropoutHoldUs : 300000))
                : (loss_snapshot.uwb_pose_valid && !loss_snapshot.uwb_angle_held &&
                   !loss_snapshot.uwb_pose_estimated && !loss_snapshot.target_ranges_held &&
                   (loss_snapshot.mask & 3) == 3));
        const bool bridge_lidar_ok = lidar_fresh &&
            loss_snapshot.lidar_target_locked &&
            loss_snapshot.lidar_target_distance_mm > 0;
        const bool selected_source_lost =
            (follow_source == FollowSource::Uwb &&
             (tag_link_lost || uwb_ranges_lost)) ||
            (follow_source == FollowSource::Lidar &&
             (!lidar_fresh || !loss_snapshot.lidar_person_locked)) ||
            (follow_source == FollowSource::Bridge &&
             !bridge_uwb_ok && !bridge_lidar_ok);
        if (g_follow_enabled && selected_source_lost) {
            xSemaphoreTake(g_lock, portMAX_DELAY);
            if (g_bot.state != S_ESTOP && g_bot.state != S_NOSIG) {
                g_bot.sL    = g_bot.sR = 0;
                g_bot.mask = 0;
                g_bot.target_pose_valid = false;
                g_bot.state = S_NOSIG;
                g_bot.follow_enabled = true;
                // A brief loss of the selected control source must not
                // reinitialize the two-anchor distance/bearing filters.
                if (!loss_snapshot.uwb_two_anchor_mode) g_uwb_filter_reset.store(true);
                g_follow_control_reset.store(true);
                ESP_LOGW(TAG, "Follow source %s lost (link=%lld ms, range=%lld ms) - FOLLOW remains armed",
                         follow_source == FollowSource::Lidar ? "LIDAR" :
                         follow_source == FollowSource::Bridge ? "BRIDGE" : "UWB",
                         elapsed_ms,
                         g_last_complete_ranges_us == 0 ? -1LL :
                         (follow_now-g_last_complete_ranges_us)/1000LL);
            }
            xSemaphoreGive(g_lock);
        }

        /* Single periodic 0x701 producer. Manual drive uses independent left
           and right ramps. Reversing direction crosses zero first; releasing
           a direction ramps down instead of stopping abruptly. */
        const int64_t can_command_now = esp_timer_get_time();
        const bool two_anchors_selected = SweeperUI::anchorCount() == 2;
        const bool pair_stop_required = !sim_enabled && follow_source != FollowSource::Lidar &&
            (two_anchors_selected || loss_snapshot.uwb_two_anchor_mode) &&
            (!two_anchors_selected || !loss_snapshot.uwb_two_anchor_mode ||
             !loss_snapshot.target_pose_valid || tag_link_lost ||
             loss_snapshot.uwb_pair_sample_us <= 0 ||
             can_command_now - loss_snapshot.uwb_pair_sample_us >
                 (loss_snapshot.target_ranges_held ? kPairDropoutHoldUs : 300000) ||
             (SweeperUI::cameraEnabled() && !g_pair_front_confirmed.load()));
        const bool projected_stop_required = g_follow_enabled &&
            (pair_stop_required || (g_three_anchor_source && follow_source == FollowSource::Uwb &&
             (tag_link_lost || !tag_position_within_stop_wait(can_command_now, tag_stop_wait_ms))));
        if (g_follow_enabled && pair_stop_required &&
            (can_output_left != 0 || can_output_right != 0)) {
            ESP_LOGI("UWB_PAIR", "STOP pose=%u held=%u mask=0x%02X sample_age=%lldms link_lost=%u front=%u",
                     (unsigned)loss_snapshot.target_pose_valid,
                     (unsigned)loss_snapshot.target_ranges_held, (unsigned)loss_snapshot.mask,
                     loss_snapshot.uwb_pair_sample_us > 0 ? (long long)
                         ((can_command_now - loss_snapshot.uwb_pair_sample_us) / 1000) : -1LL,
                     (unsigned)tag_link_lost,
                     (unsigned)(!SweeperUI::cameraEnabled() || g_pair_front_confirmed.load()));
        }
        const uint8_t requested_lift_bits =
            LiftControl::encode(lift_keys, OtaUpdate::requested());
        if (g_manual_stop_pending || requested_lift_bits != last_lift_bits_tx ||
            can_command_now - last_can_command_tx >= 100000 ||
            (projected_stop_required && (can_output_left != 0 || can_output_right != 0))) {
            int16_t command_left;
            int16_t command_right;
            robot_state_t command_state;
            bool command_can_emergency;
            robot_t drive_snapshot;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            drive_snapshot = g_bot;
            command_left = g_bot.sL;
            command_right = g_bot.sR;
            command_state = g_bot.state;
            command_can_emergency = g_bot.can_emergency;
            xSemaphoreGive(g_lock);
            /* The STM32 latches byte7 bit7 and powers the motor stage off
               until it is rebooted. Use that bit only for an explicit
               E-STOP. A missing follow signal is a zero-speed normal stop so
               the drive can resume when valid ranging data returns. */
            const bool command_emergency = command_state == S_ESTOP ||
                                           command_can_emergency ||
                                           drive_snapshot.pca_emergency;
            const bool manual_command = is_manual_drive_state(command_state);
            const bool follow_command = g_follow_enabled &&
                (command_state == S_FOLLOW || command_state == S_ALIGN ||
                 command_state == S_TURN_L || command_state == S_TURN_R);
            if (manual_command) g_drive_follow_timing = false;
            else if (g_follow_enabled) g_drive_follow_timing = true;
            const float ramp_acceleration_time_s = std::clamp(
                SweeperUI::settingValue(
                    DriveTiming::accelIndex(g_drive_follow_timing)),
                0.5f, 5.0f);
            const float ramp_deceleration_time_s = std::clamp(
                SweeperUI::settingValue(
                    DriveTiming::decelIndex(g_drive_follow_timing)),
                0.5f, 5.0f);
            const float ramp_dt_s = std::clamp(
                (float)(can_command_now - last_can_command_tx) * 0.000001f,
                0.001f, 0.100f);
            if (command_emergency) {
                g_manual_jog.cancel();
                g_jog_force_zero = false;
                can_output_left = 0;
                can_output_right = 0;
                left_command_ramp.reset();
                right_command_ramp.reset();
                motion_ramp_active = false;
            } else if (g_manual_stop_pending || g_jog_force_zero) {
                can_output_left = can_output_right = 0;
                left_command_ramp.reset();
                right_command_ramp.reset();
                motion_ramp_active = false;
                g_jog_force_zero = false;
            } else if (g_manual_jog.active()) {
                const bool pulse = g_manual_jog.output(can_command_now);
                can_output_left = pulse ? command_left : 0;
                can_output_right = pulse ? command_right : 0;
                left_command_ramp.reset(
                    (float)can_output_left / (float)MOTOR_MAX_RPM);
                right_command_ramp.reset(
                    (float)can_output_right / (float)MOTOR_MAX_RPM);
                motion_ramp_active = false;
                if (!g_manual_jog.active()) {
                    xSemaphoreTake(g_lock, portMAX_DELAY);
                    g_bot.sL = g_bot.sR = 0;
                    g_bot.state = S_IDLE;
                    xSemaphoreGive(g_lock);
                    command_state = S_IDLE;
                }
            } else if (manual_command || follow_command || motion_ramp_active) {
                RemoteDrive::Command target = {
                    (manual_command || follow_command)
                        ? std::clamp((int)command_left, -MOTOR_MAX_RPM, MOTOR_MAX_RPM) : 0,
                    (manual_command || follow_command)
                        ? std::clamp((int)command_right, -MOTOR_MAX_RPM, MOTOR_MAX_RPM) : 0,
                    true
                };
                if (manual_command) {
                    target = RemoteDrive::limit(target,
                        MOTOR_MAX_RPM * SweeperUI::manualSpeedLimitPercent() / 100);
                }
                can_output_left = (int16_t)lroundf(
                    left_command_ramp.update(
                        (float)target.left / (float)MOTOR_MAX_RPM,
                        ramp_acceleration_time_s, ramp_deceleration_time_s,
                        ramp_dt_s) * MOTOR_MAX_RPM);
                can_output_right = (int16_t)lroundf(
                    right_command_ramp.update(
                        (float)target.right / (float)MOTOR_MAX_RPM,
                        ramp_acceleration_time_s, ramp_deceleration_time_s,
                        ramp_dt_s) * MOTOR_MAX_RPM);
                motion_ramp_active = manual_command || follow_command ||
                    can_output_left != 0 || can_output_right != 0;
            } else {
                can_output_left = can_output_right = 0;
                left_command_ramp.reset();
                right_command_ramp.reset();
            }

            /* Apply the follow pivot ceiling after ramping as well. */
            const bool follow_pivot_command = follow_command &&
                FollowTurnLimit::pivot(command_left,command_right);
            if (follow_pivot_command) {
                const int16_t limited_left = (int16_t)FollowTurnLimit::apply(can_output_left,
                    SweeperUI::settingValue(24),MOTOR_MAX_RPM);
                const int16_t limited_right = (int16_t)FollowTurnLimit::apply(can_output_right,
                    SweeperUI::settingValue(24),MOTOR_MAX_RPM);
                if (limited_left != can_output_left)
                    left_command_ramp.reset(
                        (float)limited_left / (float)MOTOR_MAX_RPM);
                if (limited_right != can_output_right)
                    right_command_ramp.reset(
                        (float)limited_right / (float)MOTOR_MAX_RPM);
                can_output_left = limited_left;
                can_output_right = limited_right;
            }

            if (projected_stop_required) {
                can_output_left = can_output_right = 0;
                left_command_ramp.reset();
                right_command_ramp.reset();
                motion_ramp_active = false;
            } else if (g_follow_enabled && g_three_anchor_source &&
                       selected_follow_source() == FollowSource::Uwb &&
                       drive_snapshot.uwb_pose_estimated) {
                const auto limited = UwbGeometry::limitPairCommand(
                    can_output_left, can_output_right, g_pair_command_ceiling,
                    can_command_now-g_projected_pose_us);
                if (limited.left != can_output_left)
                    left_command_ramp.reset(
                        (float)limited.left / (float)MOTOR_MAX_RPM);
                if (limited.right != can_output_right)
                    right_command_ramp.reset(
                        (float)limited.right / (float)MOTOR_MAX_RPM);
                can_output_left = (int16_t)limited.left;
                can_output_right = (int16_t)limited.right;
            }

            if (g_anchor_measurement_active) {
                can_output_left = can_output_right = 0;
                g_follow_enabled = false;
                left_command_ramp.reset();
                right_command_ramp.reset();
                motion_ramp_active = false;
            }

            if (OtaUpdate::requested() ||
                (follow_command && g_lidar_reverse_blocked.load())) {
                can_output_left = can_output_right = 0;
                left_command_ramp.reset();
                right_command_ramp.reset();
                motion_ramp_active = false;
            }
            if (!g_drive_follow_timing) {
                const int maximum = MOTOR_MAX_RPM * SweeperUI::manualSpeedLimitPercent() / 100;
                const auto limited = RemoteDrive::limit(
                    {can_output_left, can_output_right, true}, maximum);
                if (limited.left != can_output_left || limited.right != can_output_right) {
                    left_command_ramp.reset((float)limited.left / (float)MOTOR_MAX_RPM);
                    right_command_ramp.reset((float)limited.right / (float)MOTOR_MAX_RPM);
                }
                can_output_left = (int16_t)limited.left;
                can_output_right = (int16_t)limited.right;
            }
            const int16_t tx_left = rpm_to_can_command(can_output_left);
            const int16_t tx_right = rpm_to_can_command(can_output_right);
            const bool command_enable = tx_left != 0 || tx_right != 0;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.can_command_left = tx_left;
            g_bot.can_command_right = tx_right;
            xSemaphoreGive(g_lock);
            const bool tx_ok = g_can.sendDrive(tx_left, tx_right, command_enable,
                                               command_emergency,
                                               SweeperUI::settingValue(9),
                                               OtaUpdate::requested() ? 0u : lift_keys);
            const uint8_t lift_bits_tx = LiftControl::encode(
                lift_keys, command_emergency || OtaUpdate::requested());
            if (tx_ok && lift_bits_tx != last_lift_bits_tx) {
                if (lift_bits_tx == 0 && lift_touch_timed_out)
                    ESP_LOGW("LIFT", "Touch polling timed out while the button was held");
                ESP_LOGI("LIFT", "CAN 0x701 byte6=0x%02X", (unsigned)lift_bits_tx);
                last_lift_bits_tx = lift_bits_tx;
            }
            robot_t tx_snapshot;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            g_bot.lift_bits = tx_ok ? lift_bits_tx : 0;
            tx_snapshot = g_bot;
            xSemaphoreGive(g_lock);
            static uint32_t tx_sequence = 0;
            char ctrl[160];
            // These are the exact 0x701 values after ramping and stop handling.
            // tx_ok means accepted by TWAI, not proof of physical movement.
            snprintf(ctrl, sizeof(ctrl),
                     "CTRL,%d,%d,%d,%d,%u,%s,%u,%u,%u,%lu,%u,%u\n",
                     tx_left, tx_right, tx_snapshot.can_motor1_rpm,
                     tx_snapshot.can_motor2_rpm, tx_snapshot.can_rx_ok ? 1u : 0u,
                     SweeperUI::stateText(command_state),
                     tx_snapshot.can_voltage_decivolts, tx_snapshot.can_current_deciamps,
                     tx_snapshot.can_rx_age_ms, (unsigned long)++tx_sequence,
                     tx_ok ? 1u : 0u, tx_snapshot.can_brake_applied ? 1u : 0u);
            g_uart.writeLine(ctrl);
            g_espnow.sendFollowStatus(g_follow_enabled);
            if (g_usb_serial_ready) write_serial_response(true, ctrl);
            static float published_width = -1, published_alpha = -1, published_gate = -1;
            const float width = SweeperUI::anchorInstallation().baseline_cm;
            const float alpha = SweeperUI::settingValue(16);
            const float gate = SweeperUI::settingValue(17);
            static UwbGeometry::Installation published_installation;
            static bool installation_published = false;
            const auto installation = SweeperUI::anchorInstallation();
            if (!installation_published ||
                !UwbRanging::Estimator::sameInstallation(installation, published_installation)) {
                char anchor_config[128];
                snprintf(anchor_config, sizeof(anchor_config), "ANCHORCFG,%.0f,%.0f,%.0f,%.0f,%.0f,%u\n",
                    (double)installation.baseline_cm, (double)installation.a0_a2_cm,
                    (double)installation.a1_a2_cm, (double)installation.a2_height_cm,
                    (double)installation.tag_height_cm, installation.configured ? 1u : 0u);
                g_uart.writeLine(anchor_config);
                printf("%s", anchor_config);
                published_installation = installation;
                installation_published = true;
            }
            if (width != published_width || alpha != published_alpha || gate != published_gate) {
                char geometry[96];
                snprintf(geometry, sizeof(geometry), "GEOM,%.1f,%.1f,%.2f,%.1f,%.0f\n",
                    (double)width,
                    (double)UwbGeometry::kLongitudinalGapCm,
                    (double)alpha, (double)gate, (double)UwbGeometry::kAmbiguityErrorMultiplier);
                g_uart.writeLine(geometry);
                if (g_usb_serial_ready) write_serial_response(true, geometry);
                published_width = width; published_alpha = alpha; published_gate = gate;
            }
            char pose[112];
            const bool control_pose_valid = tx_snapshot.target_pose_valid &&
                !tx_snapshot.uwb_angle_held &&
                (tx_snapshot.mask & 3) == 3 &&g_last_complete_ranges_us>0&&
                can_command_now-g_last_complete_ranges_us<=UWB_LOSS_TO_MS*1000LL;
            // Pair telemetry tracks the ranging solution even before FOLLOW
            // starts; selecting/rejecting a control pose cannot flip its sign.
            const bool pair_pose = tx_snapshot.uwb_two_anchor_mode;
            const bool pair_pose_valid = tx_snapshot.uwb_pose_valid &&
                !tx_snapshot.target_range_pair_error && tx_snapshot.uwb_pair_sample_us > 0 &&
                esp_timer_get_time() - tx_snapshot.uwb_pair_sample_us <= kPairDropoutHoldUs;
            const bool pose_valid = pair_pose ? pair_pose_valid : control_pose_valid;
            const float pose_distance_cm = pair_pose ? tx_snapshot.uwb_distance_cm :
                                                      tx_snapshot.target_distance_cm;
            const float pose_angle_deg = pair_pose ? -tx_snapshot.uwb_angle_deg :
                                                    tx_snapshot.target_angle_deg;
            snprintf(pose, sizeof(pose), "POSE,%u,%.1f,%.2f,%d,%d\n",
                pose_valid ? 1u : 0u,
                (double)(pose_distance_cm * 10.0f),
                (double)pose_angle_deg, tx_snapshot.dL, tx_snapshot.dR);
            g_uart.writeLine(pose);
            if (g_usb_serial_ready) write_serial_response(true, pose);
            if (tx_ok) g_manual_stop_pending = false;
            last_can_command_tx = can_command_now;
            if (can_command_now - last_can_command_tx >= 100000)
                last_can_command_tx = can_command_now;
        }

        /* Print a compact status line twice per second. */
        int64_t now = esp_timer_get_time();
        const auto report_i2c = [&] {
            char line[40];
            snprintf(line, sizeof(line), "I2CIO,%u,%02X,%02X,%u,%02X\n",
                     (unsigned)i2c_status.valid, (unsigned)i2c_status.inputs,
                     (unsigned)i2c_status.outputs, (unsigned)i2c_status.error,
                     (unsigned)i2c_status.address_acks);
            if (g_usb_serial_ready) write_serial_response(true, line);
            last_i2c_report_us = now;
        };
        if (now - last_gpio_report_us >= MONITOR_MS * 1000LL) {
            const int adc20_raw = input_state.adc20_valid ? input_state.adc20_raw : -1;
            char gpio_line[64];
            snprintf(gpio_line, sizeof(gpio_line), "GPIOIO,%u,%d,%d,%d,%d\n",
                     (unsigned)(adc20_raw >= 0),
                     (input_state.direction_keys & REMOTE_LEFT) ? 1 : 0,
                     (input_state.direction_keys & REMOTE_RIGHT) ? 1 : 0,
                     input_state.gpio5_high ? 1 : 0, adc20_raw);
            if (g_usb_serial_ready) write_serial_response(true, gpio_line);
            last_gpio_report_us = now;
        }
        // InputManager owns the global PCA/ADC snapshot consumed by control and UI.
        if (input_state.pca_sequence != last_i2c_report_sequence) {
            report_i2c();
            last_i2c_report_sequence = input_state.pca_sequence;
        }
        if (now - last_i2c_report_us >= MONITOR_MS * 1000LL) report_i2c();

        const auto report_adc = [&] {
            // pAN1(AIN1) drives the vehicle throttle mapping; pAN0/pAN2/pAN3
            // share a wider raw range since they are not lever inputs.
            const float norm0 = adc_normalize(adc_status.raw[0],
                ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH);
            const float norm1 = adc_normalize(adc_status.raw[1],
                ADC_THROTTLE_RAW_LOW, ADC_THROTTLE_RAW_HIGH);
            const float norm2 = adc_normalize(adc_status.raw[2],
                ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH);
            const float norm3 = adc_normalize(adc_status.raw[3],
                ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH);
            if (g_usb_serial_ready) {
                char line[136];
                snprintf(line, sizeof(line),
                         "ADC,%u,%d,%d,%d,%d,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f,%.2f,%u\n",
                         (unsigned)adc_status.valid,
                         (int)adc_status.raw[0], (int)adc_status.raw[1],
                         (int)adc_status.raw[2], (int)adc_status.raw[3],
                         (double)adc_status.millivolts[0], (double)adc_status.millivolts[1],
                         (double)adc_status.millivolts[2], (double)adc_status.millivolts[3],
                         (double)norm0, (double)norm1, (double)norm2, (double)norm3,
                         (unsigned)adc_status.error);
                write_serial_response(true, line);
            }
            last_adc_report_us = now;
        };
        if (input_state.adc_sequence != last_adc_report_sequence &&
            now - last_adc_report_us >= 100000) {
            report_adc();
            last_adc_report_sequence = input_state.adc_sequence;
        }
        if (now - last_adc_report_us >= MONITOR_MS * 1000LL) report_adc();

        // PCA9555 supplies manual F/N/R; GPIO3/4 supply Left/Right bits
        // (bit values intentionally match REMOTE_FRONT/REAR/LEFT/RIGHT).
        // F+R or Left+Right together resolves to neutral via RemoteDrive::mix.
        // Touching the FNR tile is a momentary cruise key.
        // Live only during follow-standby so FOLLOW remains the dedicated
        // autonomous toggle.
        const float throttle_vr = adc_status.valid ? adc_normalize(adc_status.raw[1],
            ADC_THROTTLE_RAW_LOW, ADC_THROTTLE_RAW_HIGH) : 0.0f;
        const float speed_limit_vr = adc_status.valid ? adc_normalize(adc_status.raw[2],
            ADC_DEFAULT_RAW_LOW, ADC_DEFAULT_RAW_HIGH) : 0.0f;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.pca_input_bits = input_state.direction_keys;
        g_bot.adc_norm1 = throttle_vr;
        g_bot.adc_norm2 = speed_limit_vr;
        xSemaphoreGive(g_lock);

        if (i2c_status.valid) {
            const uint8_t pca_code = g_follow_enabled ? 0 :
                input_state.direction_keys;
            // F+R together is neutral, as is Left+Right together.
            uint8_t direction_code = pca_code;
            if ((direction_code & 0x03) == 0x03) direction_code &= (uint8_t)~0x03;
            if ((direction_code & 0x0C) == 0x0C) direction_code &= (uint8_t)~0x0C;
            // Keep existing motor-command behavior: turn uses the same
            // throttle and speed-limit demand path as before.
            const bool travelling = (direction_code & 0x03) != 0;
            const float demand = throttle_vr > 0.0f ? throttle_vr
                : (travelling && SweeperUI::cruisePressed() ? 1.0f : 0.0f);
            if (direction_code || last_pca_code)
                apply_remote_code(direction_code, last_pca_code, demand * speed_limit_vr);
            last_pca_code = direction_code;
        }
        if ((now - last_monitor) / 1000 >= MONITOR_MS) {
            robot_t snap;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            snap = g_bot;
            xSemaphoreGive(g_lock);

            int64_t rx_age_ms = last_rx == 0 ? -1 : (now - last_rx) / 1000;
            bool uwb_ok = rx_age_ms >= 0 && rx_age_ms <= DATA_TO_MS &&
                          (!g_three_anchor_source || snap.uwb_pose_valid) &&
                          (snap.mask & 0x03) == 0x03;
            const SweeperCan::Diagnostics can_diag = g_can.diagnostics();

            printf("[STATUS] t=%8lldms state=%-9s UWB=%s age=%4lldms LIDAR_TARGET=%s bridge=%u "
                   "mask=0x%02X dL=%4dcm dR=%4dcm avg=%4dcm diff=%+4dcm ADC0=%4u ADC1=%4u "
                   "motorL=%+5d motorR=%+5d CAN=%s st=%d txq=%lu TEC=%lu REC=%lu fail=%lu buserr=%lu\n",
                   (long long)(now / 1000),
                   SweeperUI::stateText(snap.state),
                   uwb_ok ? "OK" : "LOST",
                   (long long)rx_age_ms,
                   snap.lidar_target_locked ? "LOCK" : "NONE",
                   snap.lidar_bridge_active ? 1u : 0u,
                   (unsigned)snap.mask,
                   snap.dL, snap.dR,
                   (snap.dL + snap.dR) / 2,
                   snap.dR - snap.dL,
                   snap.tag_adc0, snap.tag_adc1,
                   snap.can_command_left, snap.can_command_right,
                   snap.can_ok ? "OK" : "FAIL",
                   can_diag.state, (unsigned long)can_diag.tx_queue,
                   (unsigned long)can_diag.tx_errors,
                   (unsigned long)can_diag.rx_errors,
                   (unsigned long)can_diag.tx_failed,
                   (unsigned long)can_diag.bus_errors);
            fflush(stdout);
            char uart_status[128];
            snprintf(uart_status, sizeof(uart_status),
                     "STATUS,%s,%d,%d,%d,%d,%u,%u,%u,%s,%u\n",
                     SweeperUI::stateText(snap.state), snap.dL, snap.dR,
                     snap.can_command_left, snap.can_command_right,
                     snap.can_ok ? 1u : 0u,
                     snap.can_voltage_decivolts, snap.can_rx_ok ? 1u : 0u,
                     reset_reason_text(g_boot_reset_reason), snap.can_current_deciamps);
            g_uart.writeLine(uart_status);
            /* Web Serial uses USB Serial/JTAG, while a real tag uses UART1.
               Publish the same actual CAN command values on both paths. */
            if (g_usb_serial_ready) {
                printf("%s", uart_status);
                fflush(stdout);
            }
            char anchors[128];
            snprintf(anchors, sizeof(anchors), "ANCHORS,%u,%d,%d,%d,%d,%u,%u\n",
                     (unsigned)snap.tag_packet_version,
                     snap.tag_distance_cm[0], snap.tag_distance_cm[1],
                     snap.tag_distance_cm[2], snap.tag_distance_cm[3],
                     (unsigned)snap.tag_anchor_mask, (unsigned)snap.remote_age_ms);
            g_uart.writeLine(anchors);
            printf("%s", anchors);
            fflush(stdout);
            last_monitor = now;
        }
    }
}

/* ════════════════════════════════════════════════════════════
 *  app_main
 * ════════════════════════════════════════════════════════════ */
/* LD06 receive and 360-degree obstacle monitor. Motor-stop policy is kept
 * outside the driver so it can be tuned after installation tests. */
static void lidar_task(void *arg)
{
    (void)arg;
    bool was_detected = false;
    int64_t last_report_us = 0;
    bool person_locked = false;
    bool target_locked = false;
    int target_matches = 0;
    float target_lidar_cm = 0.0f;
    float target_lidar_angle_deg = 0.0f;
    float tag_range_offset_cm = 0.0f;
    float tag_angle_offset_deg = 0.0f;
    int64_t target_update_us = 0;
    int64_t target_seed_us = 0;
    while (1) {
        Lidar::Frame frame = g_lidar.poll(pdMS_TO_TICKS(20));
        if (!frame.valid) continue;

        uint16_t scan_distance[36];
        uint8_t scan_confidence[36];
        uint16_t tracking_distance[Lidar::kAngleBins];
        uint8_t tracking_confidence[Lidar::kAngleBins];
        const uint8_t min_confidence = (uint8_t)lroundf(SweeperUI::settingValue(18));
        /* PERSON detection is intentionally a little more permissive than
           obstacle display filtering. Several nearby returns are more useful
           than requiring every body/leg point to reach the full threshold. */
        const uint8_t person_min_confidence = (uint8_t)std::max(
            5, (int)lroundf(min_confidence * 0.7f));
        const uint32_t max_age_ms = (uint32_t)lroundf(SweeperUI::settingValue(19));
        const float detect_center_deg = SweeperUI::settingValue(12);
        const float detect_half_width_deg = SweeperUI::settingValue(13) * 0.5f;
        const uint16_t lidar_max_distance_mm = (uint16_t)lroundf(
            SweeperUI::settingValue(20) * 10.0f);
        int scan_count = g_lidar.copyScan(scan_distance, scan_confidence, 36, max_age_ms);
        g_lidar.copyScan(tracking_distance, tracking_confidence,
                         Lidar::kAngleBins, max_age_ms);
        Lidar::Obstacle nearest = g_lidar.closestObstacle(
            detect_center_deg, detect_half_width_deg, lidar_max_distance_mm,
            min_confidence, max_age_ms);
        const uint16_t stop_mm = (uint16_t)lroundf(
            SweeperUI::settingValue(11) * 10.0f);
        Lidar::Obstacle obstacle = g_lidar.closestObstacle(
            detect_center_deg, detect_half_width_deg, stop_mm,
            min_confidence, max_age_ms);
        const auto reverse_obstacle = g_lidar.closestObstacle(
            0.0f, std::min(FollowDirection::kTrackingHalfWidthDeg,
                           std::max(20.0f, detect_half_width_deg)),
            std::max<uint16_t>(stop_mm, (uint16_t)lroundf(SweeperUI::settingValue(0) * 10.0f)),
            min_confidence, max_age_ms);
        g_lidar_reverse_blocked.store(reverse_obstacle.detected);

        robot_t pose_snapshot;
        xSemaphoreTake(g_lock, portMAX_DELAY);
        pose_snapshot = g_bot;
        xSemaphoreGive(g_lock);
        const int64_t now_us = esp_timer_get_time();
        const bool uwb_seed_valid = pose_snapshot.uwb_pose_valid &&
            !pose_snapshot.uwb_angle_held &&
            !pose_snapshot.uwb_pose_estimated &&
            !pose_snapshot.target_ranges_held && (pose_snapshot.mask & 3) == 3 &&
            g_last_complete_ranges_us > 0 &&
            now_us-g_last_complete_ranges_us <= UWB_HOLD_TO_MS*1000LL;

        int best = -1;
        float best_score = 1e9f;
        for (int i = 0; i < Lidar::kAngleBins; ++i) {
            if (!tracking_distance[i] ||
                tracking_confidence[i] < person_min_confidence ||
                tracking_distance[i] > lidar_max_distance_mm) continue;
            const float sector_da = FollowDirection::wrap((float)i);
            if (fabsf(sector_da) > FollowDirection::kTrackingHalfWidthDeg) continue;

            /* Validate the seed as a local cluster before comparing ranges.
               This prevents a single nearest noise return from hiding a
               slightly farther but valid person cluster. */
            int nearby_points = 0;
            int nearby_range_sum = 0;
            for (int dj = -12; dj <= 12; ++dj) {
                const int j = (i + dj + Lidar::kAngleBins) % Lidar::kAngleBins;
                if (!tracking_distance[j] ||
                    tracking_confidence[j] < person_min_confidence ||
                    abs((int)tracking_distance[j] -
                        (int)tracking_distance[i]) > 700) continue;
                ++nearby_points;
                nearby_range_sum += tracking_distance[j];
            }
            if (nearby_points < 2) continue;
            const float cluster_range =
                (float)nearby_range_sum / (float)nearby_points;
            if (cluster_range < best_score) {
                best_score = cluster_range;
                best = i;
            }
        }
        if (best >= 0) {
            float sum_w=0,sum_r=0,sum_x=0,sum_y=0; int cluster_points=0;
            const int best_distance=tracking_distance[best];
            /* PERSON analysis uses the 1-degree scan. Starting at the nearest
               return, collect a loose local group so two legs/body edges are
               enough even when clothing gives weak or intermittent returns. */
            for (int dj=-12;dj<=12;++dj) {
                const int j=(best+dj+Lidar::kAngleBins)%Lidar::kAngleBins;
                if (!tracking_distance[j] ||
                    tracking_confidence[j] < person_min_confidence) continue;
                if (abs((int)tracking_distance[j]-best_distance)>700) continue;
                const float w=std::max(1,(int)tracking_confidence[j]);
                const float a=j*0.01745329252f;
                sum_w+=w;sum_r+=w*tracking_distance[j]*0.1f;
                sum_x+=w*cosf(a);sum_y+=w*sinf(a);++cluster_points;
            }
            /* PERSON is always a multi-point cluster. */
            const bool cluster_valid = cluster_points >= 2;
            if (cluster_valid && sum_w > 0) {
                target_lidar_cm=sum_r/sum_w;
                target_lidar_angle_deg=atan2f(sum_y,sum_x)*57.2957795f;
                if (target_lidar_angle_deg > 180.0f) target_lidar_angle_deg-=360.0f;
                target_update_us=now_us;
                g_lidar_target_update_us.store(now_us);
                person_locked=true;
                if (uwb_seed_valid) {
                    const auto uwb_pose = lidar_centered_uwb_pose(pose_snapshot);
                    float da=-uwb_pose.steering_deg-target_lidar_angle_deg;
                    while (da > 180.0f) da -= 360.0f;
                    while (da < -180.0f) da += 360.0f;
                    const float dr=uwb_pose.distance_cm-target_lidar_cm;
                    if (fabsf(da) <= 15.0f && fabsf(dr) <= 80.0f) {
                        const float ro=std::clamp(dr,-20.0f,80.0f);
                        const float ao=std::clamp(da,-15.0f,15.0f);
                        if (target_matches == 0) {
                            tag_range_offset_cm=ro;
                            tag_angle_offset_deg=ao;
                        } else {
                            tag_range_offset_cm=0.8f*tag_range_offset_cm+0.2f*ro;
                            tag_angle_offset_deg=0.8f*tag_angle_offset_deg+0.2f*ao;
                        }
                        target_seed_us=now_us;
                        if (target_matches < 3) ++target_matches;
                        target_locked=target_matches>=2;
                    } else {
                        target_matches=0;
                        target_locked=false;
                    }
                }
            }
        } else if (uwb_seed_valid) {
            target_matches=0;
            target_locked=false;
        }
        if (target_update_us==0 ||
            now_us-target_update_us>LIDAR_TARGET_AGE_MS*1000LL)
            person_locked=false;
        if (!person_locked || target_seed_us==0 ||
            now_us-target_seed_us>LIDAR_BRIDGE_TO_MS*1000LL)
            target_locked=false;

        xSemaphoreTake(g_lock, portMAX_DELAY);
        g_bot.lidar_ok = scan_count > 0;
        for (int i = 0; i < 36; ++i) {
            g_bot.lidar_distance_mm[i] = scan_distance[i];
            g_bot.lidar_confidence[i] = scan_confidence[i];
        }
        g_bot.lidar_nearest_mm = nearest.detected ? nearest.distance_mm : 0;
        g_bot.lidar_nearest_angle_deg = nearest.detected
            ? (int16_t)lroundf(nearest.angle_deg) : 0;
        g_bot.lidar_person_locked = person_locked;
        g_bot.lidar_target_locked = target_locked && person_locked;
        g_bot.lidar_target_distance_mm = target_locked && person_locked ? (uint16_t)std::clamp(
            (int)lroundf((target_lidar_cm+tag_range_offset_cm)*10.0f),1,65535) : 0;
        g_bot.lidar_target_angle_deg = target_locked && person_locked ? (int16_t)lroundf(
            target_lidar_angle_deg+tag_angle_offset_deg) : 0;
        g_bot.lidar_person_distance_mm = person_locked ? (uint16_t)std::clamp(
            (int)lroundf(target_lidar_cm * 10.0f), 1, 65535) : 0;
        g_bot.lidar_person_angle_deg = person_locked ?
            (int16_t)lroundf(target_lidar_angle_deg) : 0;
        g_bot.lidar_target_age_ms = target_update_us > 0 ? (uint16_t)std::min<int64_t>(
            65535,(now_us-target_update_us)/1000) : UINT16_MAX;
        xSemaphoreGive(g_lock);

        /* LIDAR and BRIDGE modes are driven by LiDAR frame timing rather than
           waiting for the next Tag/UWB packet. */
        if (g_follow_enabled && selected_follow_source() != FollowSource::Uwb) {
            robot_t local;
            xSemaphoreTake(g_lock, portMAX_DELAY);
            local = g_bot;
            xSemaphoreGive(g_lock);
            select_follow_pose(&local);
            calc_drive(&local);
            limit_lidar_bridge_command(&local);
            local.follow_enabled = true;
            store_control_state(local);
        }
        if (obstacle.detected && (!was_detected || now_us - last_report_us >= 500000)) {
            ESP_LOGW(TAG, "LIDAR obstacle: %u mm at %.0f deg (confidence %u)",
                     obstacle.distance_mm, (double)obstacle.angle_deg,
                     obstacle.confidence);
            last_report_us = now_us;
        } else if (!obstacle.detected && was_detected) {
            ESP_LOGI(TAG, "LIDAR obstacle cleared");
        }
        was_detected = obstacle.detected;
    }
}

extern "C" void app_main(void)
{
    const esp_reset_reason_t boot_reset_reason = esp_reset_reason();
    g_boot_reset_reason = boot_reset_reason;
    usb_serial_jtag_driver_config_t usb_serial_config = {
        .tx_buffer_size = 1024,
        .rx_buffer_size = 1024,
    };
    const esp_err_t usb_serial_err =
        usb_serial_jtag_driver_install(&usb_serial_config);
    if (usb_serial_err == ESP_OK) {
        usb_serial_jtag_vfs_use_driver();
        g_usb_serial_ready = true;
        printf("USB_RX_READY\n");
        fflush(stdout);
    } else {
        ESP_LOGE(TAG, "USB Serial/JTAG driver initialization failed: %s",
                 esp_err_to_name(usb_serial_err));
    }
    /* ── NVS ─────────────────────────────────────────── */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);
    bool ota_maintenance = false;
    ESP_ERROR_CHECK(OtaUpdate::loadBootMode(ota_maintenance));

    /* ── 공유 Mutex ──────────────────────────────────── */
    g_lock = xSemaphoreCreateMutex();
    assert(g_lock != NULL);

    /* ESP-NOW receiver: onboard ESP32-C6 through ESP-Hosted/SDIO. */
    const esp_err_t ota_network = ota_maintenance ? ESP_OK : OtaUpdate::prepareNetwork();
    if (ota_network != ESP_OK)
        ESP_LOGE(TAG, "OTA network setup failed: %s", esp_err_to_name(ota_network));
    if (!ota_maintenance && !g_espnow.init()) {
        ESP_LOGE(TAG, "ESP-NOW receiver initialization failed");
    }

    /* Match the proven original relay image and its installation record. */
    nvs_handle_t ota_nvs = 0;
    // Revision 8 adds TAG remote v5 (114-byte diagnostics packet) relay support.
    // Bump this whenever the embedded C6 image changes so deployed P4 units
    // actually push the new image to their onboard C6 after a P4 OTA update.
    static constexpr uint8_t C6_RELAY_IMAGE_VERSION = 9;
    uint8_t relay_installed = 0;
    if (!ota_maintenance && nvs_open("ez_relay", NVS_READWRITE, &ota_nvs) == ESP_OK) {
        nvs_get_u8(ota_nvs, "installed", &relay_installed);
        ESP_LOGI(TAG, "C6 relay version: embedded=%u installed=%u espnow_ready=%d",
                 C6_RELAY_IMAGE_VERSION, relay_installed, (int)g_espnow.isReady());
        if (relay_installed != C6_RELAY_IMAGE_VERSION && g_espnow.isReady()) {
            extern const uint8_t c6_relay_start[] asm("_binary_c6_espnow_relay_bin_start");
            extern const uint8_t c6_relay_end[] asm("_binary_c6_espnow_relay_bin_end");
            const size_t relay_size = c6_relay_end - c6_relay_start;
            ESP_LOGI(TAG, "Updating onboard C6 relay (%u bytes)", (unsigned)relay_size);
            esp_err_t ota_err = esp_hosted_slave_ota_begin();
            for (size_t offset = 0; ota_err == ESP_OK && offset < relay_size; offset += 4096) {
                const size_t chunk = std::min<size_t>(4096, relay_size - offset);
                ota_err = esp_hosted_slave_ota_write(
                    const_cast<uint8_t *>(c6_relay_start + offset), (uint32_t)chunk);
            }
            if (ota_err == ESP_OK) ota_err = esp_hosted_slave_ota_end();
            if (ota_err == ESP_OK) {
                ESP_LOGI(TAG, "C6 relay OTA complete; activating image");
                ota_err = esp_hosted_slave_ota_activate();
            }
            if (ota_err == ESP_OK) {
                esp_err_t save_err = nvs_set_u8(ota_nvs, "installed", C6_RELAY_IMAGE_VERSION);
                if (save_err == ESP_OK) save_err = nvs_commit(ota_nvs);
                if (save_err != ESP_OK) {
                    ESP_LOGE(TAG, "C6 relay version save failed: %s", esp_err_to_name(save_err));
                }
                nvs_close(ota_nvs);
                ESP_LOGI(TAG, "Restarting P4 to reinitialize the updated C6 relay");
                vTaskDelay(pdMS_TO_TICKS(3000));
                esp_restart();
            } else {
                ESP_LOGE(TAG, "C6 relay OTA failed: %s", esp_err_to_name(ota_err));
            }
        }
        nvs_close(ota_nvs);
    }

    /* UART1 is occupied by the UWB anchor, so LD06 uses UART2. */
    if (!ota_maintenance &&
        !g_uart.init(UART_RX_GPIO, UART_PIN_NO_CHANGE, 115200, UART_NUM_1)) {
        ESP_LOGE(TAG, "Simulator/UWB UART initialization failed");
    }

    char boot_status[48];
    snprintf(boot_status, sizeof(boot_status), "BOOT,%s,%d\n",
             reset_reason_text(boot_reset_reason), (int)boot_reset_reason);
    if (!ota_maintenance) g_uart.writeLine(boot_status);
    if (!ota_maintenance && !g_lidar.init(LIDAR_RX_GPIO, LIDAR_PWM_GPIO)) {
        ESP_LOGE(TAG, "LD06 initialization failed");
    }
    /* ── CAN / TWAI 초기화 ───────────────────────────── */
    g_bot.can_ok = g_can.init(CAN_TX_GPIO, CAN_RX_GPIO);
    if (!g_bot.can_ok) {
        ESP_LOGE(TAG, "CAN initialization failed");
    }
    if (ota_maintenance) {
        if (xTaskCreatePinnedToCore(update_stop_task, "ota_stop", 4096, nullptr, 5,
                                    nullptr, 1) != pdPASS) {
            ESP_LOGE(TAG, "OTA stop task creation failed");
            OtaUpdate::finishBoot(false);
            return;
        }
        ESP_ERROR_CHECK(OtaUpdate::start());
    }

    /* ── 디스플레이 + LVGL (BSP) ─────────────────────── */
    /* Use the AS500 partial rendering path. Keep the strip buffer in PSRAM
     * because this controller also allocates UART, LiDAR and CAN resources. */
    bsp_display_cfg_t disp_cfg = {
        .lvgl_port_cfg = ESP_LVGL_PORT_INIT_CONFIG(),
        .buffer_size   = BSP_LCD_DRAW_BUFF_SIZE,
        .double_buffer = BSP_LCD_DRAW_BUFF_DOUBLE,
        .flags = {
            .buff_dma    = false,
            .buff_spiram = true,
            .sw_rotate   = true,
        },
    };
    lv_display_t *disp = bsp_display_start_with_config(&disp_cfg);
    if (disp == NULL) {
        ESP_LOGE(TAG, "Display init FAILED");
        OtaUpdate::finishBoot(false);
        return;
    }
    bsp_display_backlight_on();
    ESP_LOGI(TAG, "Display %dx%d ready", BSP_LCD_H_RES, BSP_LCD_V_RES);

    /* ── UI 생성 ─────────────────────────────────────── */
    if (!bsp_display_lock(portMAX_DELAY)) {
        ESP_LOGE(TAG, "LVGL lock FAILED");
        OtaUpdate::finishBoot(false);
        return;
    }
    if (ota_maintenance) OtaUpdate::showScreen(true);
    else {
        g_ui.init(g_bot.can_ok);
        lv_display_add_event_cb(disp, display_diagnostic_cb, LV_EVENT_ALL, nullptr);
    }
    ESP_LOGI(TAG, "Heap after UI: internal=%lu largest=%lu",
             (unsigned long)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned long)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
    if (!ota_maintenance) {
        lv_timer_create(lvgl_tick_cb, 50, NULL);
        lv_timer_create(direction_ui_tick_cb, 10, NULL);
    }
    bsp_display_unlock();
    if (ota_maintenance) {
        ESP_LOGI(TAG, "P4 maintenance mode: motion and ESP-NOW disabled");
        return;
    }
    const bool input_task_ready = InputManager::instance().start();
    if (!input_task_ready)
        ESP_LOGE(TAG, "Input manager task creation failed; motion task will remain stopped");

    g_detection_pixels = static_cast<uint16_t *>(heap_caps_aligned_alloc(
        128, kDetectionWidth * kDetectionHeight * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
    if (!g_detection_pixels ||
        xTaskCreatePinnedToCore(camera_detection_worker, "person_detect", 8192,
                                nullptr, 3, &g_camera_detection_task, 1) != pdPASS) {
        heap_caps_free(g_detection_pixels);
        g_detection_pixels = nullptr;
        ESP_LOGE(TAG, "Camera detection task creation failed");
    }
    g_camera.setFrameHandler(camera_frame_handler);
    const esp_err_t camera_error = g_camera.start();
    if (camera_error != ESP_OK)
        ESP_LOGE(TAG, "OV02C10 camera initialization failed: %s",
                 esp_err_to_name(camera_error));

    /* ── 로봇 제어 태스크 (Core 1) ───────────────────── */
    /* robot_t now contains the full LiDAR scan.  The control path also uses
     * floating-point geometry and printf, so 4 KiB can overflow as soon as
     * FOLLOW enables that deeper call chain. */
    BaseType_t robot_task_ok = input_task_ready
        ? xTaskCreatePinnedToCore(robot_task, "robot_ctrl", 8192, NULL, 5, NULL, 1)
        : pdFAIL;
    if (robot_task_ok != pdPASS) {
        ESP_LOGE(TAG, "robot_ctrl task creation failed");
        g_can.sendDrive(0, 0, false, true, SweeperUI::settingValue(9));
    }
    bool lidar_task_ready = false;
    if (g_lidar.isReady()) {
        BaseType_t lidar_task_ok = xTaskCreatePinnedToCore(
            lidar_task, "lidar_rx", 6144, NULL, 5, NULL, 1);
        lidar_task_ready = lidar_task_ok == pdPASS;
        if (lidar_task_ok != pdPASS) {
            ESP_LOGE(TAG, "lidar_rx task creation failed");
        }
    }

    OtaUpdate::finishBoot(g_bot.can_ok && Buzzer::instance().initialPortStatus().valid &&
                          g_espnow.isReady() &&
                          robot_task_ok == pdPASS && lidar_task_ready);
    /* OTA is also the recovery path when the C6 relay or a runtime task is not
     * ready.  Do not make network discovery/update depend on those services. */
    if (ota_network == ESP_OK) {
        const esp_err_t ota_start = OtaUpdate::start(false);
        if (ota_start != ESP_OK)
            ESP_LOGE(TAG, "Live OTA start failed: %s", esp_err_to_name(ota_start));
    }
    ESP_LOGI(TAG, "=== AUTO SWEEPER ready ===");
}
