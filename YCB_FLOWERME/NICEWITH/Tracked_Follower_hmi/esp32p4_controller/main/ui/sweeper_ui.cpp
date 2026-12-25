/*
 * sweeper_ui.cpp
 * ─────────────────────────────────────────────────────────────
 *  궤도차 자율추종 LVGL 대시보드 — SweeperUI 구현
 *  보드 : JC1060P470C_I_W  (ESP32-P4 + 1024×600 MIPI-DSI)
 * ─────────────────────────────────────────────────────────────
 */

#include "sweeper_ui.h"
#include "../can/lift_control.h"
#include "../ota_update.h"
#include "../manual_input.h"
#include "../uwb_geometry.h"
#include "bsp/esp32_p4_function_ev_board.h"  /* BSP_LCD_H_RES / V_RES */
#include "ycb_hangul.h"
#include "ycb_7seg.h"
#include "Buzzer.hpp"
#include "InputManager.hpp"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_random.h"
#include "nvs.h"
#include "esp_log.h"
#include <math.h>
#include <cstring>
#include <algorithm>
#include <cstdlib>
#include <atomic>

/* ─── 디스플레이 해상도 ─────────────────────────────────── */
#define DISP_W   BSP_LCD_H_RES   /* 1024 */
#define DISP_H   BSP_LCD_V_RES   /* 600  */

/* ─── arc 게이지 색상 임계값 (cm) ──────────────────────── */
static constexpr int kStopDist   = 50;   /* 이하 → 적색 */
static constexpr int kFollowDist = 100;  /* 이하 → 황색 */
static constexpr int kLidarCardWidth = 506;
static constexpr int kLidarCardHeight = 442;
static constexpr int kLidarOriginX = 256;
static constexpr int kLidarOriginY = (kLidarCardHeight - 1) / 2;
static constexpr int kCatEyeCenterY = kLidarOriginY - 73;
static constexpr int kLidarFiveMeterRadius = kLidarCardHeight / 2;
static constexpr int kLidarDisplayRadius = kLidarCardHeight * 3 / 10;
static constexpr int kAnchorOverlayOriginX = 150;
static constexpr int kAnchorOverlayOriginY = 155;
static constexpr int kSteeringStartAngleSetting = 32;
static constexpr int kTagStopWaitSetting = 33;
static constexpr int kManualSpeedLimitSetting = 34;
static constexpr int kUwbFollowAngleSetting = 35;
// Keep saved setting slot 36 reserved for compatibility with existing NVS data.
static constexpr int kCameraSetting = 37;
static constexpr int kSettingCount = kCameraSetting + 1;
static std::atomic_bool s_camera_enabled{true};
// Keep the retired setting slot reserved so existing NVS keys stay stable.
static constexpr int kRetiredShadowSetting = 26;
/* Allows the LiDAR overlay to be isolated without removing acquisition. */
static constexpr bool kLidarOverlayEnabled = true;
static constexpr uint32_t kMainBackground = 0xFFFFFF;
static constexpr uint32_t kMainText = 0x111827;
static constexpr uint32_t kMainMuted = 0x475569;
static constexpr uint32_t kMainGreen = 0x166534;
static constexpr uint32_t kMainAmber = 0x854D0E;
static constexpr uint32_t kMainRed = 0xB91C1C;
static constexpr uint32_t kMainBlue = 0x1E40AF;
static constexpr uint32_t kMainPurple = 0x6B21A8;
static constexpr uint32_t kMainPressed = 0xFFC400;
static constexpr uint32_t kSettingsSurface = 0xF1F5F9;
static constexpr uint32_t kSettingsBorder = 0x475569;
static constexpr uint32_t kSettingsSelected = 0x93C5FD;
static constexpr uint32_t kSettingsSelectedBorder = 0x1E3A8A;
static constexpr uint32_t kFollowActiveBackground = 0x86EFAC;
static constexpr uint32_t kFollowStoppedBackground = 0xFFD1D1;
static constexpr int kTagStatusWidth = 186;
static constexpr int kTagStatusHeight = 32;

static const char *tagProjectionLabel(UwbGeometry::ProjectionStatus status)
{
    using Status = UwbGeometry::ProjectionStatus;
    switch (status) {
    case Status::MissingRanges: return "거리 누락";
    case Status::SetupRequired: return "설정 필요";
    case Status::InvalidInstallation: return "앵커 오류";
    case Status::InvalidRange: return "거리 오류";
    case Status::HeightMismatch: return "높이 불일치";
    case Status::RangeMismatch: return "거리 불일치";
    case Status::NoConvergence: return "계산 실패";
    case Status::Ambiguous: return "위치 불명";
    case Status::Uncertain: return "위치 불확실";
    case Status::TooClose: return "너무 가까움";
    case Status::Ok: return "TAG OK";
    case Status::Estimated: return "2앵커 추정";
    case Status::HistoryRequired: return "3앵커 필요";
    case Status::EstimateExpired: return "추정 만료";
    }
    return "상태 오류";
}

extern "C" {
LV_FONT_DECLARE(tracked_bold_18);
LV_FONT_DECLARE(tracked_bold_24);
LV_FONT_DECLARE(tracked_bold_28);
}
static constexpr int kCameraPreviewWidth = kLidarCardWidth / 2;
static constexpr int kCameraPreviewHeight = 143;

std::atomic<control_cmd_t> SweeperUI::s_pending_cmd{CMD_NONE};
static ManualPress s_manual_press;
static lv_obj_t *s_direction_buttons[4] = {};
static lv_obj_t *s_lift_buttons[2] = {};
static lv_obj_t *s_cruise_button = nullptr;
static std::atomic<bool> s_touch_controls_blocked{false};
static lv_obj_t *s_touch_stop = nullptr, *s_touch_estop = nullptr;
static unsigned s_touch_keys = 0;
static unsigned s_remote_direction_keys = 0;
static unsigned s_input_direction_keys = 0;
static bool s_touch_release_required = false;
static void update_direction_button_colors()
{
    const unsigned keys = s_touch_keys | s_remote_direction_keys |
                          s_input_direction_keys;
    for (unsigned k = 0; k < 4; ++k) {
        if (!s_direction_buttons[k]) continue;
        if (keys & (1u << k)) lv_obj_add_state(s_direction_buttons[k], LV_STATE_PRESSED);
        else lv_obj_remove_state(s_direction_buttons[k], LV_STATE_PRESSED);
    }
}

static void register_touch_button(lv_obj_t *button, control_cmd_t cmd) {
    if (cmd == CMD_FORWARD) s_direction_buttons[0] = button;
    if (cmd == CMD_REVERSE) s_direction_buttons[1] = button;
    if (cmd == CMD_LEFT) s_direction_buttons[2] = button;
    if (cmd == CMD_RIGHT) s_direction_buttons[3] = button;
    if (cmd == CMD_STOP) s_touch_stop = button;
    if (cmd == CMD_ESTOP) s_touch_estop = button;
}
static lv_obj_t *s_settings_overlay = nullptr;
static lv_obj_t *s_settings_saved_popup = nullptr;
static lv_obj_t *s_settings_error = nullptr;
static lv_obj_t *s_anchor_dialog = nullptr, *s_anchor_status = nullptr;
static constexpr int kAnchorStatusHeight = 288;
static std::atomic_bool s_anchor_requested{false};
static portMUX_TYPE s_anchor_lock = portMUX_INITIALIZER_UNLOCKED;
static ac_packet_t s_anchor_result = {};
static char s_anchor_message[512] =
    "측정 준비: 차량을 움직이지 마세요.\n모터 전원 및 CAN 연결은 필요 없습니다.";
static bool s_anchor_dirty = true;
static portMUX_TYPE s_installation_lock = portMUX_INITIALIZER_UNLOCKED;
static UwbGeometry::Installation s_installation;
static lv_obj_t *s_setting_rows[20] = {};
static lv_obj_t *s_setting_values[20] = {};
static lv_obj_t *s_setting_name_canvases[18] = {};
static lv_obj_t *s_anchor_measure_button = nullptr;
static lv_obj_t *s_wifi_settings_button = nullptr;
static lv_obj_t *s_settings_title_canvas = nullptr;
static lv_obj_t *s_lidar_range_canvas = nullptr;
static int s_setting_selected = 0;
static constexpr int kVisibleSettingCount = 18;
enum class SettingsPage { Control, Sensor };
static SettingsPage s_settings_page = SettingsPage::Control;
static const int s_control_setting_map[kVisibleSettingCount] = {
    0, 1, 2, 3, 4, 5, 23, 24, 8, 9, 14, 15, 6, 7, kSteeringStartAngleSetting,
    kManualSpeedLimitSetting, -1, -1
};
static const int s_sensor_setting_map[kVisibleSettingCount] = {
    21, kTagStopWaitSetting, 16, 17, 10, 11, 12, 13, 18, 19, 20, 27, 30, 31,
    kCameraSetting, kUwbFollowAngleSetting, -1, -1
};
static const char *s_control_setting_names[kVisibleSettingCount] = {
    "01 정지거리", "02 최대 추정거리",
    "03 최대 추종속도", "04 근접속도",
    "05 추종감속시간", "06 추종가속시간", "07 추종회전게인", "08 추종회전 PWM출력",
    "09 충전경보", "10 전자브레이크딜레이", "11 주행중 회전감속",
    "12 추종조향 안쪽PWM", "13 주행 가속시간",
    "14 주행 감속시간", "15 조향시작각도", "16 주행속도제한", "", ""
};
static const char *s_sensor_setting_names[kVisibleSettingCount] = {
    "01 추종모드", "02 TAG 오류 정지대기", "03 UWB 거리 오차", "04 TAG 움직임 민감도",
    "05 라이다 경보거리", "06 라이다 정지거리",
    "07 라이다 감지각도", "08 라이다 감지범위",
    "09 라이다 최소신뢰도", "10 라이다 유지시간",
    "11 라이다 최대감지거리", "12 A0-A1 거리",
    "13 A2 높이", "14 TAG 상대높이", "15 카메라", "16 UWB 추종각도", "", ""};
static const float s_setting_defaults[kSettingCount] = {
    20, 2000, 1.0f, 0.3f, 0.5f, 0.5f, 0.5f, 0.5f, 21.0f, 300,
    50, 100, 0, 120, 50, 100, 10, 150, 20, 500, 300, 1, 0, 2.0f, 100, 500, 3,
    80, 100, 100, 50, 0, 0, 300, 100, 120, 3, 1
};
static float s_setting_data[kSettingCount] = {
    20, 2000, 1.0f, 0.3f, 0.5f, 0.5f, 0.5f, 0.5f, 21.0f, 300,
    50, 100, 0, 120, 50, 100, 10, 150, 20, 500, 300, 1, 0, 2.0f, 100, 500, 3,
    80, 100, 100, 50, 0, 0, 300, 100, 120, 3, 1
};
static float s_setting_saved[kSettingCount] = {};
static const float s_setting_step[kSettingCount] = {
    5, 100, .1f, .1f, .1f, .1f, .1f, .1f, .1f, 100,
    5, 5, 1, 5, 5, 10, 5, 5, 5, 50, 50, 1, 1, .1f, 5, 100, 1,
    1, 1, 1, 1, 1, 1, 100, 5, 2, 1, 1
};
static const float s_setting_min[kSettingCount] = {
    10, 300, .1f, .1f, .5f, .5f, .5f, .5f, 18.0f, 100,
    10, 20, -90, 10, -100, -100, 5, 5, 0, 100, 100, 0, 0, .5f, 0, 100, 1,
    30, 10, 10, 10, -200, 0, 100, 0, 10, 2, 0
};
static const float s_setting_max[kSettingCount] = {
    300, 2000, 1.0f, 1.0f, 5.0f, 5.0f, 5.0f, 5.0f, 27.5f, 1000,
    500, 1000, 90, 360, 100, 100, 100, 300, 255, 2000, 600, 2, 1, 3.5f, 100, 2500, 3,
    200, 300, 300, 200, 200, 30, 1000, 100, 180, 3, 1
};

static constexpr bool isGeometrySetting(int index)
{
    return index >= 27 && index <= 31;
}

// Paint once into the ARGB8888 range buffer. Only the eyes animate.
static void paintCatFace(uint32_t *pixels)
{
    constexpr uint32_t ink = 0xFF49393B, fur = 0xFFFFE3B3, pink = 0xFFFF9E9D;
    auto span = [&](int x, int y, int half, uint32_t color) {
        auto *mid = pixels + (kCatEyeCenterY + y) * kLidarCardWidth + kLidarOriginX + x;
        std::fill(mid - half, mid + half + 1, color);
    };
    auto oval = [&](int x, int y, int rx, int ry, uint32_t color) {
        for (int dy = -ry; dy <= ry; ++dy) {
            const float t = float(dy) / ry;
            span(x, y + dy, lroundf(rx * sqrtf(1.0f - t * t)), color);
        }
    };
    for (int side : {-1, 1}) {
        // Rounded ear tips lean slightly outwards.
        auto ear = [&](int top, int width, uint32_t color) {
            oval(side * 62, top, 4, 4, color);
            for (int y = top; y <= -17; ++y) {
                const int rise = y - top;
                span(side * (62 - rise / 4), y, 4 + rise * width / (-17 - top), color);
            }
        };
        ear(-79, 27, ink);
        ear(-75, 24, fur);
        ear(-63, 14, pink);
    }
    oval(0, -3, 82, 51, ink);
    oval(0, -3, 79, 48, fur);
    oval(0, 23, 34, 20, 0xFFFFF8E9);
    for (int side : {-1, 1}) {
        oval(side * 55, 22, 10, 5, pink);
        oval(side * 14, -39, 4, 6, 0xFFE9A45E);
        for (int i = 0; i < 23; ++i) {
            span(side * (69 + i), 8 - i / 5, 1, ink);
            span(side * (69 + i), 9 - i / 5, 1, ink);
            span(side * (69 + i), 16 + i / 4, 1, ink);
            span(side * (69 + i), 17 + i / 4, 1, ink);
        }
        for (int i = 0; i <= 14; ++i) {
            const int y = 28 - (i - 7) * (i - 7) / 10;
            span(side * i, y, 1, ink);
            span(side * i, y + 1, 1, ink);
        }
    }
    oval(0, -37, 4, 8, 0xFFE9A45E);
    for (int y = 17; y <= 24; ++y) span(0, y, 1, ink);
    for (int i = 0; i < 7; ++i) span(0, 13 + i, 6 - i, ink);
    span(0, 12, 5, ink);
    span(0, 14, 3, pink);
    span(0, 15, 2, pink);
}

static void redrawLidarRangeCanvas(uint32_t *pixels)
{
    if (!s_lidar_range_canvas) return;
    lv_canvas_fill_bg(s_lidar_range_canvas, lv_color_hex(0x000000),
                      LV_OPA_TRANSP);
    auto soft_circle = [&](int radius, uint32_t color, lv_opa_t opa) {
        for (int sample = 0; sample < 1440; ++sample) {
            const float rad = sample * 0.25f *
                              3.14159265358979323846f / 180.0f;
            for (int inset = 0; inset <= 1; ++inset) {
                const int cx = kLidarOriginX + (int)lroundf(cosf(rad) * (radius - inset));
                const int cy = kLidarOriginY + (int)lroundf(sinf(rad) * (radius - inset));
                if (cx >= 0 && cx < kLidarCardWidth && cy >= 0 && cy < kLidarCardHeight)
                    lv_canvas_set_px(s_lidar_range_canvas, cx, cy,
                                     lv_color_hex(color), opa);
            }
        }
    };
    /* These are absolute physical references and never follow the adjustable
       maximum detection/plot distance. */
    soft_circle(kLidarFiveMeterRadius, kMainPurple, LV_OPA_40);
    soft_circle(kLidarDisplayRadius, kMainGreen, LV_OPA_40);
    paintCatFace(pixels);

    lv_obj_invalidate(s_lidar_range_canvas);
}

static constexpr int kCatEyesWidth = 140;
static constexpr int kCatEyesHeight = 70;
static constexpr int kCatEyesX = kLidarOriginX - kCatEyesWidth / 2;
static constexpr int kCatEyesY = kCatEyeCenterY - 32;

void SweeperUI::catEyeTimer(lv_timer_t *timer)
{
    SweeperUI *ui = static_cast<SweeperUI *>(lv_timer_get_user_data(timer));
    if (!ui || !ui->m_cat_eyes) return;
    const uint32_t now = lv_tick_get();
    ui->m_cat_look += (ui->m_cat_look_target - ui->m_cat_look) * 0.22f;
    if (fabsf(ui->m_cat_look_target - ui->m_cat_look) < 0.003f)
        ui->m_cat_look = ui->m_cat_look_target;
    ui->m_cat_dilate += (ui->m_cat_dilate_target - ui->m_cat_dilate) * 0.12f;
    if (fabsf(ui->m_cat_dilate_target - ui->m_cat_dilate) < 0.01f)
        ui->m_cat_dilate = ui->m_cat_dilate_target;

    constexpr uint32_t kBlinkMs = 200;
    if (ui->m_cat_next_blink == 0) ui->m_cat_next_blink = now + 2500 + esp_random() % 3000;
    if ((int32_t)(now - ui->m_cat_next_blink) >= 0) {
        ui->m_cat_blink_start = now;
        ui->m_cat_next_blink = now + 2500 + esp_random() % 3000;
    }
    float open = 1.0f;
    const uint32_t blink_elapsed = now - ui->m_cat_blink_start;
    if (ui->m_cat_blink_start != 0 && blink_elapsed < kBlinkMs)
        open = std::max(0.05f, fabsf(1.0f - 2.0f * blink_elapsed / (float)kBlinkMs));

    if (fabsf(ui->m_cat_look - ui->m_cat_drawn_look) < 0.02f &&
        fabsf(open - ui->m_cat_drawn_open) < 0.01f &&
        fabsf(ui->m_cat_dilate - ui->m_cat_drawn_dilate) < 0.03f) return;
    const int eye_height = std::max(3, static_cast<int>(lroundf(54.0f * open)));
    const int white_height = std::max(2, static_cast<int>(lroundf(50.0f * open)));
    const bool detail_visible = open >= 0.38f;
    for (int i = 0; i < 2; ++i) {
        if (!ui->m_cat_eye_outline[i] || !ui->m_cat_eye_white[i] ||
            !ui->m_cat_eye_iris[i] || !ui->m_cat_eye_pupil[i] ||
            !ui->m_cat_eye_glint[i]) continue;
        const int center_x = 70 + (i == 0 ? -36 : 36);
        const int center_y = 32;
        lv_obj_set_size(ui->m_cat_eye_outline[i], 54, eye_height);
        lv_obj_set_pos(ui->m_cat_eye_outline[i], center_x - 27, center_y - eye_height / 2);
        lv_obj_set_size(ui->m_cat_eye_white[i], 50, white_height);
        lv_obj_set_pos(ui->m_cat_eye_white[i], center_x - 25, center_y - white_height / 2);

        if (!detail_visible) {
            lv_obj_add_flag(ui->m_cat_eye_iris[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(ui->m_cat_eye_pupil[i], LV_OBJ_FLAG_HIDDEN);
            lv_obj_add_flag(ui->m_cat_eye_glint[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const int iris_x = center_x + static_cast<int>(lroundf(ui->m_cat_look * 10.0f));
        const int iris_height = std::max(8, static_cast<int>(lroundf(32.0f * open)));
        lv_obj_set_size(ui->m_cat_eye_iris[i], 32, iris_height);
        lv_obj_set_pos(ui->m_cat_eye_iris[i], iris_x - 16, center_y - iris_height / 2);
        const int pupil_width = static_cast<int>(lroundf(6.0f + 10.0f * ui->m_cat_dilate));
        const int pupil_height = std::max(8, static_cast<int>(lroundf(25.0f * open)));
        lv_obj_set_size(ui->m_cat_eye_pupil[i], pupil_width, pupil_height);
        lv_obj_set_pos(ui->m_cat_eye_pupil[i], iris_x - pupil_width / 2,
                       center_y - pupil_height / 2);
        lv_obj_set_pos(ui->m_cat_eye_glint[i], iris_x - 8, center_y - 9);
        lv_obj_clear_flag(ui->m_cat_eye_iris[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui->m_cat_eye_pupil[i], LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(ui->m_cat_eye_glint[i], LV_OBJ_FLAG_HIDDEN);
    }
    ui->m_cat_drawn_look = ui->m_cat_look;
    ui->m_cat_drawn_open = open;
    ui->m_cat_drawn_dilate = ui->m_cat_dilate;
}

static UwbGeometry::Installation stagedInstallation()
{
    return {s_setting_data[27], s_setting_data[28], s_setting_data[29],
            s_setting_data[30], s_setting_data[31], true};
}

static void publishInstallation(const UwbGeometry::Installation &installation)
{
    portENTER_CRITICAL(&s_installation_lock);
    s_installation = installation;
    portEXIT_CRITICAL(&s_installation_lock);
}

void SweeperUI::loadSettings()
{
    nvs_handle_t h;
    esp_err_t err = nvs_open("sweeper_cfg", NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW("SweeperUI", "NVS settings open failed: %s", esp_err_to_name(err));
        return;
    }
    bool geometry_values_loaded = true;
    for (int i = 0; i < kSettingCount; ++i) {
        if (i == kRetiredShadowSetting) continue;
        char key[8];
        snprintf(key, sizeof(key), "cfg%d", i);
        size_t len = sizeof(float);
        float value = s_setting_data[i];
        if (nvs_get_blob(h, key, &value, &len) == ESP_OK &&
            len == sizeof(float) && value >= s_setting_min[i] && value <= s_setting_max[i]) {
            s_setting_data[i] = value;
        } else if (i == kUwbFollowAngleSetting && len == sizeof(float) &&
                   value > 180.0f && value <= 360.0f) {
            s_setting_data[i] = 180.0f;
            nvs_set_blob(h, key, &s_setting_data[i], sizeof(float));
        } else {
            if (isGeometrySetting(i)) {
                geometry_values_loaded = false;
            } else {
                nvs_set_blob(h, key, &s_setting_data[i], sizeof(float));
            }
        }
    }
    // cfg16/cfg17 previously meant EWMA percentage and step gate. Migrate
    // them exactly once to Kalman measurement R and motion Q defaults.
    uint8_t kalman_schema = 0;
    if (nvs_get_u8(h, "uwb_kf_v", &kalman_schema) != ESP_OK || kalman_schema < 1) {
        s_setting_data[16] = 10.0f;
        s_setting_data[17] = 150.0f;
        nvs_set_blob(h, "cfg16", &s_setting_data[16], sizeof(float));
        nvs_set_blob(h, "cfg17", &s_setting_data[17], sizeof(float));
        nvs_set_u8(h, "uwb_kf_v", 1);
    }
    // cfg14 previously stored vehicle/anchor width. Geometry now uses the
    // fixed 80 cm installation; migrate this slot once to manual combo ratio.
    uint8_t manual_turn_schema = 0;
    if (nvs_get_u8(h, "man_turn_v", &manual_turn_schema) != ESP_OK ||
        manual_turn_schema < 1) {
        s_setting_data[14] = 50.0f;
        nvs_set_blob(h, "cfg14", &s_setting_data[14], sizeof(float));
        nvs_set_u8(h, "man_turn_v", 1);
    }
    // cfg15 previously selected UART simulation. USB simulation is detected
    // automatically; migrate this slot to the follow inner-wheel percentage.
    uint8_t follow_inner_schema = 0;
    if (nvs_get_u8(h, "fol_inner_v", &follow_inner_schema) != ESP_OK ||
        follow_inner_schema < 1) {
        s_setting_data[15] = 100.0f;
        nvs_set_blob(h, "cfg15", &s_setting_data[15], sizeof(float));
        nvs_set_u8(h, "fol_inner_v", 1);
    }
    /* Migrate the old cfg21 value to the follow-mode setting once. */
    uint8_t follow_mode_schema = 0;
    if (nvs_get_u8(h, "follow_mode_v", &follow_mode_schema) != ESP_OK ||
        follow_mode_schema < 1) {
        s_setting_data[21] = 1.0f;
        nvs_set_blob(h, "cfg21", &s_setting_data[21], sizeof(float));
        nvs_set_u8(h, "follow_mode_v", 1);
    }
    /* Reuse the complete saved installation after validating its geometry. */
    auto installation = stagedInstallation();
    installation.configured = geometry_values_loaded &&
        UwbGeometry::frontAnchor(installation).valid;
    publishInstallation(installation);
    s_camera_enabled.store(s_setting_data[kCameraSetting] >= 0.5f);
    if (!installation.configured)
        ESP_LOGW("SweeperUI", "Save measured anchor geometry before UWB following");
    nvs_commit(h);
    nvs_close(h);
}

float SweeperUI::settingValue(int index)
{
    return (index >= 0 && index < kSettingCount) ? s_setting_data[index] : 0.0f;
}

int SweeperUI::anchorCount()
{
    return 2;
}

bool SweeperUI::cameraEnabled()
{
    return s_camera_enabled.load();
}

float SweeperUI::uwbFollowHalfWidthDeg()
{
    return settingValue(kUwbFollowAngleSetting) * 0.5f;
}

int SweeperUI::manualSpeedLimitPercent()
{
    return (int)lroundf(settingValue(kManualSpeedLimitSetting));
}

float SweeperUI::steeringStartAngleDeg()
{
    return roundf(settingValue(kSteeringStartAngleSetting));
}

int SweeperUI::tagStopWaitMs()
{
    return (int)lroundf(settingValue(kTagStopWaitSetting));
}

UwbGeometry::Installation SweeperUI::anchorInstallation()
{
    portENTER_CRITICAL(&s_installation_lock);
    const auto installation = s_installation;
    portEXIT_CRITICAL(&s_installation_lock);
    return installation;
}

bool SweeperUI::takeAnchorMeasurementRequest()
{
    return s_anchor_requested.exchange(false);
}

void SweeperUI::anchorMeasurementStatus(const ac_packet_t &packet, const char *status)
{
    char message[sizeof(s_anchor_message)] = {};
    const bool completed = packet.type == AC_RESULT || packet.type == AC_FAILED;
    if (completed && anchorCount() == 2) {
        const char *reason = "";
        if (!ac_pair01_result_applicable(&packet)) {
            if (packet.error == 3 || packet.error == 4)
                reason = "측정 중 또는 응답 시간 초과";
            else if (packet.samples[0] < AC_MIN_SAMPLES || packet.samples[0] > AC_SAMPLES)
                reason = "유효 횟수 범위: 8~12회";
            else if (packet.spread_cm[0] > AC_MAX_SPREAD_CM)
                reason = "허용 변동폭: 최대 20cm";
            else if (packet.distance_cm[0] < 30 || packet.distance_cm[0] > 200)
                reason = "설치 거리 범위: 30~200cm";
            else
                reason = "A0-A1 유효 응답 확인 필요";
        }
        snprintf(message, sizeof(message), "%s\nA0-A1: %ucm / %u회 / 변동 %ucm\n%s",
                 status, packet.distance_cm[0], packet.samples[0], packet.spread_cm[0], reason);
    } else if (completed) {
        char reason[300];
        snprintf(reason, sizeof(reason), "적용 불가: 오류=%u, 유효 마스크=%u",
                 packet.error, packet.valid_mask);
        const char *pairs[] = {"A0-A1", "A0-A2", "A1-A2"};
        if (ac_result_applicable(&packet)) {
            snprintf(reason, sizeof(reason), "적용 후 센서설정에서 저장하세요.");
        } else if (packet.error != 3 && packet.error != 4) {
            for (int i = 0; i < 3; ++i) {
                const char *issue = nullptr;
                if (packet.samples[i] < AC_MIN_SAMPLES || packet.samples[i] > AC_SAMPLES) {
                    issue = "유효 횟수 범위 초과";
                } else if (packet.spread_cm[i] > AC_MAX_SPREAD_CM) {
                    issue = "변동폭 초과";
                } else if (packet.distance_cm[i] < (i == 0 ? 30 : 10) ||
                           packet.distance_cm[i] > (i == 0 ? 200 : 300)) {
                    issue = "거리 범위 초과";
                }
                if (issue) {
                    const size_t used = strlen(reason);
                    snprintf(reason + used, sizeof(reason) - used,
                             "\n%s: %s", pairs[i], issue);
                }
            }
        }
        snprintf(message, sizeof(message),
                 "%s\nA0-A1: %ucm / %u회 / 변동 %ucm\nA0-A2: %ucm / %u회 / 변동 %ucm\nA1-A2: %ucm / %u회 / 변동 %ucm\n%s",
                 status, packet.distance_cm[0], packet.samples[0], packet.spread_cm[0],
                 packet.distance_cm[1], packet.samples[1], packet.spread_cm[1],
                 packet.distance_cm[2], packet.samples[2], packet.spread_cm[2], reason);
    } else {
        snprintf(message, sizeof(message), "%s", status);
    }
    portENTER_CRITICAL(&s_anchor_lock);
    s_anchor_result = packet;
    memcpy(s_anchor_message, message, sizeof(s_anchor_message));
    s_anchor_dirty = true;
    portEXIT_CRITICAL(&s_anchor_lock);
}

static void save_setting_value(int index)
{
    nvs_handle_t h;
    if (index < 0 || index >= kSettingCount ||
        nvs_open("sweeper_cfg", NVS_READWRITE, &h) != ESP_OK) return;
    char key[8];
    snprintf(key, sizeof(key), "cfg%d", index);
    nvs_set_blob(h, key, &s_setting_data[index], sizeof(float));
    nvs_commit(h);
    nvs_close(h);
}

bool SweeperUI::setFollowTurnRpm(float rpm)
{
    if (!isfinite(rpm) || rpm < 100 || rpm > 2500) return false;
    s_setting_data[25] = rpm;
    save_setting_value(25);
    return true;
}

bool SweeperUI::setFollowSimulatorSettings(float max_speed_m_s,
                                            float stop_distance_mm,
                                            float max_estimate_distance_m,
                                            float near_speed_m_s,
                                            float decel_time_s,
                                            float accel_time_s,
                                            float turn_gain,
                                            float turn_pwm_percent)
{
    const float stop_distance_cm = stop_distance_mm * 0.1f;
    const float max_estimate_distance_cm = max_estimate_distance_m * 100.0f;
    if (max_speed_m_s < s_setting_min[2] || max_speed_m_s > s_setting_max[2] ||
        stop_distance_cm < s_setting_min[0] || stop_distance_cm > s_setting_max[0] ||
        max_estimate_distance_cm < s_setting_min[1] || max_estimate_distance_cm > s_setting_max[1] ||
        near_speed_m_s < s_setting_min[3] || near_speed_m_s > s_setting_max[3] ||
        decel_time_s < s_setting_min[4] || decel_time_s > s_setting_max[4] ||
        accel_time_s < s_setting_min[5] || accel_time_s > s_setting_max[5] ||
        turn_gain < s_setting_min[23] || turn_gain > s_setting_max[23] ||
        turn_pwm_percent < s_setting_min[24] ||
        turn_pwm_percent > s_setting_max[24]) return false;

    s_setting_data[2] = max_speed_m_s;
    s_setting_data[0] = stop_distance_cm;
    s_setting_data[1] = max_estimate_distance_cm;
    s_setting_data[3] = near_speed_m_s;
    s_setting_data[4] = decel_time_s;
    s_setting_data[5] = accel_time_s;
    s_setting_data[23] = turn_gain;
    s_setting_data[24] = turn_pwm_percent;
    save_setting_value(2);
    save_setting_value(0);
    save_setting_value(1);
    save_setting_value(3);
    save_setting_value(4);
    save_setting_value(5);
    save_setting_value(23);
    save_setting_value(24);
    return true;
}

static void refresh_setting_ui(int previous_selected = -1)
{
    if (s_anchor_measure_button) {
        if (s_settings_page == SettingsPage::Sensor)
            lv_obj_clear_flag(s_anchor_measure_button, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(s_anchor_measure_button, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_settings_page == SettingsPage::Sensor && !s_wifi_settings_button) {
        s_wifi_settings_button = lv_button_create(s_settings_overlay);
        lv_obj_set_pos(s_wifi_settings_button, 238, 446);
        lv_obj_set_size(s_wifi_settings_button, 222, 48);
        lv_obj_set_style_radius(s_wifi_settings_button, 0, 0);
        lv_obj_set_style_bg_color(s_wifi_settings_button, lv_color_hex(0x1E40AF), 0);
        lv_obj_set_style_bg_color(s_wifi_settings_button, lv_color_hex(0x172554),
                                  LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_add_event_cb(s_wifi_settings_button, [](lv_event_t *) {
            OtaUpdate::requestFromSettings();
        }, LV_EVENT_CLICKED, nullptr);
        lv_obj_t *caption = lv_label_create(s_wifi_settings_button);
        lv_label_set_text(caption, "Wi-Fi Settings");
        lv_obj_set_style_text_font(caption, &lv_font_montserrat_18, 0);
        lv_obj_set_style_text_color(caption, lv_color_hex(0xFFFFFF), 0);
        lv_obj_center(caption);
    } else if (s_settings_page == SettingsPage::Control && s_wifi_settings_button) {
        lv_obj_delete(s_wifi_settings_button);
        s_wifi_settings_button = nullptr;
    }
    const int *map = s_settings_page == SettingsPage::Control
        ? s_control_setting_map : s_sensor_setting_map;
    const char *const *names = s_settings_page == SettingsPage::Control
        ? s_control_setting_names : s_sensor_setting_names;
    for (int slot = 0; slot < kVisibleSettingCount; ++slot) {
        const int index = map[slot];
        const char *display_name = names[slot];
        if (s_setting_name_canvases[slot] && previous_selected < 0) {
            lv_canvas_fill_bg(s_setting_name_canvases[slot],
                              lv_color_hex(kMainBackground), LV_OPA_TRANSP);
            if (index >= 0)
                ycb_hangul_draw(s_setting_name_canvases[slot], 0, 3,
                                lv_color_hex(kMainText), lv_color_hex(kMainBackground),
                                display_name, 2, true);
            lv_obj_invalidate(s_setting_name_canvases[slot]);
        }
        if (!s_setting_rows[slot] || !s_setting_values[slot]) continue;
        if (index >= 0)
            lv_obj_add_flag(s_setting_rows[slot], LV_OBJ_FLAG_CLICKABLE);
        else
            lv_obj_clear_flag(s_setting_rows[slot], LV_OBJ_FLAG_CLICKABLE);
        const bool selected = index >= 0 && slot == s_setting_selected;
        lv_obj_set_style_bg_color(s_setting_rows[slot],
            lv_color_hex(selected ? kSettingsSelected : kMainBackground), 0);
        lv_obj_set_style_border_color(s_setting_rows[slot],
            lv_color_hex(selected ? kSettingsSelectedBorder : kSettingsBorder), 0);
        if (index < 0 || index >= kSettingCount) {
            lv_obj_add_flag(s_setting_values[slot], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_clear_flag(s_setting_values[slot], LV_OBJ_FLAG_HIDDEN);
        char value_text[40];
        if (index == 1)
            snprintf(value_text, sizeof(value_text), "%.0f m", (double)(s_setting_data[index] / 100.0f));
        else if (index == kCameraSetting)
            snprintf(value_text, sizeof(value_text), "%s",
                     s_setting_data[index] >= 0.5f ? "ON" : "OFF");
        else if (index == kManualSpeedLimitSetting)
            snprintf(value_text, sizeof(value_text), "%.0f %%", (double)s_setting_data[index]);
        else if (index == 2 || index == 3)
            snprintf(value_text, sizeof(value_text), "%.1f m/s", (double)s_setting_data[index]);
        else if (index == 4 || index == 5 || index == 6 || index == 7)
            snprintf(value_text, sizeof(value_text), "%.1f s", (double)s_setting_data[index]);
        else if (index == 8)
            snprintf(value_text, sizeof(value_text), "%.1f V", (double)s_setting_data[index]);
        else if (index == 9 || index == kTagStopWaitSetting)
            snprintf(value_text, sizeof(value_text), "%.0f ms", (double)s_setting_data[index]);
        else if (index == kSteeringStartAngleSetting) {
            const float angle = SweeperUI::steeringStartAngleDeg();
            if (angle == 0.0f)
                snprintf(value_text, sizeof(value_text), "AUTO");
            else
                snprintf(value_text, sizeof(value_text), "%.0f°", (double)angle);
        } else if (index <= 5 || index == 10 || index == 11 ||
                   index == 20 || isGeometrySetting(index))
            snprintf(value_text, sizeof(value_text), "%.0f cm", (double)s_setting_data[index]);
        else if (index == 12 || index == 13)
            snprintf(value_text, sizeof(value_text), "%.0f°", (double)s_setting_data[index]);
        else if (index == kUwbFollowAngleSetting)
            snprintf(value_text, sizeof(value_text), "%.0f° (+/-%.0f°)",
                     (double)s_setting_data[index],
                     (double)(s_setting_data[index] * 0.5f));
        else if (index == 15)
            snprintf(value_text, sizeof(value_text), "%+.0f %%", (double)s_setting_data[index]);
        else if (index == 16)
            snprintf(value_text, sizeof(value_text), "%.0f cm", (double)s_setting_data[index]);
        else if (index == 17)
            snprintf(value_text, sizeof(value_text), "%.0f cm/s2", (double)s_setting_data[index]);
        else if (index == 21) {
            const int mode = (int)lroundf(s_setting_data[index]);
            snprintf(value_text, sizeof(value_text), "%s",
                     mode == 0 ? "LIDAR" : mode == 2 ? "BRIDGE" : "UWB");
        }
        else if (index == 14)
            snprintf(value_text, sizeof(value_text), "%.0f %%", (double)s_setting_data[index]);
        else if (index == 18)
            snprintf(value_text, sizeof(value_text), "%.0f", (double)s_setting_data[index]);
        else if (index == 19)
            snprintf(value_text, sizeof(value_text), "%.0f ms", (double)s_setting_data[index]);
        else if (index == 23)
            snprintf(value_text, sizeof(value_text), "%.1f", (double)s_setting_data[index]);
        else if (index == 24)
            snprintf(value_text, sizeof(value_text), "%.0f %%", (double)s_setting_data[index]);
        else
            snprintf(value_text, sizeof(value_text), "%.0f", (double)s_setting_data[index]);
        lv_label_set_text(s_setting_values[slot], value_text);
    }
    if (s_settings_title_canvas && previous_selected < 0) {
        lv_canvas_fill_bg(s_settings_title_canvas, lv_color_hex(kSettingsSurface), LV_OPA_TRANSP);
        const char *title = s_settings_page == SettingsPage::Control ? "제어설정" : "센서설정";
        int width = ycb_hangul_measure(title, 2);
        ycb_hangul_draw(s_settings_title_canvas, (300 - width) / 2, 4,
                        lv_color_hex(kMainText), lv_color_hex(kSettingsSurface),
                        title, 2, true);
        lv_obj_invalidate(s_settings_title_canvas);
    }
}

static void savedPopupTimer(lv_timer_t *timer)
{
    (void)timer;
    if (s_settings_saved_popup)
        lv_obj_add_flag(s_settings_saved_popup, LV_OBJ_FLAG_HIDDEN);
    if (s_settings_overlay) {
        lv_obj_add_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
        s_touch_controls_blocked.store(false);
    }
}

static void drawAnchorStatus(const char *message)
{
    if (!s_anchor_status) {
        ESP_LOGE("AnchorUI", "Measurement status canvas unavailable");
        return;
    }
    lv_display_t *display = lv_obj_get_display(s_anchor_status);
    // The bitmap font writes individual pixels. Queue only one refresh.
    lv_display_enable_invalidation(display, false);
    lv_canvas_fill_bg(s_anchor_status, lv_color_hex(0xFFFFFF), LV_OPA_COVER);
    char glyph[5] = {};
    int x = 0, y = 0;
    for (const char *p = message; *p && y + 32 <= kAnchorStatusHeight;) {
        if (*p == '\n') {
            x = 0; y += 36; ++p;
            continue;
        }
        const unsigned char lead = (unsigned char)*p;
        const size_t length = lead < 0x80 ? 1 : lead < 0xE0 ? 2 : lead < 0xF0 ? 3 : 4;
        size_t copied = 0;
        while (copied < length && p[copied]) {
            glyph[copied] = p[copied];
            ++copied;
        }
        glyph[copied] = '\0';
        const int width = ycb_hangul_measure(glyph, 2);
        if (x + width > 620) { x = 0; y += 36; }
        if (y + 32 > kAnchorStatusHeight) {
            ESP_LOGE("AnchorUI", "Measurement status exceeds canvas bounds");
            break;
        }
        ycb_hangul_draw(s_anchor_status, x, y, lv_color_hex(0x111111),
                        lv_color_hex(0xFFFFFF), glyph, 2, true);
        x += width;
        p += copied;
    }
    lv_display_enable_invalidation(display, true);
    lv_obj_invalidate(s_anchor_status);
}

static void refresh_setting_ui(int previous_selected);

static void anchorDialogEvent(lv_event_t *e)
{
    const int action = (int)(intptr_t)lv_event_get_user_data(e);
    if (action == 0) {
        lv_obj_add_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
    } else if (action == 1) {
        ac_packet_t empty = {};
        SweeperUI::anchorMeasurementStatus(empty,
            "정지 명령 전송: 측정을 요청합니다.\n모터 전원 및 CAN 연결은 필요 없습니다.");
        s_anchor_requested.store(true);
    } else if (action == 2) {
        ac_packet_t result;
        portENTER_CRITICAL(&s_anchor_lock);
        result = s_anchor_result;
        portEXIT_CRITICAL(&s_anchor_lock);
        const bool pair_only = SweeperUI::anchorCount() == 2;
        if (!(pair_only ? ac_pair01_result_applicable(&result)
                        : ac_result_applicable(&result))) {
            SweeperUI::anchorMeasurementStatus(result, "측정값을 적용할 수 없습니다.");
            ESP_LOGW("AnchorUI", "Apply blocked: type=%u error=%u mask=%u",
                     result.type, result.error, result.valid_mask);
            return;
        }
        if (pair_only) {
            s_setting_data[27] = result.distance_cm[0];
            refresh_setting_ui(-1);
            if (s_settings_error)
                lv_label_set_text(s_settings_error, "A0-A1 STAGED - PRESS SAVE");
            lv_obj_add_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
            return;
        }
        auto installation = stagedInstallation();
        installation.baseline_cm = result.distance_cm[0];
        installation.a0_a2_cm = result.distance_cm[1];
        installation.a1_a2_cm = result.distance_cm[2];
        if (!UwbGeometry::frontAnchor(installation).valid) {
            char message[512];
            snprintf(message, sizeof(message),
                "적용 불가: 설치값 확인\n"
                "A0-A1: %ucm / A0-A2: %ucm\nA1-A2: %ucm / A2 높이: %.0fcm\n"
                "앵커간 거리와 높이 범위를 확인하세요.",
                result.distance_cm[0], result.distance_cm[1], result.distance_cm[2],
                (double)installation.a2_height_cm);
            drawAnchorStatus(message);
            ESP_LOGW("AnchorUI", "Apply blocked: geometry, A2 height=%.0fcm",
                     (double)installation.a2_height_cm);
            return;
        }
        s_setting_data[27] = installation.baseline_cm;
        s_setting_data[28] = installation.a0_a2_cm;
        s_setting_data[29] = installation.a1_a2_cm;
        refresh_setting_ui(-1);
        if (s_settings_error)
            lv_label_set_text(s_settings_error,
                              "MEASURED DISTANCES STAGED - PRESS SAVE TO WRITE NVS");
        ESP_LOGI("AnchorUI", "Applied staged distances: %u,%u,%u; Sensor SAVE required",
                 result.distance_cm[0], result.distance_cm[1], result.distance_cm[2]);
        lv_obj_add_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
    }
}

static void createAnchorDialog()
{
    s_anchor_dialog = lv_obj_create(s_settings_overlay);
    lv_obj_add_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
    lv_obj_remove_style_all(s_anchor_dialog);
    lv_obj_set_pos(s_anchor_dialog, 182, 74);
    lv_obj_set_size(s_anchor_dialog, 660, 432);
    lv_obj_set_style_bg_color(s_anchor_dialog, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(s_anchor_dialog, LV_OPA_COVER, 0);
    lv_obj_clear_flag(s_anchor_dialog, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_t *title = lv_label_create(s_anchor_dialog);
    lv_obj_set_pos(title, 20, 15);
    lv_label_set_text(title, "A0-A1 / A0-A2 / A1-A2 MEASUREMENT");
    lv_obj_set_style_text_color(title, lv_color_hex(0x111111), 0);
    void *status_buffer = heap_caps_calloc(620 * kAnchorStatusHeight,
                                          sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    if (!status_buffer) {
        ESP_LOGE("AnchorUI", "Cannot allocate Korean measurement status canvas");
        lv_obj_t *error = lv_label_create(s_anchor_dialog);
        lv_label_set_text(error, "STATUS MEMORY ERROR - CLOSE AND RESTART");
        lv_obj_set_pos(error, 20, 60);
        lv_obj_set_style_text_color(error, lv_color_hex(0x111111), 0);
    } else {
        s_anchor_status = lv_canvas_create(s_anchor_dialog);
        lv_obj_set_pos(s_anchor_status, 20, 55);
        lv_canvas_set_buffer(s_anchor_status, status_buffer, 620, kAnchorStatusHeight,
                             LV_COLOR_FORMAT_RGB565);
        lv_obj_clear_flag(s_anchor_status, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_image_recolor_opa(s_anchor_status, LV_OPA_TRANSP, LV_PART_MAIN);
    }
    const char *names[] = {"MEASURE", "APPLY / REVIEW", "CLOSE"};
    const int actions[] = {1, 2, 0};
    for (int i = 0; i < 3; ++i) {
        lv_obj_t *b = lv_obj_create(s_anchor_dialog);
        lv_obj_remove_style_all(b);
        lv_obj_set_pos(b, 15 + i * 215, 357);
        lv_obj_set_size(b, 200, 55);
        lv_obj_set_style_bg_color(b, lv_color_hex(0xDBEAFE), 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, 0);
        lv_obj_set_style_bg_color(b, lv_color_hex(0x93C5FD), LV_STATE_PRESSED);
        lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_event_cb(b, anchorDialogEvent, LV_EVENT_CLICKED, (void *)(intptr_t)actions[i]);
        lv_obj_t *text = lv_label_create(b);
        lv_label_set_text(text, names[i]);
        lv_obj_set_style_text_color(text, lv_color_hex(0x111111), 0);
        lv_obj_center(text);
        lv_obj_clear_flag(text, LV_OBJ_FLAG_CLICKABLE);
    }
}

static void settingControlEvent(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code != LV_EVENT_CLICKED && code != LV_EVENT_LONG_PRESSED_REPEAT) return;
    int action = (int)(intptr_t)lv_event_get_user_data(e);
    if (action == 8 && s_settings_page == SettingsPage::Sensor) {
        if (!s_anchor_dialog) return;
        lv_label_set_text(lv_obj_get_child(s_anchor_dialog, 0),
            SweeperUI::anchorCount() == 2 ? "A0-A1 MEASUREMENT" :
                                           "A0-A1 / A0-A2 / A1-A2 MEASUREMENT");
        portENTER_CRITICAL(&s_anchor_lock);
        s_anchor_dirty = true;
        portEXIT_CRITICAL(&s_anchor_lock);
        lv_obj_clear_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(s_anchor_dialog);
        ESP_LOGI("AnchorUI", "Measurement dialog opened");
        return;
    }
    if (action == 4) { /* Cancel: discard staged values. */
        for (int i = 0; i < kSettingCount; ++i) s_setting_data[i] = s_setting_saved[i];
        refresh_setting_ui();
        if (s_settings_overlay) {
            lv_obj_add_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
            s_touch_controls_blocked.store(false);
        }
        return;
    }
    if (action == 5) { /* Save all values, then return to main. */
        auto installation = stagedInstallation();
        const bool saving_geometry = s_settings_page == SettingsPage::Sensor;
        installation.configured = UwbGeometry::frontAnchor(installation).valid;
        if (saving_geometry && SweeperUI::anchorCount() == 3 && !installation.configured) {
            ESP_LOGE("SweeperUI", "Invalid front A2 installation geometry");
            if (s_settings_error)
                lv_label_set_text(s_settings_error,
                                  "INVALID A0/A1/A2 GEOMETRY - CHECK DISTANCES / HEIGHT");
            return;
        }
        for (int i = 0; i < kSettingCount; ++i) {
            if (i == kRetiredShadowSetting) continue;
            if (!saving_geometry && isGeometrySetting(i)) continue;
            save_setting_value(i);
            s_setting_saved[i] = s_setting_data[i];
        }
        if (saving_geometry) {
            publishInstallation(installation);
            s_camera_enabled.store(s_setting_data[kCameraSetting] >= 0.5f);
        }
        if (s_settings_error) lv_label_set_text(s_settings_error, "");
        if (s_anchor_dialog) lv_obj_add_flag(s_anchor_dialog, LV_OBJ_FLAG_HIDDEN);
        if (s_settings_saved_popup) {
            lv_obj_clear_flag(s_settings_saved_popup, LV_OBJ_FLAG_HIDDEN);
            lv_obj_move_foreground(s_settings_saved_popup);
        }
        lv_timer_t *timer = lv_timer_create(savedPopupTimer, 2000, nullptr);
        lv_timer_set_repeat_count(timer, 1);
        return;
    }
    if (action == 6) { /* Stage factory defaults; Save persists them to NVS. */
        const int *map = s_settings_page == SettingsPage::Control
            ? s_control_setting_map : s_sensor_setting_map;
        for (int slot = 0; slot < kVisibleSettingCount; ++slot) {
            const int index = map[slot];
            if (index < 0 || index >= kSettingCount) continue;
            s_setting_data[index] = s_setting_defaults[index];
        }
        s_setting_selected = 0;
        refresh_setting_ui();
        return;
    }
    const int previous_selected = s_setting_selected;
    const int *map = s_settings_page == SettingsPage::Control
        ? s_control_setting_map : s_sensor_setting_map;
    if (action >= 100 && action < 100 + kVisibleSettingCount) {
        const int slot = action - 100;
        if (map[slot] >= 0) {
            s_setting_selected = slot;
            refresh_setting_ui(previous_selected);
        }
        return;
    }
    const int index = map[s_setting_selected];
    if (index < 0 || index >= kSettingCount) return;
    if (action == 2) s_setting_data[index] -= s_setting_step[index];
    if (action == 3) s_setting_data[index] += s_setting_step[index];
    if (s_setting_data[index] < s_setting_min[index]) s_setting_data[index] = s_setting_min[index];
    if (s_setting_data[index] > s_setting_max[index]) s_setting_data[index] = s_setting_max[index];
    /* Touch repeat updates only the old/new rows and current value. Redrawing all
       16 ARGB canvases on every press can starve the LVGL core and trip IDLE1. */
    refresh_setting_ui(previous_selected);
}

static void lidarSettingsLongPressEvent(lv_event_t *e)
{
    if (lv_event_get_code(e) != LV_EVENT_LONG_PRESSED ||
        !s_settings_overlay) return;
    for (int i = 0; i < kSettingCount; ++i) s_setting_saved[i] = s_setting_data[i];
    s_settings_page = SettingsPage::Sensor;
    if (s_settings_error)
        lv_label_set_text(s_settings_error, SweeperUI::anchorInstallation().configured ?
            "" : "MEASURE OR ENTER ANCHOR DISTANCES / HEIGHTS, THEN SAVE");
    s_setting_selected = 0;
    refresh_setting_ui();
    lv_obj_clear_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
    s_touch_controls_blocked.store(true);
    lv_obj_move_foreground(s_settings_overlay);
}

static void draw_button_korean(lv_obj_t *canvas, const char *text,
                               uint32_t color = kMainText)
{
    if (!canvas) return;
    lv_canvas_fill_bg(canvas, lv_color_hex(0x000000), LV_OPA_TRANSP);
    int width = ycb_hangul_measure(text, 3);
    int x = (232 - width) / 2;
    if (x < 0) x = 0;
    ycb_hangul_draw(canvas, x, 4, lv_color_hex(color),
                    lv_color_hex(0x000000), text, 3, true);
    lv_obj_invalidate(canvas);
}

/* Follow tile title row: the icon sits left of the title and the pair is
   centered horizontally with a top margin. */
static void draw_follow_title(lv_obj_t *icon, lv_obj_t *canvas, const char *text)
{
    if (!canvas) return;
    constexpr int kInnerWidth = 247;
    constexpr int kIconWidth = 28;
    constexpr int kGap = 8;
    constexpr int kTop = 6;
    lv_canvas_fill_bg(canvas, lv_color_hex(0x000000), LV_OPA_TRANSP);
    const int width = ycb_hangul_measure(text, 3);
    const int start = std::max(0, (kInnerWidth - (kIconWidth + kGap + width)) / 2);
    ycb_hangul_draw(canvas, 0, 4, lv_color_hex(kMainText),
                    lv_color_hex(0x000000), text, 3, true);
    lv_obj_set_align(canvas, LV_ALIGN_TOP_LEFT);
    lv_obj_set_pos(canvas, start + kIconWidth + kGap, kTop);
    if (icon) {
        lv_obj_set_align(icon, LV_ALIGN_TOP_LEFT);
        lv_obj_set_pos(icon, start, kTop + 4 + (48 - 30) / 2);
    }
    lv_obj_invalidate(canvas);
}

void SweeperUI::buttonEvent(lv_event_t *e)
{
    control_cmd_t cmd = (control_cmd_t)(uintptr_t)lv_event_get_user_data(e);
    const lv_event_code_t activation = cmd == CMD_SETTINGS
        ? LV_EVENT_LONG_PRESSED : LV_EVENT_CLICKED;
    if (lv_event_get_code(e) != activation) return;
    if (cmd == CMD_STOP || cmd == CMD_ESTOP || cmd == CMD_FOLLOW_START || cmd == CMD_SETTINGS)
        s_manual_press.cancel();
    if (cmd == CMD_SETTINGS) s_pending_cmd = CMD_STOP;
    if (cmd == CMD_SETTINGS && s_settings_overlay != nullptr) {
        if (lv_obj_has_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN)) {
            for (int i = 0; i < kSettingCount; ++i) s_setting_saved[i] = s_setting_data[i];
            s_settings_page = SettingsPage::Control;
            s_setting_selected = 0;
            refresh_setting_ui();
            lv_obj_clear_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
            s_touch_controls_blocked.store(true);
        } else {
            lv_obj_add_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
            s_touch_controls_blocked.store(false);
        }
        return;
    }
    s_pending_cmd = cmd;
}

void SweeperUI::manualButtonEvent(lv_event_t *e)
{
    const auto code = lv_event_get_code(e);
    const auto cmd = (control_cmd_t)(uintptr_t)lv_event_get_user_data(e);
    const auto now = (unsigned long long)esp_timer_get_time();
    ManualPress::Action action{ManualPress::None, 0};
    if (code == LV_EVENT_PRESSED) {
        action = s_manual_press.begin((int)cmd, now);
    } else if (s_manual_press.direction == (int)cmd) {
        if (code == LV_EVENT_PRESSING) action = s_manual_press.update(now);
        else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST)
            action = s_manual_press.release(now, code == LV_EVENT_PRESS_LOST);
    }
    if (action.kind == ManualPress::Tap) {
        switch ((control_cmd_t)action.direction) {
        case CMD_FORWARD: s_pending_cmd = CMD_TAP_FORWARD; break;
        case CMD_REVERSE: s_pending_cmd = CMD_TAP_REVERSE; break;
        case CMD_LEFT: s_pending_cmd = CMD_TAP_LEFT; break;
        case CMD_RIGHT: s_pending_cmd = CMD_TAP_RIGHT; break;
        default: s_pending_cmd = CMD_STOP; break;
        }
    } else if (action.kind == ManualPress::Hold) {
        s_pending_cmd = (control_cmd_t)action.direction;
    } else if (action.kind == ManualPress::Stop) {
        s_pending_cmd = CMD_STOP;
    } else if (action.kind == ManualPress::Release) {
        s_pending_cmd = CMD_MANUAL_RELEASE;
    }
    if (action.kind != ManualPress::None)
        ESP_LOGI("HMI_INPUT", "gesture=%d direction=%d held_ms=%llu",
                 (int)action.kind, action.direction, (now - s_manual_press.since) / 1000);

}

void SweeperUI::vehicleDrawEvent(lv_event_t *e)
{
    lv_layer_t *layer = lv_event_get_layer(e);
    if (!layer) return;
    lv_area_t coords;
    lv_obj_get_coords(lv_event_get_target_obj(e), &coords);
    const int center_x = coords.x1 + kAnchorOverlayOriginX;
    const int center_y = coords.y1 + kAnchorOverlayOriginY;
    constexpr float pixels_per_cm = kLidarFiveMeterRadius / 500.0f;
    auto anchor_marker = [&](float right_cm, float rear_cm, const char *name, int label_offset) {
        const int x = center_x + (int)lroundf(right_cm * pixels_per_cm);
        const int y = center_y - (int)lroundf(rear_cm * pixels_per_cm);
        lv_draw_rect_dsc_t marker;
        lv_draw_rect_dsc_init(&marker);
        marker.bg_color = lv_color_hex(0xFFD700);
        marker.bg_opa = LV_OPA_COVER;
        marker.border_color = lv_color_hex(0x111111);
        marker.border_width = 1;
        marker.radius = LV_RADIUS_CIRCLE;
        lv_area_t marker_area = {x - 4, y - 4, x + 4, y + 4};
        lv_draw_rect(layer, &marker, &marker_area);

        lv_draw_label_dsc_t text;
        lv_draw_label_dsc_init(&text);
        text.text = name;
        text.font = &lv_font_montserrat_12;
        text.color = lv_color_hex(0x111111);
        text.align = LV_TEXT_ALIGN_CENTER;
        lv_area_t text_area = {x - 12, y + label_offset,
                               x + 12, y + label_offset + 14};
        lv_draw_label(layer, &text, &text_area);
    };
    /* LiDAR display origin is deliberately placed at the vehicle center. */
    lv_draw_rect_dsc_t lidar;
    lv_draw_rect_dsc_init(&lidar);
    lidar.bg_color = lv_color_hex(0xE3B341);
    lidar.border_color = lv_color_hex(0xFFF2A8);
    lidar.border_width = 2; lidar.radius = LV_RADIUS_CIRCLE;
    lv_area_t la = {center_x - 7, center_y - 7, center_x + 7, center_y + 7};
    lv_draw_rect(layer, &lidar, &la);

    const auto installation = anchorInstallation();
    const auto a2 = UwbGeometry::frontAnchor(installation);
    const bool pair_only = anchorCount() == 2;
    if (pair_only || (installation.configured && a2.valid)) {
        const float half = installation.baseline_cm * 0.5f;
        anchor_marker(-half, 0, "A1", -20);
        anchor_marker(half, 0, "A0", -20);
        // The geometry solver's positive lateral axis points toward A1.
        if (!pair_only) anchor_marker(-a2.right_cm, a2.forward_cm, "A2", -20);
    }
}

extern "C" void sweeper_touch_control_keys(const uint16_t *x, const uint16_t *y,
                                            uint8_t count)
{
    unsigned lift_keys = 0;
    bool cruise = false;
    if (!s_touch_controls_blocked.load()) {
        for (uint8_t i = 0; i < count; ++i) {
            if (x[i] >= 769 && x[i] <= 1020 && y[i] >= 126 && y[i] <= 282)
                lift_keys |= 1u;
            if (x[i] >= 769 && x[i] <= 1020 && y[i] >= 287 && y[i] <= 445)
                lift_keys |= 2u;
            if (x[i] >= 4 && x[i] <= 255 && y[i] >= 450 && y[i] <= 595)
                cruise = true;
        }
    }
    InputManager::instance().publishTouchAux(static_cast<uint8_t>(lift_keys), cruise);
}

extern "C" bool sweeper_touch_points(const uint16_t *x, const uint16_t *y, uint8_t count) {
    return SweeperUI::touchPoints(x, y, count);
}

bool SweeperUI::touchPoints(const uint16_t *x, const uint16_t *y, uint8_t count)
{
    auto hit = [](lv_obj_t *obj, int px, int py) {
        if (!obj || !lv_obj_is_valid(obj) || !lv_obj_is_visible(obj)) return false;
        lv_area_t area;
        lv_obj_get_coords(obj, &area);
        return px >= area.x1 && px <= area.x2 && py >= area.y1 && py <= area.y2;
    };
    unsigned keys = 0;
    bool stop = false, estop = false;
    const bool overlay = OtaUpdate::requested() || OtaUpdate::settingsVisible() || (s_settings_overlay &&
        !lv_obj_has_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN));
    if (!count) s_touch_release_required = false;
    for (unsigned i = 0; i < count && !overlay; ++i) {
        for (unsigned k = 0; k < 4; ++k)
            if (hit(s_direction_buttons[k], x[i], y[i])) keys |= 1u << k;
        stop |= hit(s_touch_stop, x[i], y[i]);
        estop |= hit(s_touch_estop, x[i], y[i]);
    }
    const InputManager::Snapshot touch_state = InputManager::instance().read();
    const unsigned previous_lift_keys = liftKeys();
    const bool consumed = keys || s_touch_keys || previous_lift_keys ||
                          touch_state.touch_lift_keys || touch_state.touch_cruise ||
                          stop || estop || s_touch_release_required;
    if (stop || estop) {
        s_touch_release_required = true;
        s_pending_cmd = estop ? CMD_ESTOP : CMD_STOP;
    }
    if (s_touch_release_required || overlay) {
        keys = 0;
    }
    if (keys != s_touch_keys && !stop && !estop) {
        control_cmd_t cmd = keys == 0 && !overlay && !s_touch_release_required
            ? CMD_MANUAL_RELEASE : CMD_STOP;
        switch (keys) {
        case 4: cmd = CMD_LEFT; break;
        case 8: cmd = CMD_RIGHT; break;
        default: break;
        }
        s_pending_cmd = cmd;
    }
    if (keys != s_touch_keys) {
        s_touch_keys = keys;
        update_direction_button_colors();
    }
    const bool other_touch_active = touch_state.touch_lift_keys != 0 || touch_state.touch_cruise;
    InputManager::instance().publishTouchDirection(static_cast<uint8_t>(keys));
    return !overlay && consumed;
}

unsigned SweeperUI::liftKeys(bool *timed_out)
{
    const InputManager::Snapshot input = InputManager::instance().read();
    const unsigned keys = input.touch_lift_keys;
    const bool stale = !input.touch_sample_us ||
        esp_timer_get_time() - input.touch_sample_us > 200000;
    if (timed_out) *timed_out = stale && keys != 0;
    return stale ? 0 : keys;
}

bool SweeperUI::cruisePressed()
{
    const InputManager::Snapshot input = InputManager::instance().read();
    const bool stale = !input.touch_sample_us ||
        esp_timer_get_time() - input.touch_sample_us > 200000;
    return !stale && input.touch_cruise;
}

control_cmd_t SweeperUI::takeCommand()
{
    // One operation: a concurrent RELEASE/STOP must remain pending for the
    // next iteration, rather than being erased by a separate clear.
    return s_pending_cmd.exchange(CMD_NONE);
}

/* ═══════════════════════════════════════════════════════════
 *  상태 → 표현 변환
 * ═══════════════════════════════════════════════════════════ */
lv_color_t SweeperUI::stateColor(robot_state_t s)
{
    switch (s) {
    case S_FOLLOW:                                   return lv_color_hex(0x2EA043);
    case S_ALIGN: case S_TURN_L: case S_TURN_R:
    case S_MAN_FWD: case S_MAN_REV:
    case S_MAN_LEFT: case S_MAN_RIGHT:                return lv_color_hex(0x58A6FF);
    case S_NEAR:                                     return lv_color_hex(0xE3B341);
    case S_ESTOP: case S_NOSIG:                      return lv_color_hex(0xDA3633);
    default:                                         return lv_color_hex(0x8B949E);
    }
}

const char *SweeperUI::stateText(robot_state_t s)
{
    static const char *t[] = {
        "  IDLE  ", " FOLLOW ", "  ALIGN ",
        "  NEAR  ", " TURN L ", " TURN R ",
        " E-STOP ", "NO SIGNAL", " MAN FWD ",
        " MAN REV ", " MAN LEFT", "MAN RIGHT"
    };
    return ((unsigned)s < 12) ? t[s] : "?";
}

const char *SweeperUI::stateSym(robot_state_t s)
{
    switch (s) {
    case S_FOLLOW:              return LV_SYMBOL_UP;
    case S_NEAR:                return LV_SYMBOL_STOP;
    case S_ALIGN:               return LV_SYMBOL_REFRESH;
    case S_TURN_L:              return LV_SYMBOL_LEFT;
    case S_TURN_R:              return LV_SYMBOL_RIGHT;
    case S_ESTOP: case S_NOSIG: return LV_SYMBOL_WARNING;
    case S_MAN_FWD:              return LV_SYMBOL_UP;
    case S_MAN_REV:              return LV_SYMBOL_DOWN;
    case S_MAN_LEFT:             return LV_SYMBOL_LEFT;
    case S_MAN_RIGHT:            return LV_SYMBOL_RIGHT;
    default:                    return LV_SYMBOL_PAUSE;
    }
}

/* ═══════════════════════════════════════════════════════════
 *  내부 헬퍼 : arc 게이지 생성
 * ═══════════════════════════════════════════════════════════ */
static lv_obj_t *make_arc(lv_obj_t *parent, lv_coord_t y_offset)
{
    lv_obj_t *arc = lv_arc_create(parent);
    lv_obj_set_size(arc, 140, 140);
    lv_obj_align(arc, LV_ALIGN_TOP_MID, 0, y_offset);
    lv_arc_set_range(arc, 0, 300);
    lv_arc_set_value(arc, 0);
    lv_arc_set_bg_angles(arc, 135, 45);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x21262D), LV_PART_MAIN);
    lv_obj_set_style_arc_width(arc, 14,                     LV_PART_MAIN);
    lv_obj_set_style_arc_color(arc, lv_color_hex(0x2EA043), LV_PART_INDICATOR);
    lv_obj_set_style_arc_width(arc, 14,                     LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(arc,  LV_OPA_TRANSP,            LV_PART_KNOB);
    lv_obj_set_style_pad_all(arc, 0,                        LV_PART_KNOB);
    lv_obj_clear_flag(arc, LV_OBJ_FLAG_CLICKABLE);
    return arc;
}

/* 얇은 수평 구분선 */
static void make_divider(lv_obj_t *parent, lv_coord_t y, lv_coord_t w)
{
    lv_obj_t *d = lv_obj_create(parent);
    lv_obj_set_pos(d, (DISP_W - w) / 2, y);   /* 개략 위치; 패널 기준이면 조정 */
    lv_obj_set_size(d, w, 1);
    lv_obj_set_style_bg_color(d, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_border_width(d, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(d, 0, LV_PART_MAIN);
}

/* Keep a line object's invalidation area close to the actual segment.  A
 * full-panel line object makes LVGL redraw every canvas/image behind it and
 * can keep taskLVGL inside the software renderer long enough to starve IDLE0. */
static void set_line_segment(lv_obj_t *line, lv_point_precise_t points[2],
                             int x1, int y1, int x2, int y2, int padding = 4)
{
    if (!line) return;
    const int left = (x1 < x2 ? x1 : x2) - padding;
    const int top = (y1 < y2 ? y1 : y2) - padding;
    const int right = (x1 > x2 ? x1 : x2) + padding;
    const int bottom = (y1 > y2 ? y1 : y2) + padding;
    points[0] = {(lv_value_precise_t)(x1 - left),
                 (lv_value_precise_t)(y1 - top)};
    points[1] = {(lv_value_precise_t)(x2 - left),
                 (lv_value_precise_t)(y2 - top)};
    lv_obj_set_pos(line, left, top);
    lv_obj_set_size(line, right - left + 1, bottom - top + 1);
    lv_line_set_points_mutable(line, points, 2);
}

/* ═══════════════════════════════════════════════════════════
 *  SweeperUI::init()
 * ═══════════════════════════════════════════════════════════ */
void SweeperUI::init(bool can_ok)
{
    loadSettings();
    /* Main layout (1024 x 600). */
    {
        lv_obj_t *scr = lv_scr_act();
        lv_obj_set_style_bg_color(scr, lv_color_hex(kMainBackground), 0);
        lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
        lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

        auto box = [&](lv_obj_t *parent, int x, int y, int w, int h,
                       uint32_t bg, uint32_t border, int radius = 0) {
            lv_obj_t *o = lv_obj_create(parent);
            lv_obj_set_pos(o, x, y); lv_obj_set_size(o, w, h);
            lv_obj_set_style_bg_color(o, lv_color_hex(bg), 0);
            lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
            lv_obj_set_style_border_color(o, lv_color_hex(border), 0);
            lv_obj_set_style_border_width(o, 1, 0);
            lv_obj_set_style_radius(o, radius, 0);
            lv_obj_set_style_pad_all(o, 0, 0);
            lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
            return o;
        };
        auto label = [&](lv_obj_t *parent, const char *text, int x, int y,
                         int w, int h, const lv_font_t *font,
                         uint32_t color, lv_text_align_t align = LV_TEXT_ALIGN_CENTER) {
            lv_obj_t *l = lv_label_create(parent);
            lv_obj_set_pos(l, x, y); lv_obj_set_size(l, w, h);
            lv_label_set_text(l, text);
            bool in_settings = false;
            for (lv_obj_t *ancestor = parent; ancestor; ancestor = lv_obj_get_parent(ancestor)) {
                if (ancestor == s_settings_overlay) {
                    in_settings = true;
                    break;
                }
            }
            if (!in_settings) {
                if (color == 0xFFFFFF || color == 0xC9D1D9) color = kMainText;
                if (font == &lv_font_montserrat_18) font = &tracked_bold_18;
                else if (font == &lv_font_montserrat_24) font = &tracked_bold_24;
                else if (font == &lv_font_montserrat_28) font = &tracked_bold_28;
            }
            lv_obj_set_style_text_font(l, font, 0);
            lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
            lv_obj_set_style_text_align(l, align, 0);
            return l;
        };
        auto held_style = [&](lv_obj_t *b) {
            lv_obj_set_style_bg_color(b, lv_color_hex(kMainPressed),
                                       LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_color(b, lv_color_hex(kMainText),
                                           LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_width(b, 6, LV_PART_MAIN | LV_STATE_PRESSED);
        };
        auto button = [&](int x, int y, int w, int h, const char *icon,
                          const char *text, control_cmd_t cmd, uint32_t color) {
            /* Use a plain clickable object, not lv_button. The default button
               theme creates a pressed-state render layer for all child canvases;
               ARGB8888 buffers in PSRAM then keep taskLVGL in recolor_only(). */
            lv_obj_t *b = lv_obj_create(scr);
            lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_style_pad_all(b, 0, 0);
            lv_obj_set_pos(b, x, y); lv_obj_set_size(b, w, h);
            lv_obj_set_style_bg_color(b, lv_color_hex(color), 0);
            lv_obj_set_style_border_color(b, lv_color_hex(0x64748B), 0);
            lv_obj_set_style_border_width(b, 2, 0);
            lv_obj_set_style_radius(b, 0, 0);
            register_touch_button(b, cmd);
            bool manual = cmd == CMD_FORWARD || cmd == CMD_REVERSE ||
                          cmd == CMD_LEFT || cmd == CMD_RIGHT;
            if (manual) {
                /* Visual feedback only: change the plain object's background.
                   Do not transform/recolor its child canvas. */
                held_style(b);
                lv_obj_add_event_cb(b, manualButtonEvent, LV_EVENT_PRESSED,
                                    (void *)(uintptr_t)cmd);
                lv_obj_add_event_cb(b, manualButtonEvent, LV_EVENT_PRESSING,
                                    (void *)(uintptr_t)cmd);
                lv_obj_add_event_cb(b, manualButtonEvent, LV_EVENT_RELEASED,
                                    (void *)(uintptr_t)cmd);
                lv_obj_add_event_cb(b, manualButtonEvent, LV_EVENT_PRESS_LOST,
                                    (void *)(uintptr_t)cmd);
            } else if (cmd != CMD_NONE) {
                lv_obj_add_event_cb(b, buttonEvent,
                                    cmd == CMD_SETTINGS ? LV_EVENT_LONG_PRESSED : LV_EVENT_CLICKED,
                                    (void *)(uintptr_t)cmd);
            }
            lv_obj_t *ic = lv_label_create(b);
            lv_label_set_text(ic, icon);
            lv_obj_set_style_text_font(ic, &lv_font_montserrat_28, 0);
            lv_obj_set_style_text_color(ic, lv_color_hex(kMainText), 0);
            lv_obj_align(ic, LV_ALIGN_TOP_MID, 0, cmd == CMD_SETTINGS ? 14 : 22);
            lv_obj_t *text_canvas = lv_canvas_create(b);
            lv_obj_set_style_image_recolor_opa(text_canvas, LV_OPA_TRANSP,
                                                LV_PART_MAIN | LV_STATE_ANY);
            lv_obj_set_size(text_canvas, 232, 56);
            lv_obj_align(text_canvas, LV_ALIGN_BOTTOM_MID, 0, -18);
            void *text_buf = heap_caps_calloc(232 * 56, 4, MALLOC_CAP_SPIRAM);
            if (text_buf) {
                lv_canvas_set_buffer(text_canvas, text_buf, 232, 56,
                                     LV_COLOR_FORMAT_ARGB8888);
                draw_button_korean(text_canvas, text);
            }
            return b;
        };

        lv_obj_t *battery_tile = box(scr, 4, 4, 251, 118, kMainBackground, 0x64748B, 6);
        m_battery_card = battery_tile;
        label(battery_tile, LV_SYMBOL_BATTERY_FULL, 10, 10, 36, 34,
              &lv_font_montserrat_28, kMainGreen);
        label(battery_tile, "BATTERY", 48, 12, 190, 30,
              &lv_font_montserrat_24, kMainText, LV_TEXT_ALIGN_LEFT);
        m_battery_voltage = label(battery_tile, "--.-", 8, 48, 85, 34,
                                  &lv_font_montserrat_28, kMainText, LV_TEXT_ALIGN_RIGHT);
        label(battery_tile, "V", 95, 48, 26, 34,
              &lv_font_montserrat_28, kMainText, LV_TEXT_ALIGN_LEFT);
        m_battery_percent = label(battery_tile, "--", 138, 48, 64, 34,
                                  &lv_font_montserrat_28, kMainText, LV_TEXT_ALIGN_RIGHT);
        label(battery_tile, "%", 204, 48, 36, 34,
              &lv_font_montserrat_28, kMainText, LV_TEXT_ALIGN_LEFT);
        m_battery_bar = lv_bar_create(battery_tile);
        lv_obj_set_pos(m_battery_bar, 10, 93);
        lv_obj_set_size(m_battery_bar, 230, 14);
        lv_bar_set_range(m_battery_bar, 0, 100);
        lv_bar_set_value(m_battery_bar, 0, LV_ANIM_OFF);
        lv_obj_set_style_bg_color(m_battery_bar, lv_color_hex(0xE2E8F0), LV_PART_MAIN);
        lv_obj_set_style_bg_color(m_battery_bar, lv_color_hex(kMainGreen), LV_PART_INDICATOR);
        lv_obj_set_style_radius(m_battery_bar, 4, LV_PART_MAIN);
        lv_obj_set_style_radius(m_battery_bar, 4, LV_PART_INDICATOR);
        /* Tag/vehicle relative-position card. */
        lv_obj_t *dir = box(scr, 259, 4, kLidarCardWidth, kLidarCardHeight,
                            kMainBackground, 0x64748B, 8);
        for (uint8_t i = 0; i < 2; ++i) {
            m_camera_preview_buffers[i] = static_cast<uint16_t *>(heap_caps_calloc(
                kCameraPreviewWidth * kCameraPreviewHeight, sizeof(uint16_t),
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        }
        if (m_camera_preview_buffers[0] && m_camera_preview_buffers[1]) {
            m_camera_preview = lv_canvas_create(dir);
            lv_canvas_set_buffer(m_camera_preview, m_camera_preview_buffers[0],
                                 kCameraPreviewWidth, kCameraPreviewHeight,
                                 LV_COLOR_FORMAT_RGB565);
            lv_obj_set_pos(m_camera_preview, 0,
                           kLidarCardHeight - kCameraPreviewHeight);
            lv_obj_clear_flag(m_camera_preview, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_flag(m_camera_preview, LV_OBJ_FLAG_HIDDEN);
            m_camera_fps = lv_label_create(m_camera_preview);
            lv_label_set_text(m_camera_fps, "-- FPS");
            lv_obj_align(m_camera_fps, LV_ALIGN_TOP_LEFT, 4, 4);
            lv_obj_set_style_text_font(m_camera_fps, &lv_font_montserrat_12, 0);
            lv_obj_set_style_text_color(m_camera_fps, lv_color_white(), 0);
            lv_obj_set_style_bg_color(m_camera_fps, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(m_camera_fps, LV_OPA_70, 0);
            lv_obj_set_style_pad_hor(m_camera_fps, 4, 0);
        } else {
            heap_caps_free(m_camera_preview_buffers[0]);
            heap_caps_free(m_camera_preview_buffers[1]);
            m_camera_preview_buffers[0] = nullptr;
            m_camera_preview_buffers[1] = nullptr;
        }
        m_diff_val = label(dir, "+0.0°", 280, 10, 140, 24,
                           &lv_font_montserrat_18, 0xFFFFFF, LV_TEXT_ALIGN_LEFT);
        m_avg_val = label(dir, "--- cm", 280, 34, 140, 24,
                          &lv_font_montserrat_18, 0xC9D1D9, LV_TEXT_ALIGN_LEFT);
        lv_obj_add_flag(m_diff_val, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(m_avg_val, LV_OBJ_FLAG_HIDDEN);
        /* Small circular TAG marker, centred on the measured position. */
        m_dir_target = box(dir, kLidarOriginX - 12, kLidarOriginY - 12, 24, 24, 0xDBEAFE, kMainBlue, 12);
        lv_obj_add_flag(m_dir_target, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(m_dir_target, LV_OBJ_FLAG_CLICKABLE);
        label(m_dir_target, "T", 0, 3, 24, 18,
              &lv_font_montserrat_12, 0xFFFFFF);
        m_dir_line = lv_line_create(dir);
        set_line_segment(m_dir_line, m_dir_line_points, kLidarOriginX, kLidarOriginY,
                         kLidarOriginX, kLidarOriginY);
        lv_obj_add_flag(m_dir_line, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_style_line_color(m_dir_line, lv_color_hex(kMainMuted), 0);
        lv_obj_set_style_line_width(m_dir_line, 2, 0);
        lv_obj_set_style_line_dash_width(m_dir_line, 6, 0);
        lv_obj_set_style_line_dash_gap(m_dir_line, 5, 0);
        lv_obj_move_to_index(m_dir_line, 1);

        if (kLidarOverlayEnabled) {
        /* Pre-render both rings once. A single canvas avoids queuing dozens
           of arc draw tasks every frame, which can exhaust LVGL draw memory. */
        lv_obj_t *range_canvas = lv_canvas_create(dir);
        lv_obj_set_pos(range_canvas, 0, 0);
        lv_obj_set_size(range_canvas, kLidarCardWidth, kLidarCardHeight);
        lv_obj_set_style_image_recolor_opa(range_canvas, LV_OPA_TRANSP,
                                           LV_PART_MAIN | LV_STATE_ANY);
        lv_obj_clear_flag(range_canvas, LV_OBJ_FLAG_CLICKABLE);
        void *range_buf = heap_caps_calloc(kLidarCardWidth * kLidarCardHeight,
                                          4, MALLOC_CAP_SPIRAM);
        if (range_buf) {
            lv_canvas_set_buffer(range_canvas, range_buf, kLidarCardWidth, kLidarCardHeight,
                                 LV_COLOR_FORMAT_ARGB8888);
            s_lidar_range_canvas = range_canvas;
            redrawLidarRangeCanvas(static_cast<uint32_t *>(range_buf));
        } else {
            lv_obj_add_flag(range_canvas, LV_OBJ_FLAG_HIDDEN);
        }
        lv_obj_move_to_index(range_canvas, 2);
        /* Cute cat eyes in the upper part of the 3 m ring. */
        {
            m_cat_eyes = lv_obj_create(dir);
            lv_obj_set_pos(m_cat_eyes, kCatEyesX, kCatEyesY);
            lv_obj_set_size(m_cat_eyes, kCatEyesWidth, kCatEyesHeight);
            lv_obj_set_style_bg_opa(m_cat_eyes, LV_OPA_TRANSP, 0);
            lv_obj_set_style_border_width(m_cat_eyes, 0, 0);
            lv_obj_set_style_pad_all(m_cat_eyes, 0, 0);
            lv_obj_clear_flag(m_cat_eyes, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_clear_flag(m_cat_eyes, LV_OBJ_FLAG_CLICKABLE);
            auto make_eye_part = [&](uint32_t color) {
                lv_obj_t *part = lv_obj_create(m_cat_eyes);
                lv_obj_set_style_radius(part, LV_RADIUS_CIRCLE, 0);
                lv_obj_set_style_bg_color(part, lv_color_hex(color), 0);
                lv_obj_set_style_bg_opa(part, LV_OPA_COVER, 0);
                lv_obj_set_style_border_width(part, 0, 0);
                lv_obj_set_style_pad_all(part, 0, 0);
                lv_obj_clear_flag(part, LV_OBJ_FLAG_CLICKABLE);
                return part;
            };
            for (int i = 0; i < 2; ++i) {
                m_cat_eye_outline[i] = make_eye_part(0x1F2937);
                m_cat_eye_white[i] = make_eye_part(0xFFFFFF);
                m_cat_eye_iris[i] = make_eye_part(0xA3D83F);
                m_cat_eye_pupil[i] = make_eye_part(0x0A0A0F);
                m_cat_eye_glint[i] = make_eye_part(0xFFFFFF);
                lv_obj_set_size(m_cat_eye_outline[i], 54, 54);
                lv_obj_set_size(m_cat_eye_white[i], 50, 50);
                lv_obj_set_size(m_cat_eye_iris[i], 32, 32);
                lv_obj_set_size(m_cat_eye_pupil[i], 16, 25);
                lv_obj_set_size(m_cat_eye_glint[i], 6, 6);
            }
            m_cat_drawn_look = 99.0f;
            m_cat_drawn_open = -1.0f;
            m_cat_drawn_dilate = -1.0f;
            m_cat_eye_timer = lv_timer_create(catEyeTimer, 33, this);
            if (m_cat_eye_timer) catEyeTimer(m_cat_eye_timer);
        }
        /* Range captions sit directly on the upper-right arc of each ring. */
        label(dir, "5 m", 451, kLidarOriginY - 84, 44, 24,
              &lv_font_montserrat_18, kMainPurple);
        label(dir, "3 m", 347, kLidarOriginY - 105, 44, 24,
              &lv_font_montserrat_18, kMainGreen);
        /* TAG collection status is above ESP-NOW RSSI at the right edge. */
        m_tag_remote = label(dir, "--- dBm",
                             314, 40, kTagStatusWidth, 23,
                             &lv_font_montserrat_18, 0xFFFFFF,
                             LV_TEXT_ALIGN_RIGHT);
        void *tag_status_buf = heap_caps_calloc(kTagStatusWidth * kTagStatusHeight,
                                                4, MALLOC_CAP_SPIRAM);
        if (tag_status_buf) {
            m_tag_status_canvas = lv_canvas_create(dir);
            lv_obj_set_pos(m_tag_status_canvas, 314, 8);
            lv_obj_clear_flag(m_tag_status_canvas, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_set_style_image_recolor_opa(m_tag_status_canvas, LV_OPA_TRANSP, LV_PART_MAIN);
            lv_canvas_set_buffer(m_tag_status_canvas, tag_status_buf, kTagStatusWidth,
                                 kTagStatusHeight, LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(m_tag_status_canvas, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
        }
        /* Static captions stay on the canvas; live numbers are LVGL labels. */
        m_lidar_person_info = lv_canvas_create(dir);
        constexpr int pose_info_width = 192;
        constexpr int pose_info_right_margin = 8;
        lv_obj_set_pos(m_lidar_person_info,
                       kLidarCardWidth - pose_info_width - pose_info_right_margin, 370);
        lv_obj_set_size(m_lidar_person_info, pose_info_width, 60);
        lv_obj_clear_flag(m_lidar_person_info, LV_OBJ_FLAG_CLICKABLE);
        void *person_buf = heap_caps_calloc(192 * 60, 4,
                                            MALLOC_CAP_SPIRAM);
        if (person_buf) {
            lv_canvas_set_buffer(m_lidar_person_info, person_buf, 192, 60,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(m_lidar_person_info, lv_color_hex(0x000000),
                              LV_OPA_TRANSP);
            const lv_color_t white = lv_color_hex(kMainText);
            const lv_color_t clear = lv_color_hex(0x000000);
            ycb_hangul_draw(m_lidar_person_info, 0,   1, white, clear,
                            "PERSON", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 64,  1, white, clear,
                            "---", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 92,  1, white, clear,
                            "cm", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 128, 1, white, clear,
                            "----°", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 0,   21, white, clear,
                            "UWB", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 64,  21, white, clear,
                            "---", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 92,  21, white, clear,
                            "cm", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 128, 21, white, clear,
                            "----°", 1, true);
            const lv_color_t yellow = lv_color_hex(kMainAmber);
            ycb_hangul_draw(m_lidar_person_info, 0,   41, yellow, clear,
                            "BRIDGE", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 64,  41, yellow, clear,
                            "---", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 92,  41, yellow, clear,
                            "cm", 1, true);
            ycb_hangul_draw(m_lidar_person_info, 128, 41, yellow, clear,
                            "----°", 1, true);
        } else {
            lv_obj_delete(m_lidar_person_info);
            m_lidar_person_info = nullptr;
        }
        if (m_lidar_person_info) {
            for (int row = 0; row < 3; ++row) {
                const int y = row * 20;
                const uint32_t color = row == 2 ? kMainAmber : kMainText;
                m_lidar_person_values[row][0] = label(m_lidar_person_info, "---",
                    63, y, 28, 20, &lv_font_montserrat_14, color);
                m_lidar_person_values[row][1] = label(m_lidar_person_info, "----°",
                    126, y, 60, 20, &lv_font_montserrat_14, color);
                for (int col = 0; col < 2; ++col) {
                    lv_obj_set_style_bg_color(m_lidar_person_values[row][col],
                                              lv_color_hex(kMainBackground), 0);
                    lv_obj_set_style_bg_opa(m_lidar_person_values[row][col],
                                            LV_OPA_COVER, 0);
                    lv_obj_set_style_pad_all(m_lidar_person_values[row][col], 0, 0);
                }
            }
        }
        /* Faint left/right boundaries of the configured LiDAR detection
           sector, extending from the sensor origin to the absolute 5 m ring. */
        for (int i = 0; i < 2; ++i) {
            m_lidar_range_lines[i] = lv_line_create(dir);
            set_line_segment(m_lidar_range_lines[i],
                             m_lidar_range_line_points[i],
                             kLidarOriginX, kLidarOriginY,
                             kLidarOriginX, kLidarOriginY + kLidarFiveMeterRadius);
            lv_obj_set_style_line_color(m_lidar_range_lines[i],
                                        lv_color_hex(kMainBlue), 0);
            lv_obj_set_style_line_opa(m_lidar_range_lines[i], LV_OPA_40, 0);
            lv_obj_set_style_line_width(m_lidar_range_lines[i], 2, 0);
            lv_obj_move_to_index(m_lidar_range_lines[i], 3 + i);
        }

        for (int i = 0; i < 36; ++i) {
            m_lidar_points[i] = box(dir, kLidarOriginX - 3, kLidarOriginY - 3, 6, 6,
                                    kMainAmber, kMainAmber, 3);
            lv_obj_set_style_border_width(m_lidar_points[i], 0, 0);
            lv_obj_clear_flag(m_lidar_points[i], LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_flag(m_lidar_points[i], LV_OBJ_FLAG_HIDDEN);
        }
        /* Keep the marker above the plot and below the settings overlay. */
        m_lidar_person_marker = lv_canvas_create(scr);
        lv_obj_set_pos(m_lidar_person_marker, 259 + kLidarOriginX - 12,
                       4 + kLidarOriginY - 14);
        lv_obj_set_size(m_lidar_person_marker, 24, 28);
        lv_obj_clear_flag(m_lidar_person_marker, LV_OBJ_FLAG_CLICKABLE);
        void *person_marker_buf = heap_caps_calloc(24 * 28, 4,
                                                   MALLOC_CAP_SPIRAM);
        if (person_marker_buf) {
            lv_canvas_set_buffer(m_lidar_person_marker, person_marker_buf,
                                 24, 28, LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(m_lidar_person_marker, lv_color_hex(0x000000),
                              LV_OPA_TRANSP);
            const lv_color_t white = lv_color_hex(kMainText);
            auto pixel = [&](int x, int y) {
                if (x >= 0 && x < 24 && y >= 0 && y < 28)
                    lv_canvas_set_px(m_lidar_person_marker, x, y, white,
                                     LV_OPA_COVER);
            };
            for (int y = 1; y <= 6; ++y)
                for (int x = 9; x <= 14; ++x) {
                    const float dx = x - 11.5f, dy = y - 3.5f;
                    if (dx * dx + dy * dy <= 8.0f) pixel(x, y);
                }
            for (int y = 8; y <= 17; ++y)
                for (int x = 10; x <= 14; ++x) pixel(x, y);
            for (int y = 10; y <= 12; ++y)
                for (int x = 4; x <= 20; ++x) pixel(x, y);
            for (int y = 16; y <= 25; ++y) {
                const int spread = (y - 16) / 2;
                for (int w = -1; w <= 1; ++w) {
                    pixel(11 - spread + w, y);
                    pixel(13 + spread + w, y);
                }
            }
            lv_obj_add_flag(m_lidar_person_marker, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_delete(m_lidar_person_marker);
            m_lidar_person_marker = nullptr;
        }
        /* One ray is sufficient to emphasize the nearest obstacle. */
        m_lidar_rays[0] = lv_line_create(dir);
        set_line_segment(m_lidar_rays[0], m_lidar_ray_points[0],
                         kLidarOriginX, kLidarOriginY, kLidarOriginX, kLidarOriginY);
        lv_obj_set_style_line_width(m_lidar_rays[0], 3, 0);
        lv_obj_add_flag(m_lidar_rays[0], LV_OBJ_FLAG_HIDDEN);

        /* Vehicle center, LiDAR plot origin and TAG polar origin coincide. */
        m_vehicle = lv_obj_create(dir);
        lv_obj_set_pos(m_vehicle, kLidarOriginX - kAnchorOverlayOriginX,
                       kLidarOriginY - kAnchorOverlayOriginY);
        lv_obj_set_size(m_vehicle, 300, 185);
        lv_obj_set_style_bg_color(m_vehicle, lv_color_hex(0x0D1117), 0);
        lv_obj_set_style_bg_opa(m_vehicle, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(m_vehicle, 0, 0);
        lv_obj_set_style_pad_all(m_vehicle, 0, 0);
        lv_obj_clear_flag(m_vehicle, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(m_vehicle, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(m_vehicle, vehicleDrawEvent,
                            LV_EVENT_DRAW_MAIN, this);
        m_vehicle_info = label(dir, "0°  |  0 cm  |  PWM 0%",
                               110, 360, 292, 24,
                               &lv_font_montserrat_14, 0xC9D1D9);
        lv_obj_add_flag(m_vehicle_info, LV_OBJ_FLAG_HIDDEN);
        lv_obj_move_foreground(m_vehicle);
        // Establish radar stacking once so updates don't invalidate all layers.
        if (m_lidar_rays[0]) lv_obj_move_foreground(m_lidar_rays[0]);
        for (lv_obj_t *point : m_lidar_points)
            if (point) lv_obj_move_foreground(point);
        if (m_dir_line) lv_obj_move_to_index(m_dir_line, 1);
        if (m_dir_target) lv_obj_move_foreground(m_dir_target);
        }
        m_tag_a2_distance = label(dir, "A2: -- cm", 8, 56, 144, 24,
                                  &lv_font_montserrat_18, kMainAmber,
                                  LV_TEXT_ALIGN_LEFT);
        lv_obj_clear_flag(m_tag_a2_distance, LV_OBJ_FLAG_CLICKABLE);
        /* Stack the three UWB ranges in the upper-left corner. */
        m_val_dl = label(dir, "A0: --- cm", 8, 8, 144, 24,
                         &lv_font_montserrat_18, 0xFFFFFF,
                         LV_TEXT_ALIGN_LEFT);
        m_val_dr = label(dir, "A1: --- cm", 8, 32, 144, 24,
                         &lv_font_montserrat_18, 0xFFFFFF,
                         LV_TEXT_ALIGN_LEFT);
        /* Follow mode uses the project's YCB 16x16 bitmap font at x2,
           producing the requested 32x32 glyph cell without an LVGL font. */
        m_pose_quality = lv_canvas_create(dir);
        lv_obj_set_pos(m_pose_quality, 156, 4);
        lv_obj_set_size(m_pose_quality, 160, 38);
        lv_obj_clear_flag(m_pose_quality, LV_OBJ_FLAG_CLICKABLE);
        void *mode_buf = heap_caps_calloc(160 * 38, 4, MALLOC_CAP_SPIRAM);
        if (mode_buf) {
            lv_canvas_set_buffer(m_pose_quality, mode_buf, 160, 38,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(m_pose_quality, lv_color_hex(0x000000),
                              LV_OPA_TRANSP);
            const int mode_width = ycb_hangul_measure("UWB", 2);
            ycb_hangul_draw(m_pose_quality, (160 - mode_width) / 2, 3,
                            lv_color_hex(kMainAmber), lv_color_hex(0x000000),
                            "UWB", 2, true);
            m_follow_mode_value = 1;
        } else {
            lv_obj_delete(m_pose_quality);
            m_pose_quality = nullptr;
        }
        /* Transparent long-press surface for LiDAR settings.  It does not
           alter acquisition or drawing and opens the existing NVS-backed
           settings menu directly at items 11-14. */
        lv_obj_t *lidar_settings_touch = lv_obj_create(dir);
        lv_obj_set_pos(lidar_settings_touch, 0, 64);
        lv_obj_set_size(lidar_settings_touch, 512, 350);
        lv_obj_set_style_bg_opa(lidar_settings_touch, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(lidar_settings_touch, 0, 0);
        lv_obj_set_style_pad_all(lidar_settings_touch, 0, 0);
        lv_obj_clear_flag(lidar_settings_touch, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(lidar_settings_touch, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_event_cb(lidar_settings_touch, lidarSettingsLongPressEvent,
                            LV_EVENT_LONG_PRESSED, nullptr);

        /* Control area. */
        button(769,   4, 251, 118, LV_SYMBOL_SETTINGS, "설정",           CMD_SETTINGS,     0xF1F5F9);
        m_btn_follow = button(4, 126, 251, 157, LV_SYMBOL_PLAY,
                              "추종대기", CMD_FOLLOW_START, kFollowStoppedBackground);
        lv_obj_set_style_border_color(m_btn_follow, lv_color_hex(kMainRed), LV_PART_MAIN);
        /* Follow tile: title, icon + brake, distance/steering. The RPM gauges
           and L|R output live in a separate display-only tile below it. */
        m_icon_follow = lv_obj_get_child(m_btn_follow, 0);
        lv_obj_set_style_text_font(m_icon_follow, &lv_font_montserrat_28, 0);
        lv_obj_set_width(m_icon_follow, 28);
        lv_obj_set_style_text_align(m_icon_follow, LV_TEXT_ALIGN_CENTER, 0);
        m_lbl_follow = lv_obj_get_child(m_btn_follow, 1);
        draw_follow_title(m_icon_follow, m_lbl_follow, "추종대기");
        m_lift_buttons[0] = button(769, 126, 251, 157, LV_SYMBOL_UP,
                                   "상", CMD_NONE, 0xEFF6FF);
        m_lift_buttons[1] = button(769, 287, 251, 159, LV_SYMBOL_DOWN,
                                   "하", CMD_NONE, 0xFAF5FF);
        for (int i = 0; i < 2; ++i) {
            s_lift_buttons[i] = m_lift_buttons[i];
            held_style(m_lift_buttons[i]);
        }
        m_btn_fnr = button(  4, 450, 251, 146, LV_SYMBOL_UP,       "전진",           CMD_NONE,      0xEFF6FF);
        // Direction comes from the hardware F/N/R switch; touching this tile is
        // a momentary cruise key (hit-tested in touchPoints, see main.cpp).
        lv_obj_clear_flag(m_btn_fnr, LV_OBJ_FLAG_CLICKABLE);
        s_cruise_button = m_btn_fnr;
        m_icon_fnr = lv_obj_get_child(m_btn_fnr, 0);
        m_lbl_fnr = lv_obj_get_child(m_btn_fnr, 1);
        lv_obj_align(m_icon_fnr, LV_ALIGN_TOP_MID, 0, 10);
        lv_obj_align(m_lbl_fnr, LV_ALIGN_BOTTOM_MID, 0, -30);
        // Brake relay state sits along the bottom of the FNR tile.
        m_brake_status = label(m_btn_fnr, "BRAKE UNKNOWN", 4, 114, 239, 24,
                               &lv_font_montserrat_18, kMainRed);
        m_drive_card = box(m_btn_follow, 0, 66, 247, 84,
                           kMainBackground, 0x64748B, 0);
        lv_obj_set_style_bg_opa(m_drive_card, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(m_drive_card, 0, 0);
        lv_obj_clear_flag(m_drive_card, LV_OBJ_FLAG_CLICKABLE);
        auto fixed_korean = [&](const char *caption, int y) {
            lv_obj_t *cv = lv_canvas_create(m_drive_card);
            lv_obj_set_style_image_recolor_opa(cv, LV_OPA_TRANSP,
                                                LV_PART_MAIN | LV_STATE_ANY);
            lv_obj_set_pos(cv, 24, y);
            lv_obj_set_size(cv, 66, 34);
            lv_obj_clear_flag(cv, LV_OBJ_FLAG_CLICKABLE);
            void *buf = heap_caps_calloc(66 * 34, 4, MALLOC_CAP_SPIRAM);
            if (buf) {
                lv_canvas_set_buffer(cv, buf, 66, 34,
                                     LV_COLOR_FORMAT_ARGB8888);
                lv_canvas_fill_bg(cv, lv_color_hex(0x161B22), LV_OPA_TRANSP);
                ycb_hangul_draw(cv, 0, 1, lv_color_hex(kMainText),
                                lv_color_hex(0x161B22), caption, 2, true);
            }
        };
        constexpr int kDriveRow0 = 4;
        constexpr int kDriveRow1 = 44;
        fixed_korean("거리", kDriveRow0);
        m_drive_distance = label(m_drive_card, "--", 92, kDriveRow0 + 3, 96, 30,
                                 &lv_font_montserrat_28, kMainMuted,
                                 LV_TEXT_ALIGN_RIGHT);
        lv_label_set_long_mode(m_drive_distance, LV_LABEL_LONG_CLIP);
        label(m_drive_card, "cm", 194, kDriveRow0 + 11, 36, 22,
              &lv_font_montserrat_18, kMainText, LV_TEXT_ALIGN_LEFT);
        fixed_korean("조향", kDriveRow1);
        m_drive_status = label(m_drive_card, "--", 92, kDriveRow1 + 3, 96, 30,
                               &lv_font_montserrat_28, kMainMuted,
                               LV_TEXT_ALIGN_RIGHT);
        lv_label_set_long_mode(m_drive_status, LV_LABEL_LONG_CLIP);
        label(m_drive_card, "°", 194, kDriveRow1 + 3, 20, 30,
              &lv_font_montserrat_28, kMainText, LV_TEXT_ALIGN_LEFT);
        /* Actual motor RPM feedback from CAN 0x5B8 as two half-dial gauges
           (0..5000 rpm, magnitude) in a separate display-only tile matching
           the right-hand lift tile split. Only the follow tile takes touch. */
        {
            static const char *rpm_ticks[] = {"0", "1", "2", "3", "4", "5", nullptr};
            constexpr int kGaugeSize = 116;
            constexpr int kGaugeTop = 12;
            constexpr int kCenterY = kGaugeTop + kGaugeSize / 2;
            lv_obj_t *rpm_tile = box(scr, 4, 287, 251, 159, 0xEFF6FF, 0x64748B, 0);
            lv_obj_set_style_border_width(rpm_tile, 2, 0);
            lv_obj_clear_flag(rpm_tile, LV_OBJ_FLAG_CLICKABLE);
            label(rpm_tile, "x1000 rpm", 0, kCenterY + 28,
                  247, 14, &lv_font_montserrat_12, kMainMuted);
            /* Keep the captions and separators static. Only the two numeric
               labels are refreshed, avoiding unnecessary redraws. */
            m_drive_l_pwm = label(rpm_tile, "+0%", 4, 122, 88, 28,
                                  &lv_font_montserrat_24, 0xC9D1D9,
                                  LV_TEXT_ALIGN_RIGHT);
            label(rpm_tile, "L | R", 94, 122, 59, 28,
                  &lv_font_montserrat_24, 0xC9D1D9, LV_TEXT_ALIGN_CENTER);
            m_drive_r_pwm = label(rpm_tile, "+0%", 155, 122, 88, 28,
                                  &lv_font_montserrat_24, 0xC9D1D9,
                                  LV_TEXT_ALIGN_LEFT);
            for (int i = 0; i < 2; ++i) {
                const int x = i == 0 ? 4 : 127;
                lv_obj_t *g = lv_scale_create(rpm_tile);
                lv_obj_set_pos(g, x, kGaugeTop);
                lv_obj_set_size(g, kGaugeSize, kGaugeSize);
                lv_obj_set_style_bg_opa(g, LV_OPA_TRANSP, LV_PART_MAIN);
                lv_obj_set_style_border_width(g, 0, LV_PART_MAIN);
                lv_obj_set_style_pad_all(g, 0, LV_PART_MAIN);
                lv_obj_set_style_arc_color(g, lv_color_hex(kMainText), LV_PART_MAIN);
                lv_obj_set_style_arc_width(g, 2, LV_PART_MAIN);
                lv_scale_set_mode(g, LV_SCALE_MODE_ROUND_INNER);
                lv_scale_set_range(g, 0, 5000);
                // 9 o'clock (0) clockwise over 12 o'clock to 3 o'clock (5000).
                lv_scale_set_rotation(g, 180);
                lv_scale_set_angle_range(g, 180);
                lv_scale_set_total_tick_count(g, 26);
                lv_scale_set_major_tick_every(g, 5);
                lv_scale_set_label_show(g, true);
                lv_scale_set_text_src(g, rpm_ticks);
                lv_obj_set_style_text_font(g, &lv_font_montserrat_12, LV_PART_INDICATOR);
                lv_obj_set_style_text_color(g, lv_color_hex(kMainText), LV_PART_INDICATOR);
                lv_obj_set_style_line_color(g, lv_color_hex(kMainText), LV_PART_INDICATOR);
                lv_obj_set_style_line_width(g, 3, LV_PART_INDICATOR);
                lv_obj_set_style_length(g, 10, LV_PART_INDICATOR);
                lv_obj_set_style_pad_radial(g, 4, LV_PART_INDICATOR);
                lv_obj_set_style_line_color(g, lv_color_hex(0x94A3B8), LV_PART_ITEMS);
                lv_obj_set_style_line_width(g, 1, LV_PART_ITEMS);
                lv_obj_set_style_length(g, 5, LV_PART_ITEMS);
                lv_obj_clear_flag(g, LV_OBJ_FLAG_CLICKABLE);
                lv_obj_clear_flag(g, LV_OBJ_FLAG_SCROLLABLE);
                lv_obj_t *needle = lv_line_create(g);
                lv_obj_set_style_line_color(needle, lv_color_hex(kMainRed), 0);
                lv_obj_set_style_line_width(needle, 3, 0);
                lv_obj_set_style_line_rounded(needle, true, 0);
                lv_obj_clear_flag(needle, LV_OBJ_FLAG_CLICKABLE);
                lv_scale_set_line_needle_value(g, needle, kGaugeSize / 2 - 8, 0);
                lv_obj_t *hub = lv_obj_create(rpm_tile);
                lv_obj_set_size(hub, 10, 10);
                lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, 0);
                lv_obj_set_style_bg_color(hub, lv_color_hex(kMainRed), 0);
                lv_obj_set_style_bg_opa(hub, LV_OPA_COVER, 0);
                lv_obj_set_style_border_width(hub, 0, 0);
                lv_obj_set_style_pad_all(hub, 0, 0);
                lv_obj_clear_flag(hub, LV_OBJ_FLAG_SCROLLABLE);
                lv_obj_clear_flag(hub, LV_OBJ_FLAG_CLICKABLE);
                lv_obj_set_pos(hub, x + kGaugeSize / 2 - 5, kCenterY - 5);
                m_rpm_gauge[i] = g;
                m_rpm_needle[i] = needle;
                m_rpm_hub[i] = hub;
                m_rpm_value[i] = label(rpm_tile, i == 0 ? "L ---" : "R ---",
                                       x, kCenterY + 4, kGaugeSize, 24,
                                       &lv_font_montserrat_18, kMainText);
                lv_obj_clear_flag(m_rpm_value[i], LV_OBJ_FLAG_CLICKABLE);
            }
        }
        lv_obj_t *btn_reverse = box(scr, 259, 450, 251, 146, 0xEFF6FF, 0x64748B, 0);
        // Pure display: no beep (Buzzer::attachToTree skips non-clickable
        // objects) and no command dispatch for this tile.
        lv_obj_clear_flag(btn_reverse, LV_OBJ_FLAG_CLICKABLE);
        /* AN2 manual speed-limit gauge fills the reverse tile; no icon/label,
           only the gauge. Ticks sweep the left semicircle (0% at 6 o'clock to
           MAX at 12 o'clock through 9 o'clock), minor/major tick sizes, a
           pivot hub at the needle's center, and a right-side "xx%" readout
           level with that pivot. */
        m_limit_gauge = lv_scale_create(btn_reverse);
        lv_obj_set_size(m_limit_gauge, 110, 110);
        lv_obj_align(m_limit_gauge, LV_ALIGN_LEFT_MID, 10, 0);
        lv_obj_set_style_bg_opa(m_limit_gauge, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_border_width(m_limit_gauge, 0, LV_PART_MAIN);
        lv_obj_set_style_arc_opa(m_limit_gauge, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_pad_all(m_limit_gauge, 2, LV_PART_MAIN);
        lv_scale_set_mode(m_limit_gauge, LV_SCALE_MODE_ROUND_OUTER);
        lv_scale_set_range(m_limit_gauge, 0, 100);
        lv_scale_set_angle_range(m_limit_gauge, 180);
        lv_scale_set_rotation(m_limit_gauge, 90);
        // 21 ticks every 5%, with every 5th (0/25/50/75/100) drawn major.
        lv_scale_set_total_tick_count(m_limit_gauge, 21);
        lv_scale_set_major_tick_every(m_limit_gauge, 5);
        lv_scale_set_label_show(m_limit_gauge, false);
        lv_obj_set_style_line_color(m_limit_gauge, lv_color_hex(kMainMuted), LV_PART_INDICATOR);
        lv_obj_set_style_line_width(m_limit_gauge, 3, LV_PART_INDICATOR);
        lv_obj_set_style_length(m_limit_gauge, 12, LV_PART_INDICATOR);
        lv_obj_set_style_line_color(m_limit_gauge, lv_color_hex(0x94A3B8), LV_PART_ITEMS);
        lv_obj_set_style_line_width(m_limit_gauge, 1, LV_PART_ITEMS);
        lv_obj_set_style_length(m_limit_gauge, 6, LV_PART_ITEMS);
        lv_obj_clear_flag(m_limit_gauge, LV_OBJ_FLAG_CLICKABLE);
        m_limit_needle = lv_line_create(m_limit_gauge);
        lv_obj_set_style_line_color(m_limit_needle, lv_color_hex(kMainRed), 0);
        lv_obj_set_style_line_width(m_limit_needle, 4, 0);
        lv_obj_set_style_line_rounded(m_limit_needle, true, 0);
        lv_obj_clear_flag(m_limit_needle, LV_OBJ_FLAG_CLICKABLE);
        lv_scale_set_line_needle_value(m_limit_gauge, m_limit_needle, -12, 0);
        // Needle pivot hub, centered on the scale's rotation point.
        lv_obj_t *limit_pivot = lv_obj_create(btn_reverse);
        lv_obj_set_size(limit_pivot, 14, 14);
        lv_obj_set_style_radius(limit_pivot, LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_bg_color(limit_pivot, lv_color_hex(kMainRed), 0);
        lv_obj_set_style_bg_opa(limit_pivot, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(limit_pivot, 2, 0);
        lv_obj_set_style_border_color(limit_pivot, lv_color_hex(kMainBackground), 0);
        lv_obj_set_style_pad_all(limit_pivot, 0, 0);
        lv_obj_clear_flag(limit_pivot, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_clear_flag(limit_pivot, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_align_to(limit_pivot, m_limit_gauge, LV_ALIGN_CENTER, 0, 0);
        // "0" / "MAX" end labels, shifted to the right of the tick ends.
        lv_obj_t *limit_zero = lv_label_create(btn_reverse);
        lv_label_set_text(limit_zero, "0");
        lv_obj_set_style_text_font(limit_zero, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(limit_zero, lv_color_hex(kMainMuted), 0);
        lv_obj_align_to(limit_zero, m_limit_gauge, LV_ALIGN_OUT_BOTTOM_RIGHT, 0, -2);
        lv_obj_t *limit_max = lv_label_create(btn_reverse);
        lv_label_set_text(limit_max, "MAX");
        lv_obj_set_style_text_font(limit_max, &lv_font_montserrat_12, 0);
        lv_obj_set_style_text_color(limit_max, lv_color_hex(kMainMuted), 0);
        lv_obj_align_to(limit_max, m_limit_gauge, LV_ALIGN_OUT_TOP_RIGHT, 0, 2);
        // Keep captions and percent units fixed; only the 7-segment digits
        // are repainted when their corresponding ADC value changes.
        auto make_percent_digits = [&](int y, const char *caption) -> lv_obj_t * {
            label(btn_reverse, caption, 130, y, 84, 16,
                  &lv_font_montserrat_12, kMainMuted);
            lv_obj_t *digits = lv_canvas_create(btn_reverse);
            constexpr int kDigitsWidth = 84;  // ycb_7seg_width(2, 3)
            constexpr int kDigitsHeight = 34; // ycb_7seg_height(2)
            lv_obj_set_pos(digits, 130, y + 14);
            lv_obj_set_size(digits, kDigitsWidth, kDigitsHeight);
            lv_obj_clear_flag(digits, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_clear_flag(digits, LV_OBJ_FLAG_SCROLLABLE);
            void *buffer = heap_caps_calloc(kDigitsWidth * kDigitsHeight, 4,
                                             MALLOC_CAP_SPIRAM);
            if (buffer) {
                lv_canvas_set_buffer(digits, buffer, kDigitsWidth, kDigitsHeight,
                                     LV_COLOR_FORMAT_ARGB8888);
                lv_canvas_fill_bg(digits, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
            }
            label(btn_reverse, "%", 216, y + 25, 24, 22,
                  &lv_font_montserrat_18, kMainText);
            return buffer ? digits : nullptr;
        };
        m_limit_digits = make_percent_digits(16, "LIMIT");
        m_throttle_digits = make_percent_digits(77, "THROTTLE");
        button(514, 450, 251, 146, LV_SYMBOL_LEFT,     "좌회전",         CMD_LEFT,         0xFAF5FF);
        button(769, 450, 251, 146, LV_SYMBOL_RIGHT,    "우회전",         CMD_RIGHT,        0xFAF5FF);

        /* Centered directly above the four manual-drive cards. */
        m_estop_popup = box(scr, 259, 382, 506, 64, 0xFEE2E2, kMainRed, 10);
        lv_obj_set_style_border_width(m_estop_popup, 3, 0);
        lv_obj_clear_flag(m_estop_popup, LV_OBJ_FLAG_CLICKABLE);
        /* This overlay is hidden during normal operation. Keep its static
           heading as a normal LVGL label instead of another ARGB8888 canvas;
           an extra Hangul canvas pushed the software renderer into a
           continuous glyph-allocation loop during the first screen draw. */
        m_estop_source = label(m_estop_popup, "Emergency-STOP",
                               12, 14, 482, 36,
                               &lv_font_montserrat_24, kMainRed,
                               LV_TEXT_ALIGN_CENTER);
        lv_obj_add_flag(m_estop_popup, LV_OBJ_FLAG_HIDDEN);

        /* Sensor and control settings share the same light two-column layout. */
        if (m_lidar_person_marker) lv_obj_move_foreground(m_lidar_person_marker);
        s_settings_overlay = box(scr, 0, 0, 1024, 600, kMainBackground, kMainBackground);
        lv_obj_t *title_panel = box(s_settings_overlay, 8, 8, 408, 84,
                                    kSettingsSurface, kSettingsBorder, 10);
        lv_obj_set_style_radius(title_panel, 0, 0);
        lv_obj_set_style_border_width(title_panel, 2, 0);
        s_settings_title_canvas = lv_canvas_create(title_panel);
        lv_obj_set_style_image_recolor_opa(s_settings_title_canvas, LV_OPA_TRANSP,
                                            LV_PART_MAIN | LV_STATE_ANY);
        lv_obj_set_size(s_settings_title_canvas, 300, 40);
        lv_obj_center(s_settings_title_canvas);
        void *title_buf = heap_caps_calloc(300 * 40, 4, MALLOC_CAP_SPIRAM);
        if (title_buf) {
            lv_canvas_set_buffer(s_settings_title_canvas, title_buf, 300, 40,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(s_settings_title_canvas,
                              lv_color_hex(kSettingsSurface), LV_OPA_TRANSP);
        }
        auto setting_header_button = [&](int x, const char *text, int action,
                                         uint32_t color) {
            lv_obj_t *b = lv_obj_create(s_settings_overlay);
            lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_style_pad_all(b, 0, 0);
            lv_obj_set_pos(b, x + 6, 8); lv_obj_set_size(b, 188, 84);
            lv_obj_set_style_bg_color(b, lv_color_hex(color), 0);
            lv_obj_set_style_bg_color(
                b, lv_color_darken(lv_color_hex(color), LV_OPA_30),
                LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_color(
                b, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_width(
                b, 3, LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_width(b, 0, 0);
            lv_obj_set_style_radius(b, 0, 0);
            lv_obj_add_event_cb(b, settingControlEvent, LV_EVENT_CLICKED,
                                (void *)(intptr_t)action);
            lv_obj_t *cv = lv_canvas_create(b);
            lv_obj_set_style_image_recolor_opa(cv, LV_OPA_TRANSP,
                                                LV_PART_MAIN | LV_STATE_ANY);
            lv_obj_set_size(cv, 160, 40); lv_obj_center(cv);
            void *buf = heap_caps_calloc(160 * 40, 4, MALLOC_CAP_SPIRAM);
            if (buf) {
                lv_canvas_set_buffer(cv, buf, 160, 40, LV_COLOR_FORMAT_ARGB8888);
                lv_canvas_fill_bg(cv, lv_color_hex(color), LV_OPA_TRANSP);
                int width = ycb_hangul_measure(text, 2);
                ycb_hangul_draw(cv, (160 - width) / 2, 4,
                                lv_color_hex(0xFFFFFF), lv_color_hex(color),
                                text, 2, true);
            }
        };
        setting_header_button(424, "취소", 4, 0x334155);
        setting_header_button(624, "저장", 5, 0x166534);
        setting_header_button(824, "공장초기화", 6, 0x991B1B);
        constexpr int setting_name_width = 300;
        constexpr int setting_row_width = 504;
        constexpr int setting_row_height = 38;
        constexpr int setting_value_x = setting_name_width + 10;
        constexpr int setting_value_width = setting_row_width - setting_value_x - 2;
        lv_obj_t *settings_grid = box(s_settings_overlay, 6, 98,
            2 * setting_row_width + 4, 9 * setting_row_height + 4,
            kMainBackground, kSettingsBorder);
        lv_obj_set_style_border_width(settings_grid, 2, 0);
        lv_obj_clear_flag(settings_grid, LV_OBJ_FLAG_CLICKABLE);
        for (int i = 0; i < kVisibleSettingCount; ++i) {
            int col = i / 9;
            int row = i % 9;
            lv_obj_t *r = box(s_settings_overlay, 8 + col * setting_row_width,
                              100 + row * setting_row_height,
                              setting_row_width, setting_row_height,
                              i == 0 ? kSettingsSelected : kMainBackground,
                              i == 0 ? kSettingsSelectedBorder : kSettingsBorder);
            s_setting_rows[i] = r;
            lv_obj_add_flag(r, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_event_cb(r, settingControlEvent, LV_EVENT_CLICKED,
                                (void *)(intptr_t)(100 + i));
            lv_obj_t *cv = lv_canvas_create(r);
            s_setting_name_canvases[i] = cv;
            lv_obj_add_flag(cv, LV_OBJ_FLAG_EVENT_BUBBLE);
            lv_obj_set_style_image_recolor_opa(cv, LV_OPA_TRANSP,
                                                LV_PART_MAIN | LV_STATE_ANY);
            lv_obj_set_pos(cv, 8, 1); lv_obj_set_size(cv, setting_name_width, setting_row_height - 2);
            void *buf = heap_caps_calloc(setting_name_width * (setting_row_height - 2), 4, MALLOC_CAP_SPIRAM);
            if (buf) {
                lv_canvas_set_buffer(cv, buf, setting_name_width, setting_row_height - 2, LV_COLOR_FORMAT_ARGB8888);
                lv_canvas_fill_bg(cv, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
            }
            lv_obj_t *value_box = box(r, setting_value_x, 1, setting_value_width,
                                      setting_row_height - 2, kSettingsSurface, kSettingsBorder);
            lv_obj_set_style_border_side(value_box, LV_BORDER_SIDE_LEFT, 0);
            lv_obj_set_style_border_width(value_box, 2, 0);
            lv_obj_add_flag(value_box, LV_OBJ_FLAG_EVENT_BUBBLE);
            s_setting_values[i] = label(value_box, "0", 0, 0, setting_value_width - 4,
                LV_SIZE_CONTENT, &lv_font_montserrat_20, kMainText, LV_TEXT_ALIGN_RIGHT);
            lv_label_set_long_mode(s_setting_values[i], LV_LABEL_LONG_MODE_CLIP);
            lv_obj_align(s_setting_values[i], LV_ALIGN_RIGHT_MID, -2, 0);
            lv_obj_add_flag(s_setting_values[i], LV_OBJ_FLAG_EVENT_BUBBLE);
        }
        lv_obj_t *help_canvas = lv_canvas_create(s_settings_overlay);
        s_anchor_measure_button = lv_button_create(s_settings_overlay);
        lv_obj_set_pos(s_anchor_measure_button, 8, 446);
        lv_obj_set_size(s_anchor_measure_button, 222, 48);
        lv_obj_set_style_radius(s_anchor_measure_button, 0, 0);
        lv_obj_set_style_bg_color(s_anchor_measure_button, lv_color_hex(0x115E59), 0);
        lv_obj_set_style_bg_color(s_anchor_measure_button, lv_color_hex(0x134E4A),
                                  LV_PART_MAIN | LV_STATE_PRESSED);
        lv_obj_add_flag(s_anchor_measure_button, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_event_cb(s_anchor_measure_button, settingControlEvent,
                            LV_EVENT_CLICKED, (void *)(intptr_t)8);
        void *anchor_caption_buf = heap_caps_calloc(210 * 34, 4, MALLOC_CAP_SPIRAM);
        if (anchor_caption_buf) {
            lv_obj_t *caption = lv_canvas_create(s_anchor_measure_button);
            lv_obj_set_style_image_recolor_opa(caption, LV_OPA_TRANSP, LV_PART_MAIN);
            lv_canvas_set_buffer(caption, anchor_caption_buf, 210, 34,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(caption, lv_color_hex(0x000000), LV_OPA_TRANSP);
            const char *title = "앵커거리측정";
            ycb_hangul_draw(caption, (210 - ycb_hangul_measure(title, 2)) / 2, 1,
                            lv_color_hex(0xFFFFFF), lv_color_hex(kMainBackground),
                            title, 2, true);
            lv_obj_clear_flag(caption, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_center(caption);
        } else {
            lv_obj_t *caption = lv_label_create(s_anchor_measure_button);
            lv_label_set_text(caption, "Anchor Measurement");
            lv_obj_set_style_text_color(caption, lv_color_hex(0xFFFFFF), 0);
            lv_obj_center(caption);
        }
        s_settings_error = label(s_settings_overlay, "", 468, 448, 154, 44,
                                 &lv_font_montserrat_12, kMainAmber,
                                 LV_TEXT_ALIGN_LEFT);
        lv_label_set_long_mode(s_settings_error, LV_LABEL_LONG_WRAP);
        lv_obj_set_style_image_recolor_opa(help_canvas, LV_OPA_TRANSP,
                                            LV_PART_MAIN | LV_STATE_ANY);
        constexpr int help_canvas_width = 390;
        lv_obj_set_pos(help_canvas, 626, 463);
        lv_obj_set_size(help_canvas, help_canvas_width, 24);
        void *help_buf = heap_caps_calloc(help_canvas_width * 24, 4, MALLOC_CAP_SPIRAM);
        if (help_buf) {
            lv_canvas_set_buffer(help_canvas, help_buf, help_canvas_width, 24,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(help_canvas, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
            const char *help_text = "항목을 직접 터치하고  - / + 로 값을 조정하세요";
            int help_width = ycb_hangul_measure(help_text, 1);
            ycb_hangul_draw(help_canvas, help_canvas_width - help_width, 4,
                            lv_color_hex(kMainMuted), lv_color_hex(kMainBackground),
                            help_text, 1, true);
        }
        static const char *control_text[2] = { "-", "+" };
        static const uint32_t control_color[2] = { 0x5B21B6, 0x075985 };
        for (int i = 0; i < 2; ++i) {
            lv_obj_t *b = lv_obj_create(s_settings_overlay);
            lv_obj_add_flag(b, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_clear_flag(b, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_style_pad_all(b, 0, 0);
            lv_obj_set_pos(b, i * 512, 500); lv_obj_set_size(b, 512, 100);
            lv_obj_set_style_bg_color(b, lv_color_hex(control_color[i]), 0);
            lv_obj_set_style_bg_color(
                b, lv_color_darken(lv_color_hex(control_color[i]), LV_OPA_30),
                LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_color(b, lv_color_hex(kSettingsBorder), 0);
            lv_obj_set_style_border_color(
                b, lv_color_hex(0xFFFFFF), LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_border_width(b, 1, 0);
            lv_obj_set_style_border_width(
                b, 4, LV_PART_MAIN | LV_STATE_PRESSED);
            lv_obj_set_style_radius(b, 0, 0);
            lv_obj_add_event_cb(b, settingControlEvent, LV_EVENT_CLICKED,
                                (void *)(intptr_t)(i + 2));
            lv_obj_add_event_cb(b, settingControlEvent, LV_EVENT_LONG_PRESSED_REPEAT,
                                (void *)(intptr_t)(i + 2));
            lv_obj_t *bl = lv_label_create(b);
            lv_label_set_text(bl, control_text[i]);
            lv_obj_set_style_text_font(bl, &lv_font_montserrat_48, 0);
            lv_obj_set_style_text_color(bl, lv_color_hex(0xFFFFFF), 0);
            lv_obj_center(bl);
        }
        s_settings_saved_popup = box(s_settings_overlay, 312, 230, 400, 140,
                                     kMainBackground, kMainBlue, 10);
        lv_obj_set_style_border_width(s_settings_saved_popup, 3, 0);
        lv_obj_set_style_shadow_width(s_settings_saved_popup, 24, 0);
        lv_obj_set_style_shadow_color(s_settings_saved_popup,
                                      lv_color_hex(0x000000), 0);
        lv_obj_t *saved_canvas = lv_canvas_create(s_settings_saved_popup);
        lv_obj_set_style_image_recolor_opa(saved_canvas, LV_OPA_TRANSP,
                                            LV_PART_MAIN | LV_STATE_ANY);
        lv_obj_set_size(saved_canvas, 340, 48);
        lv_obj_center(saved_canvas);
        void *saved_buf = heap_caps_calloc(340 * 48, 4, MALLOC_CAP_SPIRAM);
        if (saved_buf) {
            lv_canvas_set_buffer(saved_canvas, saved_buf, 340, 48,
                                 LV_COLOR_FORMAT_ARGB8888);
            lv_canvas_fill_bg(saved_canvas, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
            int width = ycb_hangul_measure("저장하였습니다", 2);
            ycb_hangul_draw(saved_canvas, (340 - width) / 2, 8,
                            lv_color_hex(kMainText), lv_color_hex(kMainBackground),
                            "저장하였습니다", 2, true);
        }
        lv_obj_add_flag(s_settings_saved_popup, LV_OBJ_FLAG_HIDDEN);
        refresh_setting_ui();
        createAnchorDialog();
        lv_obj_add_flag(s_settings_overlay, LV_OBJ_FLAG_HIDDEN);
        s_touch_controls_blocked.store(false);

        /* Compatibility objects used by update(); hidden in this layout. */
        m_led_l = lv_led_create(scr); lv_obj_add_flag(m_led_l, LV_OBJ_FLAG_HIDDEN);
        m_led_r = lv_led_create(scr); lv_obj_add_flag(m_led_r, LV_OBJ_FLAG_HIDDEN);
        m_badge = lv_label_create(scr); lv_obj_add_flag(m_badge, LV_OBJ_FLAG_HIDDEN);
        m_log = lv_label_create(scr); lv_obj_add_flag(m_log, LV_OBJ_FLAG_HIDDEN);
        m_arrow = lv_label_create(scr); lv_obj_add_flag(m_arrow, LV_OBJ_FLAG_HIDDEN);
        m_dir_txt = lv_label_create(scr); lv_obj_add_flag(m_dir_txt, LV_OBJ_FLAG_HIDDEN);
        m_arc_l = make_arc(scr, 0); lv_obj_add_flag(m_arc_l, LV_OBJ_FLAG_HIDDEN);
        m_arc_r = make_arc(scr, 0); lv_obj_add_flag(m_arc_r, LV_OBJ_FLAG_HIDDEN);
        Buzzer::instance().initialize();
        Buzzer::instance().attachToTree(scr);
    }
    return;

    /* ── 스크린 배경 (다크 네이비) ──────────────────────── */
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x0D1117), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* ══════════════════════════════════════════════════════
     *  헤더 바  (y=0, h=54)
     * ══════════════════════════════════════════════════════ */
    lv_obj_t *hdr = lv_obj_create(scr);
    lv_obj_set_pos(hdr, 0, 0);
    lv_obj_set_size(hdr, DISP_W, 54);
    lv_obj_set_style_bg_color(hdr, lv_color_hex(0x161B22), LV_PART_MAIN);
    lv_obj_set_style_border_width(hdr, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(hdr, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_hor(hdr, 16, LV_PART_MAIN);
    lv_obj_clear_flag(hdr, LV_OBJ_FLAG_SCROLLABLE);

    /* 상단 안전 노랑 강조선 */
    lv_obj_t *hline = lv_obj_create(hdr);
    lv_obj_set_pos(hline, 0, 0);
    lv_obj_set_size(hline, DISP_W, 3);
    lv_obj_set_style_bg_color(hline, lv_color_hex(0xFFD700), LV_PART_MAIN);
    lv_obj_set_style_border_width(hline, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(hline, 0, LV_PART_MAIN);

    /* 타이틀 */
    lv_obj_t *title = lv_label_create(hdr);
    lv_label_set_text(title, LV_SYMBOL_SHUFFLE "  AUTO SWEEPER  v1.0");
    lv_obj_set_style_text_color(title, lv_color_hex(0xFFD700), LV_PART_MAIN);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_align(title, LV_ALIGN_LEFT_MID, 0, 2);

    /* UWB 라벨 */
    lv_obj_t *uwb_lbl = lv_label_create(hdr);
    lv_label_set_text(uwb_lbl, "UWB");
    lv_obj_set_style_text_color(uwb_lbl, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(uwb_lbl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(uwb_lbl, LV_ALIGN_CENTER, -44, 0);

    /* UWB LED — L */
    m_led_l = lv_led_create(hdr);
    lv_obj_set_size(m_led_l, 14, 14);
    lv_obj_align(m_led_l, LV_ALIGN_CENTER, -12, 0);
    lv_led_set_color(m_led_l, lv_color_hex(0x2EA043));
    lv_led_off(m_led_l);

    lv_obj_t *ll = lv_label_create(hdr);
    lv_label_set_text(ll, "L");
    lv_obj_set_style_text_color(ll, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(ll, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(ll, LV_ALIGN_CENTER, 2, 0);

    /* UWB LED — R */
    m_led_r = lv_led_create(hdr);
    lv_obj_set_size(m_led_r, 14, 14);
    lv_obj_align(m_led_r, LV_ALIGN_CENTER, 22, 0);
    lv_led_set_color(m_led_r, lv_color_hex(0x2EA043));
    lv_led_off(m_led_r);

    lv_obj_t *rl = lv_label_create(hdr);
    lv_label_set_text(rl, "R");
    lv_obj_set_style_text_color(rl, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(rl, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(rl, LV_ALIGN_CENTER, 36, 0);

    /* 상태 배지 */
    m_badge = lv_label_create(hdr);
    lv_label_set_text(m_badge, "[  IDLE  ]");
    lv_obj_set_style_text_color(m_badge, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_badge, &lv_font_montserrat_18, LV_PART_MAIN);
    lv_obj_align(m_badge, LV_ALIGN_RIGHT_MID, 0, 2);

    /* ══════════════════════════════════════════════════════
     *  패널 공통 치수
     *  x : [8] pL(268) [8] pC(450) [8] pR(274) [8]  = 1024
     *  y : 62 ~ 528  (h=466)
     * ══════════════════════════════════════════════════════ */
    const lv_coord_t PY = 62, PH = 466;

    /* ── 패널 공통 스타일 적용 람다 (C++11 inline helper) ── */
    auto make_panel = [&](lv_coord_t x, lv_coord_t w, const char *title_text) -> lv_obj_t * {
        lv_obj_t *p = lv_obj_create(scr);
        lv_obj_set_pos(p, x, PY);
        lv_obj_set_size(p, w, PH);
        lv_obj_set_style_bg_color(p, lv_color_hex(0x161B22), LV_PART_MAIN);
        lv_obj_set_style_border_color(p, lv_color_hex(0x30363D), LV_PART_MAIN);
        lv_obj_set_style_border_width(p, 1, LV_PART_MAIN);
        lv_obj_set_style_radius(p, 8, LV_PART_MAIN);
        lv_obj_set_style_pad_all(p, 0, LV_PART_MAIN);
        lv_obj_clear_flag(p, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *t = lv_label_create(p);
        lv_label_set_text(t, title_text);
        lv_obj_set_style_text_color(t, lv_color_hex(0x8B949E), LV_PART_MAIN);
        lv_obj_set_style_text_font(t, &lv_font_montserrat_12, LV_PART_MAIN);
        lv_obj_align(t, LV_ALIGN_TOP_MID, 0, 10);
        return p;
    };

    /* ══════════════════════════════════════════════════════
     *  좌측 패널 — UWB SENSOR  (x=8, w=268)
     * ══════════════════════════════════════════════════════ */
    lv_obj_t *pL = make_panel(8, 268, "UWB SENSOR");

    m_arc_l = make_arc(pL, 28);
    m_val_dl = lv_label_create(pL);
    lv_label_set_text(m_val_dl, "A0: --- cm");
    lv_obj_set_style_text_color(m_val_dl, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_val_dl, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_align(m_val_dl, LV_ALIGN_TOP_MID, 0, 176);

    lv_obj_t *l_tag = lv_label_create(pL);
    lv_label_set_text(l_tag, "LEFT");
    lv_obj_set_style_text_color(l_tag, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(l_tag, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(l_tag, LV_ALIGN_TOP_MID, 0, 200);

    lv_obj_t *div_l = lv_obj_create(pL);
    lv_obj_set_pos(div_l, 16, 225); lv_obj_set_size(div_l, 236, 1);
    lv_obj_set_style_bg_color(div_l, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_border_width(div_l, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(div_l, 0, LV_PART_MAIN);

    m_arc_r = make_arc(pL, 236);
    m_val_dr = lv_label_create(pL);
    lv_label_set_text(m_val_dr, "A1: --- cm");
    lv_obj_set_style_text_color(m_val_dr, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_val_dr, &lv_font_montserrat_20, LV_PART_MAIN);
    lv_obj_align(m_val_dr, LV_ALIGN_TOP_MID, 0, 384);

    lv_obj_t *r_tag = lv_label_create(pL);
    lv_label_set_text(r_tag, "RIGHT");
    lv_obj_set_style_text_color(r_tag, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(r_tag, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(r_tag, LV_ALIGN_TOP_MID, 0, 408);

    /* ══════════════════════════════════════════════════════
     *  중앙 패널 — HEADING  (x=284, w=450)
     * ══════════════════════════════════════════════════════ */
    lv_obj_t *pC = make_panel(284, 450, "HEADING");

    m_arrow = lv_label_create(pC);
    lv_label_set_text(m_arrow, LV_SYMBOL_PAUSE);
    lv_obj_set_style_text_color(m_arrow, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_arrow, &lv_font_montserrat_48, LV_PART_MAIN);
    lv_obj_align(m_arrow, LV_ALIGN_CENTER, 0, -70);

    m_dir_txt = lv_label_create(pC);
    lv_label_set_text(m_dir_txt, "IDLE");
    lv_obj_set_style_text_color(m_dir_txt, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_dir_txt, &lv_font_montserrat_24, LV_PART_MAIN);
    lv_obj_align(m_dir_txt, LV_ALIGN_CENTER, 0, -18);

    lv_obj_t *div_c = lv_obj_create(pC);
    lv_obj_set_pos(div_c, 20, 270); lv_obj_set_size(div_c, 410, 1);
    lv_obj_set_style_bg_color(div_c, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_border_width(div_c, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(div_c, 0, LV_PART_MAIN);

    lv_obj_t *avg_t = lv_label_create(pC);
    lv_label_set_text(avg_t, "AVG DIST");
    lv_obj_set_style_text_color(avg_t, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(avg_t, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(avg_t, LV_ALIGN_TOP_LEFT, 36, 286);

    m_avg_val = lv_label_create(pC);
    lv_label_set_text(m_avg_val, "--- cm");
    lv_obj_set_style_text_color(m_avg_val, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_avg_val, &lv_font_montserrat_32, LV_PART_MAIN);
    lv_obj_align(m_avg_val, LV_ALIGN_TOP_LEFT, 36, 308);

    lv_obj_t *diff_t = lv_label_create(pC);
    lv_label_set_text(diff_t, "DIFF (R-L)");
    lv_obj_set_style_text_color(diff_t, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(diff_t, &lv_font_montserrat_14, LV_PART_MAIN);
    lv_obj_align(diff_t, LV_ALIGN_TOP_RIGHT, -36, 286);

    m_diff_val = lv_label_create(pC);
    lv_label_set_text(m_diff_val, "0 cm");
    lv_obj_set_style_text_color(m_diff_val, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_diff_val, &lv_font_montserrat_32, LV_PART_MAIN);
    lv_obj_align(m_diff_val, LV_ALIGN_TOP_RIGHT, -36, 308);

    /* ══════════════════════════════════════════════════════
     *  우측 패널 — MOTOR OUTPUT  (x=742, w=274)
     * ══════════════════════════════════════════════════════ */
    lv_obj_t *pR = make_panel(742, 274, "MOTOR OUTPUT");

    /* 좌측 모터 */
    lv_obj_t *lm = lv_label_create(pR);
    lv_label_set_text(lm, "L");
    lv_obj_set_style_text_color(lm, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(lm, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(lm, LV_ALIGN_TOP_LEFT, 14, 46);

    lv_obj_t *legacy_bar_l = lv_bar_create(pR);
    lv_obj_set_size(legacy_bar_l, 196, 22);
    lv_obj_align(legacy_bar_l, LV_ALIGN_TOP_MID, 0, 48);
    lv_bar_set_range(legacy_bar_l, 0, 1000);
    lv_bar_set_value(legacy_bar_l, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(legacy_bar_l, lv_color_hex(0x21262D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(legacy_bar_l, lv_color_hex(0x2EA043), LV_PART_INDICATOR);
    lv_obj_set_style_radius(legacy_bar_l, 4, LV_PART_MAIN);
    lv_obj_set_style_radius(legacy_bar_l, 4, LV_PART_INDICATOR);

    lv_obj_t *legacy_spd_l = lv_label_create(pR);
    lv_label_set_text(legacy_spd_l, "0");
    lv_obj_set_style_text_color(legacy_spd_l, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(legacy_spd_l, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_align(legacy_spd_l, LV_ALIGN_TOP_MID, 0, 78);

    /* 우측 모터 */
    lv_obj_t *rm = lv_label_create(pR);
    lv_label_set_text(rm, "R");
    lv_obj_set_style_text_color(rm, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(rm, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(rm, LV_ALIGN_TOP_LEFT, 14, 148);

    lv_obj_t *legacy_bar_r = lv_bar_create(pR);
    lv_obj_set_size(legacy_bar_r, 196, 22);
    lv_obj_align(legacy_bar_r, LV_ALIGN_TOP_MID, 0, 150);
    lv_bar_set_range(legacy_bar_r, 0, 1000);
    lv_bar_set_value(legacy_bar_r, 0, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(legacy_bar_r, lv_color_hex(0x21262D), LV_PART_MAIN);
    lv_obj_set_style_bg_color(legacy_bar_r, lv_color_hex(0x2EA043), LV_PART_INDICATOR);
    lv_obj_set_style_radius(legacy_bar_r, 4, LV_PART_MAIN);
    lv_obj_set_style_radius(legacy_bar_r, 4, LV_PART_INDICATOR);

    lv_obj_t *legacy_spd_r = lv_label_create(pR);
    lv_label_set_text(legacy_spd_r, "0");
    lv_obj_set_style_text_color(legacy_spd_r, lv_color_hex(0xC9D1D9), LV_PART_MAIN);
    lv_obj_set_style_text_font(legacy_spd_r, &lv_font_montserrat_28, LV_PART_MAIN);
    lv_obj_align(legacy_spd_r, LV_ALIGN_TOP_MID, 0, 180);

    /* CAN 상태 */
    lv_obj_t *div_r = lv_obj_create(pR);
    lv_obj_set_pos(div_r, 14, 228); lv_obj_set_size(div_r, 246, 1);
    lv_obj_set_style_bg_color(div_r, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_border_width(div_r, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(div_r, 0, LV_PART_MAIN);

    lv_obj_t *can_t = lv_label_create(pR);
    lv_label_set_text(can_t, "CAN BUS");
    lv_obj_set_style_text_color(can_t, lv_color_hex(0x8B949E), LV_PART_MAIN);
    lv_obj_set_style_text_font(can_t, &lv_font_montserrat_12, LV_PART_MAIN);
    lv_obj_align(can_t, LV_ALIGN_TOP_MID, 0, 240);

    lv_obj_t *can_v = lv_label_create(pR);
    lv_label_set_text(can_v, can_ok ? "500 kbps  OK" : "INIT FAILED");
    lv_obj_set_style_text_color(can_v,
        can_ok ? lv_color_hex(0x2EA043) : lv_color_hex(0xDA3633), LV_PART_MAIN);
    lv_obj_set_style_text_font(can_v, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(can_v, LV_ALIGN_TOP_MID, 0, 260);

    /* HMI drive controls. E-STOP spans the full panel width. */
    auto make_button = [&](lv_coord_t x, lv_coord_t y, lv_coord_t w,
                           const char *text, control_cmd_t cmd,
                           uint32_t color) {
        lv_obj_t *btn = lv_obj_create(pR);
        register_touch_button(btn, cmd);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_clear_flag(btn, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_style_pad_all(btn, 0, 0);
        lv_obj_set_pos(btn, x, y);
        lv_obj_set_size(btn, w, 34);
        lv_obj_set_style_bg_color(btn, lv_color_hex(color), LV_PART_MAIN);
        lv_obj_set_style_radius(btn, 6, LV_PART_MAIN);
        lv_obj_add_event_cb(btn, buttonEvent,
                            cmd == CMD_SETTINGS ? LV_EVENT_LONG_PRESSED : LV_EVENT_CLICKED,
                            (void *)(uintptr_t)cmd);

        lv_obj_t *lbl = lv_label_create(btn);
        lv_label_set_text(lbl, text);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_12, LV_PART_MAIN);
        lv_obj_center(lbl);
    };

    make_button(14, 288, 246, "EMERGENCY STOP", CMD_ESTOP,       0xB62324);
    make_button(14, 328, 118, "FOLLOW START",  CMD_FOLLOW_START, 0x238636);
    make_button(142,328, 118, "STOP",          CMD_STOP,         0x9E6A03);
    make_button(14, 368, 118, LV_SYMBOL_UP "  FWD",  CMD_FORWARD, 0x1F6FEB);
    make_button(142,368, 118, LV_SYMBOL_DOWN "  REV", CMD_REVERSE, 0x1F6FEB);
    make_button(14, 408, 118, LV_SYMBOL_LEFT "  LEFT", CMD_LEFT,  0x6E40C9);
    make_button(142,408, 118, "RIGHT  " LV_SYMBOL_RIGHT, CMD_RIGHT, 0x6E40C9);

    /* ══════════════════════════════════════════════════════
     *  하단 로그 바  (y=536, h=64)
     * ══════════════════════════════════════════════════════ */
    lv_obj_t *btm = lv_obj_create(scr);
    lv_obj_set_pos(btm, 0, 536);
    lv_obj_set_size(btm, DISP_W, 64);
    lv_obj_set_style_bg_color(btm, lv_color_hex(0x161B22), LV_PART_MAIN);
    lv_obj_set_style_radius(btm, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(btm, 0, LV_PART_MAIN);
    lv_obj_set_style_border_color(btm, lv_color_hex(0x30363D), LV_PART_MAIN);
    lv_obj_set_style_border_side(btm, LV_BORDER_SIDE_TOP, LV_PART_MAIN);
    lv_obj_set_style_border_width(btm, 1, LV_PART_MAIN);
    lv_obj_clear_flag(btm, LV_OBJ_FLAG_SCROLLABLE);

    m_log = lv_label_create(btm);
    lv_label_set_text(m_log, LV_SYMBOL_WIFI "  Waiting for UWB data...");
    lv_obj_set_style_text_color(m_log, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    lv_obj_set_style_text_font(m_log, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_align(m_log, LV_ALIGN_LEFT_MID, 16, 0);
}

/* ═══════════════════════════════════════════════════════════
 *  SweeperUI::update()
 * ═══════════════════════════════════════════════════════════ */
void SweeperUI::updateCameraFps(unsigned fps)
{
    if (m_camera_fps) lv_label_set_text_fmt(m_camera_fps, "%u FPS", fps);
}

bool SweeperUI::prepareCameraFrame(const uint16_t *rgb565, uint32_t width,
                                   uint32_t height, const PersonBox *boxes,
                                   size_t count)
{
    if (!cameraEnabled() || !rgb565 || !width || !height || !m_camera_preview ||
        !m_camera_preview_buffers[0] || !m_camera_preview_buffers[1]) return false;

    m_camera_preview_pending = 1u - m_camera_preview_front;
    uint16_t *destination_buffer = m_camera_preview_buffers[m_camera_preview_pending];

    /* Nearest-neighbour downscale is intentional: it is deterministic and
       keeps the camera task light while LiDAR/UWB overlays remain crisp. */
    uint32_t source_x[kCameraPreviewWidth];
    for (uint32_t x = 0; x < kCameraPreviewWidth; ++x)
        source_x[x] = x * width / kCameraPreviewWidth;
    for (uint32_t y = 0; y < kCameraPreviewHeight; ++y) {
        const uint32_t source_y = y * height / kCameraPreviewHeight;
        const uint16_t *source = rgb565 + source_y * width;
        uint16_t *destination = destination_buffer + y * kCameraPreviewWidth;
        for (uint32_t x = 0; x < kCameraPreviewWidth; ++x)
            destination[x] = source[source_x[x]];
    }
    auto draw_marker = [&](int center_x, int center_y) {
        constexpr uint16_t green = 0x07e0;
        constexpr uint16_t outline = 0x0000;
        constexpr int radius = 8;
        constexpr int inner_radius = radius - 2;
        for (int dy = -radius; dy <= radius; ++dy) {
            const int y = center_y + dy;
            if (y < 0 || y >= kCameraPreviewHeight) continue;
            for (int dx = -radius; dx <= radius; ++dx) {
                const int x = center_x + dx;
                const int distance_sq = dx * dx + dy * dy;
                if (x >= 0 && x < kCameraPreviewWidth && distance_sq <= radius * radius) {
                    destination_buffer[y * kCameraPreviewWidth + x] =
                        distance_sq <= inner_radius * inner_radius ? green : outline;
                }
            }
        }
    };
    for (size_t i = 0; i < count; ++i) {
        const auto &box = boxes[i];
        const int x1 = std::clamp(box.x1, 0, int(width) - 1) * kCameraPreviewWidth / int(width);
        const int x2 = std::clamp(box.x2, 0, int(width) - 1) * kCameraPreviewWidth / int(width);
        const int y1 = std::clamp(box.y1, 0, int(height) - 1) * kCameraPreviewHeight / int(height);
        const int y2 = std::clamp(box.y2, 0, int(height) - 1) * kCameraPreviewHeight / int(height);
        if (x2 > x1 && y2 > y1) draw_marker((x1 + x2) / 2, (y1 + y2) / 2);
    }
    return true;
}

void SweeperUI::commitCameraFrame()
{
    if (!m_camera_preview || !m_camera_preview_buffers[m_camera_preview_pending]) return;
    m_camera_preview_front = m_camera_preview_pending;
    lv_canvas_set_buffer(m_camera_preview, m_camera_preview_buffers[m_camera_preview_front],
                         kCameraPreviewWidth, kCameraPreviewHeight,
                         LV_COLOR_FORMAT_RGB565);
    lv_obj_clear_flag(m_camera_preview, LV_OBJ_FLAG_HIDDEN);
    lv_obj_invalidate(m_camera_preview);
}

void SweeperUI::updateLiftVisual(uint8_t lift_bits)
{
    if (m_lift_visual == lift_bits) return;
    for (unsigned i = 0; i < 2; ++i) {
        if (!m_lift_buttons[i]) continue;
        if (lift_bits == LiftControl::encode(1u << i))
            lv_obj_add_state(m_lift_buttons[i], LV_STATE_PRESSED);
        else
            lv_obj_remove_state(m_lift_buttons[i], LV_STATE_PRESSED);
    }
    m_lift_visual = lift_bits;
}

void SweeperUI::update(const robot_t &d)
{
    setLatestRobotSnapshot(d);
    if (m_camera_preview && !cameraEnabled())
        lv_obj_add_flag(m_camera_preview, LV_OBJ_FLAG_HIDDEN);
    const unsigned remote_keys =
        d.remote_age_ms <= 300 ? d.remote_keys & 0x0Fu : 0u;
    if (remote_keys != s_remote_direction_keys) {
        s_remote_direction_keys = remote_keys;
        update_direction_button_colors();
    }
    if (OtaUpdate::settingsVisible()) return;

    // CAN reports the driver's relay command, not physical brake feedback.
    const int brake_state = (!d.can_rx_ok || d.can_rx_age_ms > 500) ? 0 :
                            (d.can_brake_applied ? 1 : 2);
    const bool brake_visual_changed = m_brake_visual_state != brake_state;
    {
        const uint8_t fnr_bits = d.pca_input_bits & 0x03;
        const int8_t fnr_dir = fnr_bits == 0x01 ? 1 : fnr_bits == 0x02 ? 2 : 0; // 0=N,1=F,2=R
        const bool braked = brake_state == 1;
        // E-stop (latched until reboot) wins over brake and FNR.
        const bool estop_shown = d.pca_emergency || d.gpio_emergency ||
                                 d.can_emergency || d.state == S_ESTOP;
        const int8_t fnr_visual = estop_shown ? 6 :
                                  (int8_t)(fnr_dir + (braked ? 3 : 0));
        if (m_btn_fnr && m_lbl_fnr && m_fnr_visual != fnr_visual) {
            // Brake applied overrides with a dark red tile; otherwise
            // Forward=green, Reverse=red, Neutral=gray.
            const bool white = braked || estop_shown;
            lv_obj_set_style_bg_color(m_btn_fnr, lv_color_hex(
                estop_shown ? kMainRed :
                braked ? 0x7F1D1D :
                fnr_dir == 1 ? kFollowActiveBackground :
                fnr_dir == 2 ? kFollowStoppedBackground : 0xE2E8F0), LV_PART_MAIN);
            lv_obj_set_style_border_color(m_btn_fnr, lv_color_hex(
                estop_shown ? 0x7F1D1D :
                braked ? 0x450A0A :
                fnr_dir == 1 ? kMainGreen : fnr_dir == 2 ? kMainRed : kMainMuted), LV_PART_MAIN);
            const uint32_t fg = white ? 0xFFFFFF : kMainText;
            draw_button_korean(m_lbl_fnr,
                estop_shown ? "비상정지" :
                fnr_dir == 1 ? "전진" : fnr_dir == 2 ? "후진" : "중립", fg);
            if (m_icon_fnr) {
                lv_label_set_text(m_icon_fnr,
                    estop_shown ? LV_SYMBOL_WARNING :
                    fnr_dir == 1 ? LV_SYMBOL_UP : fnr_dir == 2 ? LV_SYMBOL_DOWN : LV_SYMBOL_STOP);
                lv_obj_set_style_text_color(m_icon_fnr, lv_color_hex(fg), 0);
            }
            m_fnr_visual = fnr_visual;
        }
        if (m_brake_status && (brake_visual_changed || m_brake_label_white != (braked || estop_shown))) {
            m_brake_label_white = braked || estop_shown;
            lv_label_set_text(m_brake_status, brake_state == 1 ? "BRAKE APPLIED" :
                             brake_state == 2 ? "BRAKE RELEASED" : "BRAKE UNKNOWN");
            lv_obj_set_style_text_color(m_brake_status, lv_color_hex(
                m_brake_label_white ? 0xFFFFFF : brake_state == 2 ? kMainGreen : kMainRed), 0);
        }
    }

    char measurement_message[sizeof(s_anchor_message)];
    portENTER_CRITICAL(&s_anchor_lock);
    const bool measurement_dirty = s_anchor_dirty;
    memcpy(measurement_message, s_anchor_message, sizeof(measurement_message));
    s_anchor_dirty = false;
    portEXIT_CRITICAL(&s_anchor_lock);
    if (s_anchor_dialog && lv_obj_is_visible(s_anchor_dialog)) {
        if (measurement_dirty && s_anchor_status) {
            drawAnchorStatus(measurement_message);
        }
        return;
    }
    lv_color_t sc = stateColor(d.state);

    const int follow_mode = (int)lroundf(settingValue(21));

    if (brake_visual_changed) m_brake_visual_state = brake_state;

    const int charge_alarm_decivolts = (int)lroundf(settingValue(8) * 10.0f);
    const bool low_voltage = d.can_rx_ok &&
                             d.can_voltage_decivolts <= charge_alarm_decivolts;
    const bool validity_changed = !m_battery_visual_initialized ||
                                  m_battery_visual_valid != d.can_rx_ok;
    const bool voltage_changed = validity_changed ||
        (d.can_rx_ok && m_battery_visual_voltage != d.can_voltage_decivolts);
    if (m_battery_voltage && m_battery_percent && m_battery_bar) {
        if (m_battery_card && m_battery_visual_low_voltage != low_voltage) {
            lv_obj_set_style_bg_color(m_battery_card,
                lv_color_hex(low_voltage ? kFollowStoppedBackground : kMainBackground), 0);
            lv_obj_set_style_border_color(m_battery_card,
                lv_color_hex(low_voltage ? kMainRed : 0x64748B), 0);
        }
        if (validity_changed) {
            const auto color = lv_color_hex(d.can_rx_ok ? kMainText : kMainRed);
            lv_obj_set_style_text_color(m_battery_voltage, color, 0);
            lv_obj_set_style_text_color(m_battery_percent, color, 0);
        }
        if (voltage_changed && d.can_rx_ok) {
            /* The current CAN status has no BMS SOC field. Estimate SOC from
               the 24 V pack voltage: 21.0 V = 0%, 27.3 V = 100%. */
            constexpr int kBatteryEmptyDecivolts = 210;
            constexpr int kBatteryFullDecivolts = 273;
            const int soc = std::clamp(
                ((int)d.can_voltage_decivolts - kBatteryEmptyDecivolts) * 100 /
                    (kBatteryFullDecivolts - kBatteryEmptyDecivolts),
                0, 100);
            lv_label_set_text_fmt(m_battery_voltage, "%d.%d",
                                  d.can_voltage_decivolts / 10,
                                  d.can_voltage_decivolts % 10);
            if (validity_changed || m_battery_visual_soc != soc) {
                lv_label_set_text_fmt(m_battery_percent, "%d", soc);
                lv_bar_set_value(m_battery_bar, soc, LV_ANIM_OFF);
                m_battery_visual_soc = (uint8_t)soc;
            }
        } else if (validity_changed) {
            lv_label_set_text(m_battery_voltage, "--.-");
            lv_label_set_text(m_battery_percent, "--");
            lv_bar_set_value(m_battery_bar, 0, LV_ANIM_OFF);
        }
        m_battery_visual_initialized = true;
        m_battery_visual_valid = d.can_rx_ok;
        m_battery_visual_low_voltage = low_voltage;
        m_battery_visual_voltage = d.can_voltage_decivolts;
    }

    /* UWB LED */
    (d.mask & 0x01) ? lv_led_on(m_led_l) : lv_led_off(m_led_l);
    (d.mask & 0x02) ? lv_led_on(m_led_r) : lv_led_off(m_led_r);

    /* 상태 배지 */
    lv_label_set_text_fmt(m_badge, "[ %s ]", stateText(d.state));
    lv_obj_set_style_text_color(m_badge, sc, LV_PART_MAIN);

    /* LEFT arc */
    {
        int v = d.dL > 300 ? 300 : d.dL;
        lv_arc_set_value(m_arc_l, v);
        lv_color_t c = d.dL <= kStopDist   ? lv_color_hex(0xDA3633) :
                        d.dL <= kFollowDist  ? lv_color_hex(0xE3B341) :
                                               lv_color_hex(0x2EA043);
        lv_obj_set_style_arc_color(m_arc_l, c, LV_PART_INDICATOR);
        lv_label_set_text_fmt(m_val_dl, "A0: %d cm", d.dL);
        lv_obj_set_style_text_color(m_val_dl, lv_color_hex(
            (d.mask & 1) && d.remote_age_ms <= 300 ? kMainText : kMainAmber), 0);
    }

    /* RIGHT arc */
    {
        int v = d.dR > 300 ? 300 : d.dR;
        lv_arc_set_value(m_arc_r, v);
        lv_color_t c = d.dR <= kStopDist   ? lv_color_hex(0xDA3633) :
                        d.dR <= kFollowDist  ? lv_color_hex(0xE3B341) :
                                               lv_color_hex(0x2EA043);
        lv_obj_set_style_arc_color(m_arc_r, c, LV_PART_INDICATOR);
        lv_label_set_text_fmt(m_val_dr, "A1: %d cm", d.dR);
        lv_obj_set_style_text_color(m_val_dr, lv_color_hex(
            (d.mask & 2) && d.remote_age_ms <= 300 ? kMainText : kMainAmber), 0);
    }

    // Plot the tag on the front semicircle in vehicle-relative view.
    const auto installation = anchorInstallation();
    const auto a2 = UwbGeometry::frontAnchor(installation);
    const bool pair_pose = d.uwb_two_anchor_mode || d.tag_packet_version == 0;
    const int64_t pose_now_us = esp_timer_get_time();
    const bool tag_fresh = d.uwb_pose_valid && d.remote_age_ms <= 300 &&
        (!d.uwb_two_anchor_mode ||
         (d.uwb_pair_sample_us > 0 && pose_now_us - d.uwb_pair_sample_us <= 300000));
    const bool show_tag = tag_fresh && (pair_pose || (installation.configured && a2.valid));
    float tag_left_cm = 0.0f;
    float tag_front_cm = 0.0f;
    float tag_display_angle_deg = 0.0f;
    if (show_tag && pair_pose) {
        const float angle = d.uwb_angle_deg * 0.01745329252f;
        const float lateral_cm = d.uwb_distance_cm * sinf(angle);
        tag_left_cm = d.uwb_two_anchor_mode ? lateral_cm : -lateral_cm;
        tag_front_cm = fabsf(d.uwb_distance_cm * cosf(angle));
    } else if (show_tag) {
        const auto offset = UwbGeometry::lidarTagOffset(installation, a2,
            d.uwb_distance_cm, d.uwb_angle_deg, !d.uwb_pose_estimated);
        tag_left_cm = offset.left_cm;
        tag_front_cm = fabsf(offset.forward_cm);
    }
    if (show_tag) {
        tag_display_angle_deg = atan2f(tag_left_cm, tag_front_cm) * 57.2957795f;
    }
    int diff = d.dR - d.dL;
    float center_dist = d.target_distance_cm;
    const bool target_uses_uwb = follow_mode != 0 && !d.lidar_bridge_active;
    float angle_deg = target_uses_uwb && show_tag ? tag_display_angle_deg
                                                 : -d.target_angle_deg;
    int avg = (int)lroundf(center_dist);
    const bool pose_available = d.target_pose_valid &&
        (d.mask & 3) == 3 && d.remote_age_ms <= 300;
    const bool pose_fresh = pose_available && !d.target_ranges_held &&
                            !d.uwb_angle_held;
    if (pose_available) {
        m_pose_display_us = pose_now_us - (int64_t)d.remote_age_ms * 1000;
        m_pose_display_distance = center_dist;
        m_pose_display_angle = angle_deg;
    }
    const bool pose_held = pose_available &&
                           (d.target_ranges_held || d.uwb_angle_held);
    const bool uwb_position_valid = pose_available;
    const char *tag_reason = d.target_range_pair_error ? "거리 오류" :
        d.target_geometry_shadow ? "방향 불명" :
        pose_fresh ? (d.target_pose_corrected ? "위치 보정" : "TAG OK") :
        d.uwb_angle_held ? "이전각 유지" :
        d.target_ranges_held ? "이전값 유지" :
        d.remote_age_ms >= tagStopWaitMs() ? "통신 끊김" :
        (d.mask & 3) == 0 ? "A0/A1 끊김" :
        !(d.mask & 1) ? "A0 끊김" :
        !(d.mask & 2) ? "A1 끊김" : "위치 오류";
    if (cameraEnabled() && d.uwb_two_anchor_mode && (d.tag_anchor_mask & 3) == 3 &&
        !pose_available && !d.target_range_pair_error) {
        tag_reason = "CAM WAIT";
    } else if (d.tag_packet_version > 0 && anchorCount() == 3) {
        using UwbGeometry::ProjectionStatus;
        const auto status = d.tag_projection_status;
        if (d.remote_age_ms >= tagStopWaitMs()) {
            tag_reason = "통신 끊김";
        } else if (pose_available) {
            tag_reason = d.uwb_angle_held ? "이전각 유지" :
                pose_held ? "이전값 유지" :
                d.uwb_pose_estimated ? "2앵커 추정" : "TAG OK";
        } else if (status != ProjectionStatus::MissingRanges &&
                   status != ProjectionStatus::Ok) {
            tag_reason = tagProjectionLabel(status);
        } else {
            const unsigned mask = d.tag_anchor_mask & 7;
            tag_reason = mask == 7 ? "위치 오류" :
                !(mask & 1) && !(mask & 2) ? "A0/A1 끊김" :
                !(mask & 1) ? "A0 끊김" :
                !(mask & 2) ? "A1 끊김" : "A2 끊김";
        }
    }
    if (m_pose_quality) {
        const char *mode_text = follow_mode == 0 ? "LIDAR" :
                                follow_mode == 2 ? "BRIDGE" : "UWB";
        if (follow_mode != m_follow_mode_value) {
            lv_canvas_fill_bg(m_pose_quality, lv_color_hex(0x000000),
                              LV_OPA_TRANSP);
            const int mode_width = ycb_hangul_measure(mode_text, 2);
            ycb_hangul_draw(m_pose_quality, (160 - mode_width) / 2, 3,
                            lv_color_hex(kMainAmber), lv_color_hex(0x000000),
                            mode_text, 2, true);
            lv_obj_invalidate(m_pose_quality);
            m_follow_mode_value = (int8_t)follow_mode;
        }
    }
    if (pose_held) {
        center_dist = m_pose_display_distance;
        angle_deg = m_pose_display_angle;
    }
    if (m_tag_distance && m_tag_angle) {
        if (uwb_position_valid) {
            lv_label_set_text_fmt(m_tag_distance, "%4d", (int)lroundf(center_dist));
            char angle_text_fixed[16];
            snprintf(angle_text_fixed, sizeof(angle_text_fixed), "%+5.1f",
                     (double)angle_deg);
            lv_label_set_text(m_tag_angle, angle_text_fixed);
        } else {
            lv_label_set_text(m_tag_distance, " ---");
            lv_label_set_text(m_tag_angle, "  ---");
        }
    }
    if (m_tag_a2_distance) {
        if (anchorCount() == 2) lv_obj_add_flag(m_tag_a2_distance, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_clear_flag(m_tag_a2_distance, LV_OBJ_FLAG_HIDDEN);
        const bool a2_valid = (d.tag_anchor_mask & 0x04) != 0 &&
                              d.remote_age_ms <= 300 && d.tag_distance_cm[2] > 0;
        if (a2_valid) {
            lv_label_set_text_fmt(m_tag_a2_distance, "A2: %d cm", d.tag_distance_cm[2]);
        } else {
            lv_label_set_text(m_tag_a2_distance, "A2: -- cm");
        }
        lv_obj_set_style_text_color(m_tag_a2_distance,
                                    lv_color_hex(a2_valid ? kMainText : kMainAmber), 0);
    }
    if (m_tag_status_canvas &&
        (!m_tag_status_text || strcmp(m_tag_status_text, tag_reason) != 0)) {
        lv_canvas_fill_bg(m_tag_status_canvas, lv_color_hex(kMainBackground), LV_OPA_TRANSP);
        const bool tag_ok = strcmp(tag_reason, "TAG OK") == 0;
        const uint8_t scale = tag_ok ? 2 : 1;
        const int width = ycb_hangul_measure(tag_reason, scale);
        const int y = (kTagStatusHeight - 16 * scale) / 2;
        ycb_hangul_draw(m_tag_status_canvas, kTagStatusWidth - width, y,
                        lv_color_hex(tag_ok ? kMainText : kMainAmber),
                        lv_color_hex(kMainBackground), tag_reason, scale, true);
        m_tag_status_text = tag_reason;
    }
    if (m_tag_remote) {
        lv_label_set_text_fmt(m_tag_remote, "%d dBm", d.remote_rssi);
        lv_obj_set_style_text_color(m_tag_remote,
            lv_color_hex(pose_fresh ? kMainText : kMainAmber), 0);
    }
    char distance_text[32];
    char angle_text[32];
    snprintf(distance_text, sizeof(distance_text), "%.0f +/-%.0f cm",
             (double)center_dist,(double)d.target_distance_error_cm);
    snprintf(angle_text, sizeof(angle_text), "%+.1f° +/-%.1f°",
             (double)angle_deg,(double)d.target_angle_error_deg);
    lv_label_set_text(m_avg_val, uwb_position_valid ? distance_text : "-- cm");
    lv_label_set_text(m_diff_val, uwb_position_valid ? angle_text : "--°");

    if (m_dir_target) {
        int target_x = kLidarOriginX;
        int target_y = kLidarOriginY;
        if (show_tag) {
            constexpr float pixels_per_cm = kLidarFiveMeterRadius / 500.0f;
            target_x -= (int)lroundf(tag_left_cm * pixels_per_cm);
            // The vehicle faces the bottom of the LiDAR display.
            target_y += (int)lroundf(tag_front_cm * pixels_per_cm);
            if (target_x != m_dir_target_center.x || target_y != m_dir_target_center.y) {
                lv_obj_set_pos(m_dir_target, target_x - 12, target_y - 12);
                if (m_dir_line)
                    set_line_segment(m_dir_line, m_dir_line_points,
                                     kLidarOriginX, kLidarOriginY, target_x, target_y);
                m_dir_target_center = {target_x, target_y};
            }
            lv_obj_clear_flag(m_dir_target, LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(m_dir_target, LV_OBJ_FLAG_HIDDEN);
        }
        if (m_dir_line) {
            if (show_tag) {
                lv_obj_clear_flag(m_dir_line, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(m_dir_line, LV_OBJ_FLAG_HIDDEN);
            }
        }
    }

    /* Cat eyes look toward the follow target (screen left/right). */
    if (uwb_position_valid) {
        m_cat_look_target = std::clamp(-angle_deg / 45.0f, -1.0f, 1.0f);
        m_cat_dilate_target = 0.0f;
    } else {
        m_cat_look_target = 0.0f;
        m_cat_dilate_target = 1.0f;
    }

    /* LiDAR refresh remains independent of the TAG marker. */
    {
        constexpr int lidar_x = kLidarOriginX;
        constexpr int lidar_y = kLidarOriginY;
        constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
        const int threshold_a = (int)lroundf(settingValue(10) * 10.0f);
        const int threshold_b = (int)lroundf(settingValue(11) * 10.0f);
        const int stop_mm = threshold_a < threshold_b ? threshold_a : threshold_b;
        const int warning_mm = threshold_a > threshold_b ? threshold_a : threshold_b;
        const int lidar_min_confidence = (int)lroundf(settingValue(18));
        const float detect_center = settingValue(12);
        const float detect_half_width = settingValue(13) * 0.5f;
        const int lidar_max_distance_mm =
            (int)lroundf(settingValue(20) * 10.0f);
        const float vehicle_angle = m_vehicle_angle_tenths / 10.0f;
        const float visible_center = vehicle_angle + detect_center;
        auto angle_distance = [](float a, float b) {
            float delta = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
            return fabsf(delta);
        };
        /* The configured detection sector is mounted to the vehicle and
           therefore follows its rotation. LiDAR points themselves remain in
           the scan/display frame and are only clipped by this sector. */
        for (int side = 0; side < 2; ++side) {
            if (!m_lidar_range_lines[side]) continue;
            const float boundary_angle =
                (visible_center +
                 (side == 0 ? -detect_half_width : detect_half_width) + 180.0f) *
                kDegToRad;
            const int line_x = lidar_x +
                (int)lroundf(sinf(boundary_angle) * kLidarFiveMeterRadius);
            const int line_y = lidar_y -
                (int)lroundf(cosf(boundary_angle) * kLidarFiveMeterRadius);
            set_line_segment(m_lidar_range_lines[side],
                             m_lidar_range_line_points[side],
                             lidar_x, lidar_y, line_x, line_y);
        }
        lv_obj_t *nearest_ray = m_lidar_rays[0];
        const bool nearest_in_sector =
            angle_distance((float)d.lidar_nearest_angle_deg,
                           visible_center) <= detect_half_width;
        if (nearest_ray && d.lidar_ok && d.lidar_nearest_mm &&
            d.lidar_nearest_mm <= lidar_max_distance_mm &&
            nearest_in_sector) {
            const int radius = std::max(30, d.lidar_nearest_mm *
                                               kLidarFiveMeterRadius / 5000);
            float angle = (d.lidar_nearest_angle_deg + 180.0f) * kDegToRad;
            const int ray_x = lidar_x + (int)lroundf(sinf(angle) * radius);
            const int ray_y = lidar_y - (int)lroundf(cosf(angle) * radius);
            set_line_segment(nearest_ray, m_lidar_ray_points[0],
                             lidar_x, lidar_y, ray_x, ray_y);
            uint32_t color = d.lidar_nearest_mm <= stop_mm ? kMainRed :
                             d.lidar_nearest_mm <= warning_mm ? kMainAmber : kMainBlue;
            lv_obj_set_style_line_color(nearest_ray, lv_color_hex(color), 0);
            lv_obj_set_style_line_opa(nearest_ray, LV_OPA_70, 0);
            lv_obj_clear_flag(nearest_ray, LV_OBJ_FLAG_HIDDEN);
        } else if (nearest_ray) {
            lv_obj_add_flag(nearest_ray, LV_OBJ_FLAG_HIDDEN);
        }
        if (m_lidar_person_marker) {
            const bool person_visible = d.lidar_person_locked &&
                                        d.lidar_person_distance_mm > 0;
            if (person_visible) {
                const int person_mm = std::min<int>(
                    d.lidar_person_distance_mm, 6000);
                const int radius = person_mm * kLidarFiveMeterRadius / 5000;
                const float person_angle =
                    (d.lidar_person_angle_deg + 180.0f) * kDegToRad;
                const int marker_x = lidar_x +
                    (int)lroundf(sinf(person_angle) * radius) - 12;
                const int marker_y = lidar_y -
                    (int)lroundf(cosf(person_angle) * radius) - 14;
                lv_obj_set_pos(m_lidar_person_marker,
                               259 + marker_x, 4 + marker_y);
                if (marker_x >= 0 && marker_x + 24 <= kLidarCardWidth &&
                    marker_y >= 0 && marker_y + 28 <= kLidarCardHeight)
                    lv_obj_clear_flag(m_lidar_person_marker, LV_OBJ_FLAG_HIDDEN);
                else
                    lv_obj_add_flag(m_lidar_person_marker, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(m_lidar_person_marker, LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (m_lidar_person_info) {
            const bool locked = d.lidar_person_locked &&
                                d.lidar_person_distance_mm > 0;
            const uint16_t distance_cm = d.lidar_person_distance_mm / 10;
            const int16_t angle_deg = d.lidar_person_angle_deg;
            if (locked != m_lidar_person_value_valid ||
                (locked && (distance_cm != m_lidar_person_distance_cm ||
                            angle_deg != m_lidar_person_angle_deg))) {
                lv_label_set_text_fmt(m_lidar_person_values[0][0],
                                      locked ? "%3u" : "---", distance_cm);
                lv_label_set_text_fmt(m_lidar_person_values[0][1],
                                      locked ? "%+d\xc2\xb0" : "----\xc2\xb0",
                                      (int)angle_deg);
                m_lidar_person_value_valid = locked;
                m_lidar_person_distance_cm = distance_cm;
                m_lidar_person_angle_deg = angle_deg;
            }

            const bool uwb_valid = show_tag &&
                                   (d.mask & 3) == 3 &&
                                   d.remote_age_ms <= 300;
            const uint16_t uwb_distance_cm = uwb_valid ?
                (uint16_t)lroundf(d.uwb_distance_cm) : 0;
            const int16_t uwb_angle_deg = uwb_valid ?
                (int16_t)lroundf(tag_display_angle_deg) : 0;
            if (uwb_valid != m_uwb_value_valid ||
                (uwb_valid && (uwb_distance_cm != m_uwb_distance_cm ||
                               uwb_angle_deg != m_uwb_angle_deg))) {
                lv_label_set_text_fmt(m_lidar_person_values[1][0],
                                      uwb_valid ? "%3u" : "---", uwb_distance_cm);
                lv_label_set_text_fmt(m_lidar_person_values[1][1],
                                      uwb_valid ? "%+d\xc2\xb0" : "----\xc2\xb0",
                                      (int)uwb_angle_deg);
                m_uwb_value_valid = uwb_valid;
                m_uwb_distance_cm = uwb_distance_cm;
                m_uwb_angle_deg = uwb_angle_deg;
            }

            const bool bridge_valid = d.lidar_target_locked &&
                                      d.lidar_target_distance_mm > 0;
            const uint16_t bridge_distance_cm =
                d.lidar_target_distance_mm / 10;
            const int16_t bridge_angle_deg = d.lidar_target_angle_deg;
            if (bridge_valid != m_lidar_bridge_value_valid ||
                (bridge_valid &&
                 (bridge_distance_cm != m_lidar_bridge_distance_cm ||
                  bridge_angle_deg != m_lidar_bridge_angle_deg))) {
                lv_label_set_text_fmt(m_lidar_person_values[2][0],
                                      bridge_valid ? "%3u" : "---", bridge_distance_cm);
                lv_label_set_text_fmt(m_lidar_person_values[2][1],
                                      bridge_valid ? "%+d\xc2\xb0" : "----\xc2\xb0",
                                      (int)bridge_angle_deg);
                m_lidar_bridge_value_valid = bridge_valid;
                m_lidar_bridge_distance_cm = bridge_distance_cm;
                m_lidar_bridge_angle_deg = bridge_angle_deg;
            }
        }
    }

    const char *dir_symbol = LV_SYMBOL_WARNING;
    const char *dir_text = "NO UWB";
    lv_color_t dir_color = lv_color_hex(0xDA3633);
    if (uwb_position_valid) {
        if (angle_deg > 2.0f) {
            dir_symbol = LV_SYMBOL_LEFT;
            dir_text = "TARGET LEFT";
            dir_color = lv_color_hex(0x58A6FF);
        } else if (angle_deg < -2.0f) {
            dir_symbol = LV_SYMBOL_RIGHT;
            dir_text = "TARGET RIGHT";
            dir_color = lv_color_hex(0x58A6FF);
        } else {
            dir_symbol = LV_SYMBOL_DOWN;
            dir_text = "TARGET CENTER";
            dir_color = lv_color_hex(0x2EA043);
        }
    }
    lv_label_set_text(m_arrow, dir_symbol);
    lv_obj_set_style_text_color(m_arrow, dir_color, LV_PART_MAIN);
    lv_label_set_text(m_dir_txt, dir_text);
    lv_obj_set_style_text_color(m_dir_txt, dir_color, LV_PART_MAIN);

    /* Display the exact normalized values sent in CAN 0x701. The scheduler
       quantizes them to 10 command counts per one displayed percent. */
    int pct_l = d.can_command_left / 10;
    int pct_r = d.can_command_right / 10;
    if (pct_l > 100) pct_l = 100;
    if (pct_l < -100) pct_l = -100;
    if (pct_r > 100) pct_r = 100;
    if (pct_r < -100) pct_r = -100;
    if (m_drive_status) {
        const uint32_t pose_color = uwb_position_valid ? kMainText : kMainMuted;
        lv_obj_set_style_text_color(m_drive_distance, lv_color_hex(pose_color), 0);
        lv_obj_set_style_text_color(m_drive_status, lv_color_hex(pose_color), 0);
        lv_label_set_text_fmt(m_drive_l_pwm, "%+d%%", pct_l);
        lv_label_set_text_fmt(m_drive_r_pwm, "%+d%%", pct_r);
    }

    // Refresh target telemetry independently of the vehicle artwork.
    if (m_drive_distance && m_drive_status) {
        char drive_distance_text[16];
        char drive_angle_text[16];
        if (uwb_position_valid)
            snprintf(drive_distance_text, sizeof(drive_distance_text), "%.0f",
                     (double)center_dist);
        else
            snprintf(drive_distance_text, sizeof(drive_distance_text), "--");
        snprintf(drive_angle_text, sizeof(drive_angle_text), "%+d",
                 (int)lroundf(angle_deg));
        if (!uwb_position_valid) snprintf(drive_angle_text, sizeof(drive_angle_text), "--");
        lv_label_set_text(m_drive_distance, drive_distance_text);
        lv_label_set_text(m_drive_status, drive_angle_text);
    }

    /* Keep dark text legible in both follow states. */
    const int8_t follow_visual = d.follow_enabled ? 1 : 0;
    if (m_icon_follow && (brake_visual_changed || m_follow_visual != follow_visual)) {
        lv_obj_set_style_text_color(m_icon_follow,
            lv_color_hex(d.follow_enabled && brake_state == 1 ? kMainRed : kMainText), 0);
    }
    if (m_btn_follow && m_lbl_follow &&
        m_follow_visual != follow_visual) {
        lv_obj_set_style_bg_color(m_btn_follow,
            lv_color_hex(d.follow_enabled ? kFollowActiveBackground :
                                           kFollowStoppedBackground), LV_PART_MAIN);
        lv_obj_set_style_border_color(m_btn_follow,
            lv_color_hex(d.follow_enabled ? kMainGreen : kMainRed), LV_PART_MAIN);
        draw_follow_title(m_icon_follow, m_lbl_follow,
            d.follow_enabled ? "추종중" : "추종대기");
        if (m_icon_follow)
            lv_label_set_text(m_icon_follow,
                d.follow_enabled ? LV_SYMBOL_STOP : LV_SYMBOL_PLAY);
        m_follow_visual = follow_visual;
    }
    updateLiftVisual(d.lift_bits);
    // With the brake applied both gauges read +0 regardless of reported rpm.
    const bool rpm_braked = brake_state == 1;
    const int16_t shown_m1 = rpm_braked ? 0 : d.can_motor1_rpm;
    const int16_t shown_m2 = rpm_braked ? 0 : d.can_motor2_rpm;
    const bool rpm_changed = !m_rpm_visual_initialized ||
                             m_rpm_visual_valid != d.can_rx_ok ||
                             (d.can_rx_ok &&
                              (m_rpm_visual_m1 != shown_m1 ||
                               m_rpm_visual_m2 != shown_m2));
    if (rpm_changed && m_rpm_gauge[0] && m_rpm_gauge[1]) {
        const int16_t rpm[2] = {shown_m1, shown_m2};
        for (int i = 0; i < 2; ++i) {
            const int magnitude = d.can_rx_ok
                ? std::min(5000, std::abs((int)rpm[i])) : 0;
            lv_scale_set_line_needle_value(m_rpm_gauge[i], m_rpm_needle[i],
                                           116 / 2 - 8, magnitude);
            // +rpm red, -rpm blue (needle and pivot hub).
            const lv_color_t needle_color = lv_color_hex(
                d.can_rx_ok && rpm[i] < 0 ? kMainBlue : kMainRed);
            lv_obj_set_style_line_color(m_rpm_needle[i], needle_color, 0);
            if (m_rpm_hub[i]) lv_obj_set_style_bg_color(m_rpm_hub[i], needle_color, 0);
            if (d.can_rx_ok)
                lv_label_set_text_fmt(m_rpm_value[i], "%c %+d",
                                      i == 0 ? 'L' : 'R', (int)rpm[i]);
            else
                lv_label_set_text(m_rpm_value[i], i == 0 ? "L ---" : "R ---");
        }
        m_rpm_visual_initialized = true;
        m_rpm_visual_valid = d.can_rx_ok;
        m_rpm_visual_m1 = shown_m1;
        m_rpm_visual_m2 = shown_m2;
    }

    if (m_estop_popup) {
        const bool show_estop = d.gpio_emergency || d.can_emergency ||
                                d.pca_emergency || d.state == S_ESTOP;
        if (show_estop) {
            if (m_estop_source && m_estop_visual_source != 0) {
                lv_label_set_text(m_estop_source, "Emergency-STOP");
                m_estop_visual_source = 0;
            }
            if (!m_estop_visual_visible) {
                lv_obj_clear_flag(m_estop_popup, LV_OBJ_FLAG_HIDDEN);
                m_estop_visual_visible = true;
            }
        } else if (m_estop_visual_visible) {
            lv_obj_add_flag(m_estop_popup, LV_OBJ_FLAG_HIDDEN);
            m_estop_visual_visible = false;
            m_estop_visual_source = -1;
        }
    }

    /* 로그 바 */
    if (d.state == S_ESTOP || d.state == S_NOSIG) {
        lv_label_set_text_fmt(m_log,
            LV_SYMBOL_WARNING "  %s",
            d.state == S_NOSIG ? "No UWB signal — motors stopped"
                               : "Emergency Stop — check system");
        lv_obj_set_style_text_color(m_log, lv_color_hex(0xDA3633), LV_PART_MAIN);
    } else {
        lv_label_set_text_fmt(m_log,
            LV_SYMBOL_LOOP "  dL=%d  dR=%d  avg=%d  diff=%+d  L=%+d  R=%+d",
            d.dL, d.dR, avg, diff, d.sL, d.sR);
        lv_obj_set_style_text_color(m_log, lv_color_hex(0x58A6FF), LV_PART_MAIN);
    }
}

void SweeperUI::updateDirectionInputs(uint8_t direction_keys)
{
    if (OtaUpdate::settingsVisible()) return;
    const unsigned keys = direction_keys & 0x0Fu;
    if (keys == s_input_direction_keys) return;
    s_input_direction_keys = keys;
    update_direction_button_colors();
}

void SweeperUI::updateAnalogueInputs(float speed_limit, float throttle)
{
    const int8_t limit_visual = static_cast<int8_t>(lroundf(
        std::clamp(speed_limit, 0.0f, 1.0f) * 100.0f));
    const int8_t throttle_visual = static_cast<int8_t>(lroundf(
        std::clamp(throttle, 0.0f, 1.0f) * 100.0f));
    if (m_limit_visual != limit_visual) {
        if (m_limit_gauge && m_limit_needle)
            lv_scale_set_line_needle_value(m_limit_gauge, m_limit_needle, -12, limit_visual);
        if (m_limit_digits)
            ycb_7seg_draw(m_limit_digits, limit_visual, 0, 0, 2,
                          lv_color_hex(kMainText), lv_color_hex(kMainBackground), 3, 0);
        m_limit_visual = limit_visual;
    }
    if (m_throttle_digits && m_throttle_visual != throttle_visual) {
        ycb_7seg_draw(m_throttle_digits, throttle_visual, 0, 0, 2,
                      lv_color_hex(kMainGreen), lv_color_hex(kMainBackground), 3, 0);
        m_throttle_visual = throttle_visual;
    }
}

void SweeperUI::updatePriorityInputs(uint8_t direction_keys, float speed_limit, float throttle)
{
    updateDirectionInputs(direction_keys);
    updateAnalogueInputs(speed_limit, throttle);
}

void SweeperUI::setLatestRobotSnapshot(const robot_t &snapshot)
{
    m_latest_robot = snapshot;
    m_latest_robot_valid = true;
}

void SweeperUI::updateLidarChunk()
{
    if (!m_latest_robot_valid || OtaUpdate::settingsVisible())
        return;
    const robot_t &d = m_latest_robot;
    constexpr int lidar_x = kLidarOriginX;
    constexpr int lidar_y = kLidarOriginY;
    constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
    const int threshold_a = static_cast<int>(lroundf(settingValue(10) * 10.0f));
    const int threshold_b = static_cast<int>(lroundf(settingValue(11) * 10.0f));
    const int stop_mm = std::min(threshold_a, threshold_b);
    const int warning_mm = std::max(threshold_a, threshold_b);
    const int confidence = static_cast<int>(lroundf(settingValue(18)));
    const float center = m_vehicle_angle_tenths / 10.0f + settingValue(12);
    const float half_width = settingValue(13) * 0.5f;
    const int max_distance = static_cast<int>(lroundf(settingValue(20) * 10.0f));
    auto angle_distance = [](float a, float b) {
        return fabsf(fmodf(a - b + 540.0f, 360.0f) - 180.0f);
    };

    constexpr uint8_t kPointsPerTick = 9;
    for (uint8_t n = 0; n < kPointsPerTick; ++n) {
        const int i = (m_lidar_chunk_cursor + n) % 36;
        lv_obj_t *point = m_lidar_points[i];
        if (!point) continue;
        const uint16_t distance_mm = d.lidar_distance_mm[i];
        const float sector_angle = i * 10.0f + 5.0f;
        if (!d.lidar_ok || !distance_mm || d.lidar_confidence[i] < confidence ||
            angle_distance(sector_angle, center) > half_width) {
            lv_obj_add_flag(point, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const int plotted_distance = std::min<int>(distance_mm, max_distance);
        const int radius = std::max(30, plotted_distance * kLidarFiveMeterRadius / 5000);
        const float angle = (sector_angle + 180.0f) * kDegToRad;
        lv_obj_set_pos(point,
            lidar_x + static_cast<int>(lroundf(sinf(angle) * radius)) - 3,
            lidar_y - static_cast<int>(lroundf(cosf(angle) * radius)) - 3);
        const uint32_t color = distance_mm <= stop_mm ? kMainRed :
                               distance_mm <= warning_mm ? kMainAmber : kMainBlue;
        lv_obj_set_style_bg_color(point, lv_color_hex(color), 0);
        lv_obj_clear_flag(point, LV_OBJ_FLAG_HIDDEN);
    }
    m_lidar_chunk_cursor = (m_lidar_chunk_cursor + kPointsPerTick) % 36;
}

