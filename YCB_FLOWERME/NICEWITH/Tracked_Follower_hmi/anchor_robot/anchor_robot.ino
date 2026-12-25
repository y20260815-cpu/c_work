/*
 * ============================================================
 *  anchor_robot.ino — unified A0/A1/A2 firmware selected by GPIO25/GPIO26
 *  역할 : A0는 Master/Beacon 송신, A1/A2는 Tag 측거 응답
 *
 *  하드웨어
 *   - Makerfabs ESP32 UWB DW3000 (A0/A1/A2 공통 펌웨어)
 *
 *  DW3000 핀  : 라이브러리 기본값 사용 (DW3000_PIN_*)
 *  P4 연결    : TAG → ESP-NOW → C6 relay → P4 (Anchor UART 미사용)
 *
 *  보드 설정  : Arduino IDE → "ESP32 Dev Module"
 *  라이브러리 : 레포 Dw3000/ 폴더를 Arduino/libraries/ 에 복사
 * ============================================================
 */

#include "dw3000.h"
#include <cmath>
#include "../shared/tag_ds_twr_protocol.h"
#include "../shared/ds_ranging_diagnostics.h"
#include "../shared/uwb_sts.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include "../ota_password/anchor_config.h"

// ─────────────────────────────────────────
//  UWB 네트워크 설정
// ─────────────────────────────────────────
#define NET_PAN_ID          0xDECA
#define MASTER_ANCHOR_ID    0xA0
#define SLAVE_ANCHOR_ID     0xA1
#define A2_ANCHOR_ID        0xA2
#define A1_SELECT_PIN       25
#define A2_SELECT_PIN       26

#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3

#define TDMA_FRAME_MS           100
#define SLOT_DURATION_MS        60
#define BEACON_START_DELAY_MS   5000
#define BEACON_TX_TIMEOUT_MS    20
#define HEARTBEAT_INTERVAL_MS   1000
#define DEFAULT_RX_TIMEOUT_UUS  (20 * 1000UL)

// 응답 지연: 2000 + (ANCHOR_ID & 0x0F) * 5000 us
#define MASTER_RESP_DLY_UUS     2000
#define SLAVE_RESP_DLY_UUS      7000
#define A2_RESP_DLY_UUS         12000

#define MAX_ANCHORS             3

// ─────────────────────────────────────────
//  ESP32-P4 연결용 UART2 핀
// ─────────────────────────────────────────

// ─────────────────────────────────────────
//  DW3000 장거리 설정 (채널 5, 850 kbps, 1024-symbol preamble)
// ─────────────────────────────────────────
const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_1024, DWT_PAC32, 9, 9,
    3, DWT_BR_850K, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (1024 + 1 + 8 - 32), UWB_STS_MODE, DWT_STS_LEN_128, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

// ─────────────────────────────────────────
//  UWB 프레임 버퍼
// ─────────────────────────────────────────
static uint8_t tx_beacon_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_BEACON,
    0,       // BEACON_SEQ_IDX  = 10
    0, 0,    // BEACON_FRAME_IDX = 11 (frame_ms, 2바이트 LE)
    0, 0,    // BEACON_SLOT_IDX  = 13 (slot_ms,  2바이트 LE)
    0, 0
};

#define RESP_POLL_RX_TS_IDX  10
#define RESP_TX_TS_IDX       14
#define BEACON_SEQ_IDX       10
#define BEACON_FRAME_IDX     11
#define BEACON_SLOT_IDX      13
#define REPORT_MASK_IDX      10
#define REPORT_RANGE_IDX     11
#define REPORT_ADC0_IDX      15
#define REPORT_ADC1_IDX      17
#define RX_BUF_LEN           128

static uint8_t  rx_buffer[RX_BUF_LEN];
static uint32_t status_reg = 0;
static uint64_t last_rx_ts;
static uint32_t delayed_tx_fail_count = 0;
static uint32_t beacon_tx_fail_count  = 0;
static uint32_t last_beacon_tx_ms     = 0;
static uint8_t  beacon_sequence       = 0;
static uint32_t beacon_tx_count       = 0;
static uint32_t poll_rx_count         = 0;
static uint32_t response_tx_ok_count = 0, response_tx_fail_count = 0;
static uint32_t final_rx_count = 0, result_tx_ok_count = 0, result_tx_fail_count = 0;
static uint32_t rx_good_frame_count = 0, poll_seen_count = 0;
static uint32_t poll_reject_sts_count = 0, poll_reject_length_count = 0;
static uint32_t poll_reject_version_count = 0, poll_reject_destination_count = 0;
static uint32_t poll_reject_peer_count = 0, rx_error_count = 0;
static uint32_t report_rx_count       = 0;
static uint32_t last_heartbeat_ms     = 0;
static uint32_t master_rx_guard_until_ms = 0;
static bool     is_master             = true;
static uint16_t anchor_id             = MASTER_ANCHOR_ID;
static uint32_t response_delay_uus    = MASTER_RESP_DLY_UUS;
static const char *anchor_name        = "A0";
static const char *anchor_side        = "LEFT";
static bool ota_ready                 = false;
static bool ota_active                = false;

extern dwt_txconfig_t txconfig_options;

// ─────────────────────────────────────────
//  함수 선언
// ─────────────────────────────────────────
static void send_beacon(void);
static void handle_ds_poll(uint16_t length);
static void handle_calibration(uint16_t length);
static void handle_pair_command(uint16_t length);
static void handle_report(uint16_t data_len);
static void initialize_ota(void);
static void service_ota(void);

static inline uint16_t read_u16_le(const uint8_t *d) {
    return (uint16_t)d[0] | ((uint16_t)d[1] << 8);
}
static inline void write_u16_le(uint8_t *d, uint16_t v) {
    d[0] = (uint8_t)v;
    d[1] = (uint8_t)(v >> 8);
}

#include "anchor_ds_twr.h"

// ═════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════
void setup()
{
    UART_init();

    /* One binary for all anchors. Sample the role straps once at boot. */
    pinMode(A1_SELECT_PIN, INPUT_PULLUP);
    pinMode(A2_SELECT_PIN, INPUT_PULLUP);
    delay(10);
    const bool select_a1 = digitalRead(A1_SELECT_PIN) == LOW;
    const bool select_a2 = digitalRead(A2_SELECT_PIN) == LOW;
    if (select_a1 && select_a2) {
        Serial.printf("Invalid anchor role straps: GPIO%d and GPIO%d are both LOW\n",
                      A1_SELECT_PIN, A2_SELECT_PIN);
        while (1) delay(1000);
    }

    is_master = !select_a1 && !select_a2;
    if (select_a1) {
        anchor_id = SLAVE_ANCHOR_ID;
        response_delay_uus = SLAVE_RESP_DLY_UUS;
        anchor_name = "A1";
        anchor_side = "RIGHT";
    } else if (select_a2) {
        anchor_id = A2_ANCHOR_ID;
        response_delay_uus = A2_RESP_DLY_UUS;
        anchor_name = "A2";
        anchor_side = "ELEVATED";
    }

    // ── ESP32-P4 통신용 UART2 초기화 ────
    // ── Beacon/Response 프레임 초기화 ───
    tx_beacon_msg[3] = (uint8_t)(NET_PAN_ID);
    tx_beacon_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_beacon_msg[7] = (uint8_t)(anchor_id);
    tx_beacon_msg[8] = (uint8_t)(anchor_id >> 8);
    write_u16_le(&tx_beacon_msg[BEACON_FRAME_IDX], TDMA_FRAME_MS);
    write_u16_le(&tx_beacon_msg[BEACON_SLOT_IDX],  SLOT_DURATION_MS);

    // ── DW3000 초기화 ───────────────────
    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);

    dwt_softreset();
    delay(2);

    while (!dwt_checkidlerc()) {
        test_run_info((unsigned char *)"IDLE FAILED\r\n");
        while (1);
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        test_run_info((unsigned char *)"INIT FAILED\r\n");
        while (1);
    }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

    if (dwt_configure(&config)) {
        test_run_info((unsigned char *)"CONFIG FAILED\r\n");
        while (1);
    }

    uwb_sts_init();
    dwt_configuretxrf(&txconfig_options);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.printf("[%s] role=%s side=%s id=0x%04X GPIO25=%s GPIO26=%s DS-TWR reply=%luus calibration=v1\n",
                  anchor_name,
                  is_master ? "MASTER" : "SLAVE",
                  anchor_side,
                  anchor_id,
                  select_a1 ? "GND" : "OPEN",
                  select_a2 ? "GND" : "OPEN",
                  (unsigned long)DS_REPLY_UUS);
    initialize_ota();
}

// ═════════════════════════════════════════
//  LOOP
// ═════════════════════════════════════════
void loop()
{
    service_ota();
    if (ota_active) return;
    ds_flush_diagnostic();
    const uint32_t loop_now_ms = millis();
    const bool master_slot_guard = is_master &&
        (int32_t)(master_rx_guard_until_ms - loop_now_ms) > 0;

    /* Serial output is intentionally deferred during the master's Tag slot.
     * Otherwise the blocking print can leave DW3000 RX disabled when the Poll
     * arrives. */
    if (!master_slot_guard && !ds_diagnostic_pending &&
        loop_now_ms - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
        last_heartbeat_ms = millis();
        Serial.printf(
            "[%s] alive uptime=%lus beacon=%lu poll=%lu report=%lu tx_fail=%lu beacon_fail=%lu DS=%lu failed=%lu\n",
            anchor_name,
            (unsigned long)(millis() / 1000),
            (unsigned long)beacon_tx_count,
            (unsigned long)poll_rx_count,
            (unsigned long)report_rx_count,
            (unsigned long)delayed_tx_fail_count,
            (unsigned long)beacon_tx_fail_count,
            (unsigned long)ds_completed, (unsigned long)ds_failed);
    }

    // ── 일정 주기로 Beacon 송신 (A0만) ──
    if (is_master && !UWB_BEACONLESS &&
        millis() > BEACON_START_DELAY_MS &&
        millis() - last_beacon_tx_ms >= TDMA_FRAME_MS)
    {
        send_beacon();
    }

    // ── UWB 수신 대기 ───────────────────
    /* All GPIO-selected roles use the same receive window in beaconless
     * operation.  Role-specific timing must not bias A0/A1/A2 reception. */
    uint32_t rx_timeout_uus = DEFAULT_RX_TIMEOUT_UUS;
    const uint32_t rx_now_ms = millis();
#if !UWB_BEACONLESS
    if (is_master && (int32_t)(master_rx_guard_until_ms - rx_now_ms) > 0) {
        /* Keep one continuous receive window across the rest of Tag0's TDMA
         * slot.  This removes the 20 ms timeout/re-enable gaps that caused
         * intermittent A0-only Poll loss. */
        rx_timeout_uus = (master_rx_guard_until_ms - rx_now_ms) * 1000UL;
    }
#endif
    dwt_setrxtimeout(rx_timeout_uus);
    uwb_rxenable(DWT_START_RX_IMMEDIATE);

    const uint32_t rx_started_ms = millis();
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
        ds_flush_diagnostic();
        if (millis()-rx_started_ms > rx_timeout_uus/1000+10) {
            dwt_forcetrxoff();
            /* Avoid extending the receive-off interval with role-dependent
             * serial output.  Health is reported by the heartbeat counters. */
            return;
        }
    }

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        ++rx_good_frame_count;
        last_rx_ts = get_rx_timestamp_u64();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        uint16_t data_len = frame_len > FCS_LEN ? frame_len - FCS_LEN : 0;

        if (data_len >= 10 && data_len <= sizeof(rx_buffer)) {
            dwt_readrxdata(rx_buffer, data_len, 0);
            if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID) return;

            uint8_t func = rx_buffer[9];
            if      (func == DS_POLL) handle_ds_poll(data_len);
            else if (func == AC_UWB_CONTROL && is_master) handle_calibration(data_len);
            else if (func == AC_UWB_POLL) handle_pair_command(data_len);
            else if (is_master && func == FUNC_REPORT) handle_report(data_len);
        }
    } else {
        if (status_reg & SYS_STATUS_ALL_RX_ERR) ++rx_error_count;
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }
}

static void initialize_ota(void)
{
    String role = String(anchor_name);
    role.toLowerCase();
    const String hostname = String("uwb-anchor-") + role;
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.setHostname(hostname.c_str());
    WiFi.begin(ANCHOR_WIFI_SSID, ANCHOR_WIFI_PASSWORD);
    const uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - started < 10000) delay(20);
    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("[OTA] Wi-Fi connection failed status=%d; reboot to retry\n",
                      (int)WiFi.status());
        WiFi.disconnect();
        return;
    }
    WiFi.setSleep(false);
    ArduinoOTA.setHostname(hostname.c_str());
    ArduinoOTA.setPasswordHash(ANCHOR_OTA_PASSWORD_HASH);
    ArduinoOTA.onStart([]() {
        ota_active = true;
        dwt_forcetrxoff();
        Serial.println("[OTA] update started; UWB paused");
    });
    ArduinoOTA.onEnd([]() { Serial.println("[OTA] update complete; rebooting"); });
    ArduinoOTA.onError([](ota_error_t error) {
        ota_active = false;
        Serial.printf("[OTA] error=%u; update failed\n", (unsigned)error);
    });
    ArduinoOTA.begin();
    ota_ready = true;
    Serial.printf("[OTA] ready hostname=%s.local ip=%s port=3232 authenticated=1\n",
                  hostname.c_str(), WiFi.localIP().toString().c_str());
}

static void service_ota(void)
{
    if (!ota_ready) return;
    if (WiFi.status() != WL_CONNECTED) return;
    ArduinoOTA.handle();
}

// ═════════════════════════════════════════
//  UWB: Beacon 송신 (TDMA 기준 클럭)
// ═════════════════════════════════════════
static void send_beacon()
{
    tx_beacon_msg[BEACON_SEQ_IDX] = beacon_sequence++;
    dwt_write32bitreg(SYS_STATUS_ID,
        SYS_STATUS_TXFRS_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_beacon_msg), tx_beacon_msg, 0);
    dwt_writetxfctrl(sizeof(tx_beacon_msg), 0, 0);

    if (uwb_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS) {
        uint32_t t = millis();
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
            if (millis() - t > BEACON_TX_TIMEOUT_MS) { beacon_tx_fail_count++; break; }
            delay(1);
        }
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
        beacon_tx_count++;
    } else {
        beacon_tx_fail_count++;
    }
    last_beacon_tx_ms = millis();
    if (is_master) {
        master_rx_guard_until_ms = last_beacon_tx_ms + SLOT_DURATION_MS;
    }
}

// ═════════════════════════════════════════
//  UWB: Tag Poll 수신 → 지연 응답
// ═════════════════════════════════════════
// ═════════════════════════════════════════
//  UWB: Tag Report 수신 → 거리 추출 → 모터 제어
// ═════════════════════════════════════════
static void handle_report(uint16_t data_len)
{
    // v2: mask + 2 ranges + 2 ADC raw values = 19 data bytes.
    if (data_len < REPORT_ADC1_IDX + 2) return;

    report_rx_count++;

    uint8_t  report_mask = rx_buffer[REPORT_MASK_IDX];
    int16_t  d_left      = (int16_t)read_u16_le(&rx_buffer[REPORT_RANGE_IDX + 0 * 2]); // A0
    int16_t  d_right     = (int16_t)read_u16_le(&rx_buffer[REPORT_RANGE_IDX + 1 * 2]); // A1
    uint16_t adc0_raw    = read_u16_le(&rx_buffer[REPORT_ADC0_IDX]);
    uint16_t adc1_raw    = read_u16_le(&rx_buffer[REPORT_ADC1_IDX]);

    /* Tag sends this legacy report at the ranging rate (~25 Hz), and only A0
     * handles it (A1/A2 never run this path). An unthrottled blocking
     * Serial.printf on every report competed with the DW3000 RX re-arm for
     * the next cycle's Poll and was a likely source of A0-only ranging
     * timeouts. Rate-limit it like the other diagnostic output below. */
    static uint32_t last_report_print_ms = 0;
    const uint32_t report_now_ms = millis();
    if (report_now_ms - last_report_print_ms >= 500) {
        last_report_print_ms = report_now_ms;
        Serial.printf("[A0] d_L=%3d cm  d_R=%3d cm  ADC0=%4u ADC1=%4u mask=0x%02X\n",
                      d_left, d_right, adc0_raw, adc1_raw, report_mask);
    }
}
