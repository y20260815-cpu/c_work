/*
 * ============================================================
 *  anchor_robot_master.ino
 *  역할 : Master Anchor A0 — 로봇의 왼쪽(Left) 앵커
 *         TDMA Beacon 송신 + Tag 측거 응답 + 모터 제어
 *
 *  하드웨어
 *   - Makerfabs ESP32 UWB DW3000 (A0)
 *
 *  DW3000 핀  : 라이브러리 기본값 사용 (DW3000_PIN_*)
 *  P4 연결    : Serial2 (A0 GPIO17=TX → P4 RX, A0 GPIO16=RX ← P4 TX)
 *  UART 포맷  : "D,{d_left},{d_right},{mask}\n"  (cm 단위)
 *
 *  보드 설정  : Arduino IDE → "ESP32 Dev Module"
 *  라이브러리 : 레포 Dw3000/ 폴더를 Arduino/libraries/ 에 복사
 * ============================================================
 */

#include "dw3000.h"

// ─────────────────────────────────────────
//  UWB 네트워크 설정
// ─────────────────────────────────────────
#define NET_PAN_ID          0xDECA
#define MASTER_ANCHOR_ID    0xA0
#define SLAVE_ANCHOR_ID     0xA1
#define ROLE_SELECT_PIN     25

#define FUNC_POLL           0xE0
#define FUNC_RESPONSE       0xE1
#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3

#define TDMA_FRAME_MS           1400
#define SLOT_DURATION_MS        150
#define BEACON_START_DELAY_MS   5000
#define BEACON_TX_TIMEOUT_MS    20
#define HEARTBEAT_INTERVAL_MS   1000

// 응답 지연: 2000 + (ANCHOR_ID & 0x0F) * 5000 us
#define MASTER_RESP_DLY_UUS     2000
#define SLAVE_RESP_DLY_UUS      7000

#define MAX_ANCHORS             2   // 로봇에 앵커 2개만 사용

// ─────────────────────────────────────────
//  ESP32-P4 연결용 UART2 핀
// ─────────────────────────────────────────
#define UART_P4_TX      17   // A0 TX → P4 RX
#define UART_P4_RX      16   // A0 RX ← P4 TX
#define UART_P4_BAUD    115200

// ─────────────────────────────────────────
//  DW3000 설정 (채널 5, 6.8 Mbps)
// ─────────────────────────────────────────
const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

// ─────────────────────────────────────────
//  UWB 프레임 버퍼
// ─────────────────────────────────────────
static uint8_t tx_resp_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0, 0, 0, 0,
    FUNC_RESPONSE,
    0, 0, 0, 0, 0, 0, 0, 0,
    0, 0
};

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
#define RX_BUF_LEN           32

static uint8_t  rx_buffer[RX_BUF_LEN];
static uint32_t status_reg = 0;
static uint64_t poll_rx_ts;
static uint64_t resp_tx_ts;
static uint64_t last_rx_ts;
static uint32_t delayed_tx_fail_count = 0;
static uint32_t beacon_tx_fail_count  = 0;
static uint32_t last_beacon_tx_ms     = 0;
static uint8_t  beacon_sequence       = 0;
static uint32_t beacon_tx_count       = 0;
static uint32_t poll_rx_count         = 0;
static uint32_t report_rx_count       = 0;
static uint32_t last_heartbeat_ms     = 0;
static bool     is_master             = true;
static uint16_t anchor_id             = MASTER_ANCHOR_ID;
static uint32_t response_delay_uus    = MASTER_RESP_DLY_UUS;

extern dwt_txconfig_t txconfig_options;

// ─────────────────────────────────────────
//  함수 선언
// ─────────────────────────────────────────
static void send_beacon(void);
static void handle_poll(void);
static void handle_report(uint16_t data_len);

static inline uint16_t read_u16_le(const uint8_t *d) {
    return (uint16_t)d[0] | ((uint16_t)d[1] << 8);
}
static inline void write_u16_le(uint8_t *d, uint16_t v) {
    d[0] = (uint8_t)v;
    d[1] = (uint8_t)(v >> 8);
}

// ═════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════
void setup()
{
    UART_init();

    /* One binary for both anchors. Sample once at boot. */
    pinMode(ROLE_SELECT_PIN, INPUT_PULLUP);
    delay(10);
    is_master = digitalRead(ROLE_SELECT_PIN) != LOW;
    anchor_id = is_master ? MASTER_ANCHOR_ID : SLAVE_ANCHOR_ID;
    response_delay_uus = is_master ? MASTER_RESP_DLY_UUS : SLAVE_RESP_DLY_UUS;

    // ── ESP32-P4 통신용 UART2 초기화 ────
    if (is_master) {
        Serial2.begin(UART_P4_BAUD, SERIAL_8N1, UART_P4_RX, UART_P4_TX);
    }

    // ── Beacon/Response 프레임 초기화 ───
    tx_resp_msg[7] = (uint8_t)(anchor_id);
    tx_resp_msg[8] = (uint8_t)(anchor_id >> 8);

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

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.printf("[%s] role=%s side=%s id=0x%04X GPIO25=%s delay=%luus\n",
                  is_master ? "A0" : "A1",
                  is_master ? "MASTER" : "SLAVE",
                  is_master ? "LEFT" : "RIGHT",
                  anchor_id,
                  is_master ? "OPEN" : "GND",
                  (unsigned long)response_delay_uus);
}

// ═════════════════════════════════════════
//  LOOP
// ═════════════════════════════════════════
void loop()
{
    if (millis() - last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS) {
        last_heartbeat_ms = millis();
        Serial.printf(
            "[%s] alive uptime=%lus beacon=%lu poll=%lu report=%lu tx_fail=%lu beacon_fail=%lu\n",
            is_master ? "A0" : "A1",
            (unsigned long)(millis() / 1000),
            (unsigned long)beacon_tx_count,
            (unsigned long)poll_rx_count,
            (unsigned long)report_rx_count,
            (unsigned long)delayed_tx_fail_count,
            (unsigned long)beacon_tx_fail_count);
    }

    // ── 일정 주기로 Beacon 송신 (A0만) ──
    if (is_master &&
        millis() > BEACON_START_DELAY_MS &&
        millis() - last_beacon_tx_ms >= TDMA_FRAME_MS)
    {
        send_beacon();
    }

    // ── UWB 수신 대기 ───────────────────
    dwt_setrxtimeout(20 * 1000UL);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)));

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        last_rx_ts = get_rx_timestamp_u64();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        uint16_t data_len  = frame_len - FCS_LEN;

        if (data_len > 0 && data_len <= sizeof(rx_buffer)) {
            dwt_readrxdata(rx_buffer, data_len, 0);
            if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID) return;

            uint8_t func = rx_buffer[9];
            if      (func == FUNC_POLL)   handle_poll();
            else if (is_master && func == FUNC_REPORT) handle_report(data_len);
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }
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

    if (dwt_starttx(DWT_START_TX_IMMEDIATE) == DWT_SUCCESS) {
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
}

// ═════════════════════════════════════════
//  UWB: Tag Poll 수신 → 지연 응답
// ═════════════════════════════════════════
static void handle_poll()
{
    poll_rx_count++;
    poll_rx_ts = last_rx_ts;
    uint32_t resp_tx_time =
        (poll_rx_ts + ((uint64_t)response_delay_uus * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(resp_tx_time);
    resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    // 목적지: Tag ID (Poll 프레임의 src)
    tx_resp_msg[2] = rx_buffer[2];
    tx_resp_msg[3] = rx_buffer[3];
    tx_resp_msg[4] = rx_buffer[4];
    tx_resp_msg[5] = rx_buffer[7];
    tx_resp_msg[6] = rx_buffer[8];

    resp_msg_set_ts(&tx_resp_msg[RESP_POLL_RX_TS_IDX], poll_rx_ts);
    resp_msg_set_ts(&tx_resp_msg[RESP_TX_TS_IDX],      resp_tx_ts);

    dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
    dwt_writetxfctrl(sizeof(tx_resp_msg), 0, 1);

    int ret = dwt_starttx(DWT_START_TX_DELAYED);
    if (ret == DWT_SUCCESS) {
        while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK));
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    } else {
        delayed_tx_fail_count++;
        dwt_write32bitreg(SYS_STATUS_ID,
            SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR | SYS_STATUS_TXFRS_BIT_MASK);
    }
}

// ═════════════════════════════════════════
//  UWB: Tag Report 수신 → 거리 추출 → 모터 제어
// ═════════════════════════════════════════
static void handle_report(uint16_t data_len)
{
    // 최소 길이 검사: base(10) + mask(1) + 2앵커×2바이트 = 15
    if (data_len < REPORT_RANGE_IDX + MAX_ANCHORS * 2) return;

    report_rx_count++;

    uint8_t  report_mask = rx_buffer[REPORT_MASK_IDX];
    int16_t  d_left      = (int16_t)read_u16_le(&rx_buffer[REPORT_RANGE_IDX + 0 * 2]); // A0
    int16_t  d_right     = (int16_t)read_u16_le(&rx_buffer[REPORT_RANGE_IDX + 1 * 2]); // A1

    Serial.printf("[A0] d_L=%3d cm  d_R=%3d cm  mask=0x%02X\n",
                  d_left, d_right, report_mask);

    // ESP32-P4로 UART 전송: "D,{d_left},{d_right},{mask}\n"
    Serial2.printf("D,%d,%d,%d\n", d_left, d_right, (int)report_mask);
}


