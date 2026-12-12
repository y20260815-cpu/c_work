/*
 * ============================================================
 *  anchor_robot_slave.ino
 *  역할 : Slave Anchor A1 — 로봇의 오른쪽(Right) 앵커
 *         Tag Poll 수신 → 지연 응답만 수행
 *         (모터 제어 없음, Master A0가 결과를 처리)
 *
 *  하드웨어 : Makerfabs ESP32 UWB DW3000 (A1)
 *  보드 설정 : Arduino IDE → "ESP32 Dev Module"
 *  라이브러리: 레포 Dw3000/ 폴더를 Arduino/libraries/ 에 복사
 * ============================================================
 */

#include "dw3000.h"

// ─────────────────────────────────────────
//  UWB 네트워크 설정
//  ※ ANCHOR_ID만 0xA1 — 나머지는 Master와 동일해야 함
// ─────────────────────────────────────────
#define ANCHOR_ID           0xA1    // ← Slave = 오른쪽 앵커
#define NET_PAN_ID          0xDECA
#define MASTER_ANCHOR_ID    0xA0

#define FUNC_POLL           0xE0
#define FUNC_RESPONSE       0xE1
#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3

#define TDMA_FRAME_MS       1400
#define SLOT_DURATION_MS    150

// 응답 지연: A1 → 7000 us  (2000 + 1 * 5000)
#define AIDX                ((ANCHOR_ID) & 0x0F)   // 1
#define RESP_DLY            (2000 + AIDX * 5000)   // 7000 us

const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

// ─────────────────────────────────────────
//  DW3000 설정 (채널 5, 6.8 Mbps)
//  Master와 완전히 동일해야 통신 가능
// ─────────────────────────────────────────
static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

static uint8_t tx_resp_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0, 0, 0, 0,
    FUNC_RESPONSE,
    0, 0, 0, 0, 0, 0, 0, 0,
    0, 0
};

#define RESP_POLL_RX_TS_IDX  10
#define RESP_TX_TS_IDX       14
#define RX_BUF_LEN           32

static uint8_t  rx_buffer[RX_BUF_LEN];
static uint32_t status_reg = 0;
static uint64_t poll_rx_ts;
static uint64_t resp_tx_ts;
static uint64_t last_rx_ts;
static uint32_t delayed_tx_fail_count = 0;

extern dwt_txconfig_t txconfig_options;

static void handle_poll(void);

static inline uint16_t read_u16_le(const uint8_t *d) {
    return (uint16_t)d[0] | ((uint16_t)d[1] << 8);
}

// ═════════════════════════════════════════
//  SETUP
// ═════════════════════════════════════════
void setup()
{
    UART_init();

    tx_resp_msg[7] = (uint8_t)(ANCHOR_ID);
    tx_resp_msg[8] = (uint8_t)(ANCHOR_ID >> 8);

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

    Serial.println("[A1] Robot Slave Anchor Ready");
}

// ═════════════════════════════════════════
//  LOOP
// ═════════════════════════════════════════
void loop()
{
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

            // A1은 Poll에만 응답 (Beacon/Report 무시)
            if (rx_buffer[9] == FUNC_POLL) {
                handle_poll();
            }
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }
}

// ═════════════════════════════════════════
//  UWB: Tag Poll 수신 → 지연 응답
// ═════════════════════════════════════════
static void handle_poll()
{
    poll_rx_ts = last_rx_ts;
    uint32_t resp_tx_time =
        (poll_rx_ts + ((uint64_t)RESP_DLY * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(resp_tx_time);
    resp_tx_ts = (((uint64_t)(resp_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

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
