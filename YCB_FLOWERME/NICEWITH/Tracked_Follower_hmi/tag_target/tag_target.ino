/*
 * DW3000 target tag for the UWB-DW3000 robot system.
 *
 * Protocol:
 *   Tag 0 polls A0/A1/A2 without a TDMA beacon at a 40 ms target period.
 *   Tag sequentially exchanges DS POLL/RESPONSE/FINAL/RESULT with A0/A1/A2.
 *   Anchors must implement shared/tag_ds_twr_protocol.h (no SS fallback).
 *   Serial monitoring shows all three ranges; NA means no valid reply this cycle.
 *   A0 UWB reports keep the existing A0/A1 + ADC format.
 *   ESP-NOW v4 adds per-anchor first-path/total RX power to measurement identity/age.
 *   A3 is reserved: zero distance and valid_mask bit3 clear.
 *   C6/P4 must support v4 before complete positioning resumes.
 */

#include "dw3000.h"
#include <stddef.h>
#include <cmath>
#include "../shared/tag_ds_twr_protocol.h"
#include "../shared/ds_ranging_diagnostics.h"
#include "../shared/uwb_sts.h"
#include "rx_power.h"
#include "range_snapshot.h"
#include "cir_snapshot.h"
#include "../shared/cir_protocol.h"
#include "../shared/tag_remote_v6.h"
#include "esp_system.h"
#include <ArduinoOTA.h>
#include "../ota_password/tag_config.h"

#define TAG_ID              0x0000
#define NET_PAN_ID          0xDECA
#define MASTER_ANCHOR_ID    0x00A0
#define NUM_ANCHORS         3
#define REPORT_NUM_ANCHORS  2
#define CONTROLLER_ANCHOR_MASK 0x03 /* legacy A0 report only */

#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3

#define TDMA_FRAME_MS       100
#define SLOT_DURATION_MS    60
#define TAG_SLOT_DELAY_MS   20
#define BEACON_TIMEOUT_MS   (TDMA_FRAME_MS * 3)
#define RANGE_PERIOD_MS     40
#ifndef TAG_ENABLE_CIR_CAPTURE
#define TAG_ENABLE_CIR_CAPTURE 1
#endif
#if UWB_BEACONLESS
#define RANGE_CYCLE_BUDGET_US (RANGE_PERIOD_MS * 1000UL)
#define RANGE_TARGET_PERIOD_MS RANGE_PERIOD_MS
#else
#define RANGE_CYCLE_BUDGET_US ((SLOT_DURATION_MS - 15) * 1000UL)
#define RANGE_TARGET_PERIOD_MS TDMA_FRAME_MS
#endif
#define RX_SLICE_UUS        20000
#define TX_TIMEOUT_MS       50
#define HEARTBEAT_MS        1000
#define ESPNOW_CHANNEL      1
#define ESPNOW_PERIOD_MS    75
#define BUTTON_DEBOUNCE_MS  20
#define RANGE_VALID_MS      300
#define REMOTE_MAGIC        0x455A5254UL
#define REMOTE_VERSION      EZRT_V6_VERSION
#define REMOTE_ANCHOR_SLOTS 4
#define FOLLOW_STATUS_MAGIC 0x455A4653UL
#define FOLLOW_STATUS_TIMEOUT_MS 300

#define TX_ANT_DLY          16385
#define RX_ANT_DLY          16385

#define REPORT_MASK_IDX     10
#define REPORT_RANGE_IDX    11
#define REPORT_ADC0_IDX     15
#define REPORT_ADC1_IDX     17
#define BEACON_SEQ_IDX      10
#define BEACON_FRAME_IDX    11
#define BEACON_SLOT_IDX     13
#define RX_BUF_LEN          128

static const uint8_t PIN_RST = DW3000_PIN_RST;
static const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
static const uint8_t PIN_SS  = DW3000_PIN_CS;
// Active-HIGH status LEDs (GPIO -> series resistor -> LED -> GND).
// GPIO22/32 are output-capable and do not overlap DW3000, buttons, or ADCs.
static const uint8_t PIN_LED_FOLLOW   = 22;
static const uint8_t PIN_LED_UWB_FAIL = 32;

static dwt_config_t uwb_config = {
    5, DWT_PLEN_1024, DWT_PAC32, 9, 9,
    3, DWT_BR_850K, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (1024 + 1 + 8 - 32), UWB_STS_MODE, DWT_STS_LEN_128, DWT_PDOA_M0
};

static uint8_t tx_report[] = {
    0x41, 0x88, 0,
    0, 0, 0xFF, 0xFF, 0, 0,
    FUNC_REPORT,
    0,
    0, 0,
    0, 0,
    0, 0,
    0, 0,
    0, 0  // Space for the two-byte hardware-generated FCS.
};

static uint8_t rx_buffer[RX_BUF_LEN];
static uint32_t last_rx_status = 0;
static bool last_rx_sts_good = true;
static int16_t last_rx_sts_quality = 0;
static uint8_t last_rx_result = EZRT_DS_RX_OTHER_ERROR;
static uint32_t idle_rx_ok_count = 0, idle_rx_err_count = 0, idle_rx_to_count = 0, idle_rx_sts_bad_count = 0;
static int16_t ranges_cm[NUM_ANCHORS] = {};
static uint8_t response_mask = 0;
static uint32_t range_received_ms[NUM_ANCHORS] = {};
static RangeSnapshot published_ranges;
static uint8_t published_diagnostic_mask = 0;
static int16_t published_first_path_cdbm[NUM_ANCHORS] = {};
static int16_t published_received_cdbm[NUM_ANCHORS] = {};
static uint8_t sequence_number = 0;
static uint8_t last_beacon_sequence = 0;
static uint32_t last_beacon_ms = 0;
static uint32_t slot_due_ms = 0;
static uint32_t last_heartbeat_ms = 0;
static uint32_t beacon_count = 0;
static uint32_t ranging_count = 0;
static uint32_t report_count = 0;
static bool synchronized = false;
static bool slot_pending = false;

// Forward, reverse, left, right, follow toggle, vacuum toggle. Active LOW.
static const uint8_t button_pins[6] = {13, 25, 26, 21, 33, 14};
// ADC1 pins avoid the ESP32 ADC2/Wi-Fi conflict. Both pins are input-only.
static const uint8_t adc_pins[2] = {35, 36};
static uint16_t adc_raw[2] = {0, 0};
static uint8_t button_raw = 0;
static uint8_t button_state = 0;
static uint32_t button_changed_ms = 0;
static uint32_t last_espnow_ms = 0;
static uint16_t remote_sequence = 0;
static volatile bool controller_follow_enabled = false;
static volatile uint32_t last_follow_status_ms = 0;
static portMUX_TYPE calibration_lock = portMUX_INITIALIZER_UNLOCKED;
static ac_packet_t calibration_pending = {};
static bool calibration_pending_ready = false;
static ac_packet_t calibration_active = {}, calibration_cached = {};
static bool calibration_busy = false;
static uint32_t calibration_started_ms = 0, calibration_last_tx_ms = 0;
static uint32_t ds_success[NUM_ANCHORS] = {}, ds_failure[NUM_ANCHORS] = {};
static uint32_t ds_timeout[NUM_ANCHORS] = {}, ds_crc_error[NUM_ANCHORS] = {};
static uint32_t ds_sts_error[NUM_ANCHORS] = {};
static uint8_t published_ds_result[NUM_ANCHORS] = {};
static int16_t published_sts_quality[NUM_ANCHORS] = {};
static ds_responder_counters_t responder_counters[NUM_ANCHORS] = {};
static bool ranging_active = false;
struct RangingDiagnostic {
    uint32_t start_us = 0, elapsed_us = 0;
    bool success = false;
    const char *stage = "NOT_STARTED";
    const char *tx_error = "NONE";
    int16_t raw_cm = 0;
    uint8_t result = EZRT_DS_RX_OTHER_ERROR;
    DsExchangeDiagnostic exchange;
    uint8_t response_dgc = 0, result_dgc = 0;
};

struct CirSnapshot {
    uint8_t bytes[TagCir::kBytes] = {};
    uint32_t id = 0, captured_ms = 0, read_us = 0;
    uint16_t start = 0, fp_raw = 0, peer = 0, offset = 0;
    uint32_t peak_raw = 0;
    int16_t raw_cm = 0;
    uint8_t sequence = 0, stage = 0;
    uint8_t radio_chunk = 0;
    bool radio_pending = false;
    bool pending = false;
};
static CirSnapshot cir_snapshot;
static uint32_t cir_last_attempt_ms = 0, cir_record_id = 0, cir_skipped = 0;
static uint32_t cir_invalid_fp = 0, cir_invalid_reported = 0;
static uint8_t cir_next_anchor = 0;
static uint8_t read_buttons(void);
static void service_cir_radio();

static void capture_cir(int index, const RangingDiagnostic &diagnostic)
{
    const uint32_t now = millis();
    if (index != cir_next_anchor || now-cir_last_attempt_ms < 1000) return;
    cir_last_attempt_ms = now;
    cir_next_anchor = (cir_next_anchor+1)%NUM_ANCHORS;
    if (cir_snapshot.pending || cir_snapshot.radio_pending) {
        ++cir_skipped;
        return;
    }
    uint16_t start = 0;
    if (!diagnostic.exchange.second_rx.captured ||
        !TagCir::window(diagnostic.exchange.second_rx.first_path, start)) {
        ++cir_invalid_fp;
        return;
    }
    auto &c = cir_snapshot;
    c.start = start;
    c.fp_raw = diagnostic.exchange.second_rx.first_path;
    c.peak_raw = diagnostic.exchange.second_rx.peak;
    c.peer = diagnostic.exchange.peer;
    c.sequence = diagnostic.exchange.sequence;
    c.raw_cm = diagnostic.raw_cm;
    c.captured_ms = now;
    c.id = ++cir_record_id;
    const uint32_t started = micros();
    dwt_readaccdata(c.bytes, sizeof(c.bytes), start);
    c.read_us = micros()-started;
    c.offset = c.stage = 0;
    c.pending = true;
    c.radio_pending = true;
    c.radio_chunk = 0;
}

static void service_cir_output()
{
    auto &c = cir_snapshot;
    if (ranging_active) return;
    char line[128];
    if (cir_invalid_reported != cir_invalid_fp) {
        const int length = snprintf(line,sizeof(line),
            "[CIR_ERROR] reason=INVALID_FP count=%lu\n",(unsigned long)cir_invalid_fp);
        if (length > 0 && size_t(length) < sizeof(line) &&
            Serial.availableForWrite() >= length) {
            Serial.write((const uint8_t *)line,size_t(length));
            cir_invalid_reported = cir_invalid_fp;
        }
        return;
    }
    if (!c.pending) return;
    int length = 0;
    if (c.stage == 0) {
        length = snprintf(line, sizeof(line),
            "[CIR_BEGIN] id=%lu peer=%04X seq=%u frame=RESULT raw_cm=%d ms=%lu\n",
            (unsigned long)c.id,c.peer,c.sequence,c.raw_cm,(unsigned long)c.captured_ms);
    } else if (c.stage == 1) {
        length = snprintf(line, sizeof(line),
            "[CIR_META] id=%lu start=%u count=%u fp_raw=%u peak_raw=%lu read_us=%lu skipped=%lu\n",
            (unsigned long)c.id,c.start,TagCir::kSamples,c.fp_raw,
            (unsigned long)c.peak_raw,(unsigned long)c.read_us,(unsigned long)cir_skipped);
    } else if (c.offset < TagCir::kSamples) {
        length = TagCir::formatData(line,sizeof(line),c.id,c.offset,
            c.bytes+1+c.offset*6,4);
    } else {
        length = snprintf(line,sizeof(line),"[CIR_END] id=%lu\n",(unsigned long)c.id);
    }
    if (length <= 0 || size_t(length) >= sizeof(line)) {
        c.pending = false;
        Serial.println("[CIR_ERROR] reason=OUTPUT_FORMAT");
        return;
    }
    if (Serial.availableForWrite() < length) return;
    const size_t written = Serial.write((const uint8_t *)line,size_t(length));
    if (written != size_t(length)) {
        c.pending = false;
        Serial.println("[CIR_ERROR] reason=OUTPUT_SHORT_WRITE");
        return;
    }
    if (c.stage < 2) ++c.stage;
    else if (c.offset < TagCir::kSamples) c.offset += 4;
    else c.pending = false;
}
static const char *last_uwb_tx_error = "NONE";
static uint32_t cycle_rx_software_timeouts = 0;
static uint32_t cycle_button_events = 0;
static int cycle_remote_send_error = ESP_OK;
static bool ota_ready = false;
static bool ota_active = false;

using TagRemotePacket = ezrt_packet_v6_t;
static uint32_t remote_session_id = 0;

struct __attribute__((packed)) FollowStatusPacket {
    uint32_t magic;
    uint16_t sequence;
    uint8_t flags;
    uint16_t crc16;
};

// V5 preserves the v4 prefix; CRC covers the complete diagnostic packet.
static_assert(NUM_ANCHORS <= REMOTE_ANCHOR_SLOTS, "Active anchors must fit the remote packet");
static_assert(sizeof(TagRemotePacket) == 186, "EZRT v6 packet size");
static_assert(offsetof(TagRemotePacket, distance_cm) == 6, "EZRT v2 distance offset");
static_assert(offsetof(TagRemotePacket, adc0_raw) == 14, "EZRT v2 ADC0 offset");
static_assert(offsetof(TagRemotePacket, adc1_raw) == 16, "EZRT v2 ADC1 offset");
static_assert(offsetof(TagRemotePacket, crc16) == 18, "EZRT v2 CRC offset");
static_assert(offsetof(TagRemotePacket, version) == 20, "EZRT v2 version offset");
static_assert(offsetof(TagRemotePacket, tag_id) == 21, "EZRT v2 tag ID offset");
static_assert(offsetof(TagRemotePacket, valid_mask) == 22, "EZRT v2 valid mask offset");
static_assert(offsetof(TagRemotePacket, key_state) == 23, "EZRT v2 key state offset");
static_assert(sizeof(FollowStatusPacket) == 9, "FOLLOW status packet must stay packed at 9 bytes");

static const uint8_t espnow_broadcast_mac[6] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF
};

static void service_cir_radio()
{
    auto &c = cir_snapshot;
    static uint32_t last_sent_ms = 0;
    const uint32_t now = millis();
    if (!c.radio_pending || ranging_active || calibration_busy ||
        now-last_sent_ms < 20 || button_state || read_buttons()) return;
    if (now-c.captured_ms > 1500) {
        c.radio_pending = false;
        Serial.printf("[CIR_ERROR] id=%lu reason=RADIO_EXPIRED\n",(unsigned long)c.id);
        return;
    }
    cir_packet_t p = {};
    p.magic = CIR_MAGIC;
    p.version = CIR_VERSION;
    p.frame = CIR_FRAME_RESULT;
    p.anchor = c.peer-0xA0;
    p.session_id = remote_session_id;
    p.capture_id = c.id;
    p.captured_ms = c.captured_ms;
    p.read_us = c.read_us;
    p.peak_raw = c.peak_raw;
    p.raw_cm = c.raw_cm;
    p.first_path_raw = c.fp_raw;
    p.start = c.start;
    p.exchange_sequence = c.sequence;
    p.chunk_index = c.radio_chunk;
    memcpy(p.samples,c.bytes+1+c.radio_chunk*sizeof(p.samples),sizeof(p.samples));
    p.crc16 = cir_crc(p);
    const esp_err_t err = esp_now_send(espnow_broadcast_mac,(const uint8_t *)&p,sizeof(p));
    last_sent_ms = now;
    if (err != ESP_OK) {
        c.radio_pending = false;
        Serial.printf("[CIR_ERROR] id=%lu reason=RADIO_SEND code=%d\n",
                      (unsigned long)c.id,(int)err);
    } else if (++c.radio_chunk == CIR_CHUNKS) {
        c.radio_pending = false;
    }
}

extern dwt_txconfig_t txconfig_options;

static inline uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static inline void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static inline bool time_reached(uint32_t now, uint32_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

static uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFF;
    while (length--) {
        crc ^= (uint16_t)(*data++) << 8;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t current_valid_mask(uint32_t now)
{
    return published_ranges.valid_mask(now, RANGE_VALID_MS);
}

static void update_status_leds(uint32_t now)
{
    const bool follow_status_fresh =
        now - last_follow_status_ms <= FOLLOW_STATUS_TIMEOUT_MS;
    digitalWrite(PIN_LED_FOLLOW,
                 follow_status_fresh && controller_follow_enabled ? HIGH : LOW);
    // All three ranges are required for P4 localization.
    digitalWrite(PIN_LED_UWB_FAIL,
                 (current_valid_mask(now) & 7) == 7 ? LOW : HIGH);
}

static void receive_controller_status(const uint8_t *, const uint8_t *data, int length)
{
    ac_packet_t request;
    if (ac_decode(data, length, &request) && request.type == AC_REQUEST) {
        portENTER_CRITICAL(&calibration_lock);
        calibration_pending = request;
        calibration_pending_ready = true;
        portEXIT_CRITICAL(&calibration_lock);
        return;
    }
    if (!data || length != sizeof(FollowStatusPacket)) return;

    FollowStatusPacket status;
    memcpy(&status, data, sizeof(status));
    const uint16_t received_crc = status.crc16;
    status.crc16 = 0;
    if (status.magic != FOLLOW_STATUS_MAGIC ||
        received_crc != crc16_ccitt((const uint8_t *)&status, sizeof(status))) {
        return;
    }
    controller_follow_enabled = (status.flags & 0x01) != 0;
    last_follow_status_ms = millis();
}

static void send_remote_packet(const char *reason)
{
    adc_raw[0] = (uint16_t)analogRead(adc_pins[0]);
    adc_raw[1] = (uint16_t)analogRead(adc_pins[1]);
    TagRemotePacket packet = {};
    packet.magic = REMOTE_MAGIC;
    packet.sequence = remote_sequence++;
    for (int i = 0; i < NUM_ANCHORS; ++i) {
        packet.distance_cm[i] = published_ranges.distance_cm[i];
    }
    packet.adc0_raw = adc_raw[0];
    packet.adc1_raw = adc_raw[1];
    packet.version = REMOTE_VERSION;
    packet.tag_id = (uint8_t)TAG_ID;
    packet.valid_mask = current_valid_mask(millis());
    packet.key_state = button_state & 0x3F;
    packet.measurement_sequence = published_ranges.sequence;
    packet.measurement_age_ms = published_ranges.age_ms(millis());
    packet.session_id = remote_session_id;
    packet.diagnostic_mask = published_diagnostic_mask & packet.valid_mask;
    for (int i = 0; i < NUM_ANCHORS; ++i) {
        packet.first_path_cdbm[i] = published_first_path_cdbm[i];
        packet.received_cdbm[i] = published_received_cdbm[i];
        packet.sts_quality[i] = published_sts_quality[i];
        packet.last_result[i] = published_ds_result[i];
        packet.success[i] = ds_success[i];
        packet.failure[i] = ds_failure[i];
        packet.timeout[i] = ds_timeout[i];
        packet.crc_error[i] = ds_crc_error[i];
        packet.sts_error[i] = ds_sts_error[i];
        packet.responder_poll_rx[i] = responder_counters[i].poll_rx;
        packet.responder_response_tx_ok[i] = responder_counters[i].response_tx_ok;
        packet.responder_response_tx_fail[i] = responder_counters[i].response_tx_fail;
        packet.responder_final_rx[i] = responder_counters[i].final_rx;
        packet.responder_result_tx_ok[i] = responder_counters[i].result_tx_ok;
        packet.responder_result_tx_fail[i] = responder_counters[i].result_tx_fail;
    }
    packet.crc16 = crc16_ccitt((const uint8_t *)&packet, sizeof(packet));

    const esp_err_t err = esp_now_send(espnow_broadcast_mac,
                                       (const uint8_t *)&packet,
                                       sizeof(packet));
    if (err != ESP_OK) {
        if (ranging_active) cycle_remote_send_error = (int)err;
        else Serial.printf("[TAG0] ESP-NOW send failed: %d\n", (int)err);
    } else if (reason && !ranging_active) {
        Serial.printf("[TAG0] ESP-NOW v%u %s seq=%u keys=0x%02X A0=%d A1=%d A2=%d A3=%d ADC=%u/%u valid=0x%02X\n",
                      packet.version,
                      reason, packet.sequence, packet.key_state,
                      packet.distance_cm[0], packet.distance_cm[1],
                      packet.distance_cm[2], packet.distance_cm[3],
                      packet.adc0_raw, packet.adc1_raw,
                      packet.valid_mask);
    }
}

static void initialize_espnow(void)
{
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(false);
    WiFi.disconnect();
    WiFi.setHostname("uwb-tag");
    WiFi.begin(TAG_WIFI_SSID, TAG_WIFI_PASSWORD, ESPNOW_CHANNEL);
    const uint32_t started = millis();
    while (WiFi.status() != WL_CONNECTED && millis()-started < 10000) delay(20);
    if (WiFi.status() != WL_CONNECTED) {
        Serial.printf("[OTA] Wi-Fi connection failed status=%d; ESP-NOW only, reboot to retry\n",
                      (int)WiFi.status());
        WiFi.disconnect();
    } else if (WiFi.channel() != ESPNOW_CHANNEL) {
        Serial.printf("[OTA] Wi-Fi channel=%d conflicts with ESP-NOW channel=%d; disconnecting\n",
                      WiFi.channel(), ESPNOW_CHANNEL);
        WiFi.disconnect();
    } else {
        WiFi.setSleep(false);
        ota_ready = true;
    }
    if (!ota_ready)
        ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(receive_controller_status));

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, espnow_broadcast_mac, sizeof(peer.peer_addr));
    peer.channel = ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&peer));
    Serial.printf("[TAG0] ESP-NOW ready MAC=%s channel=%d period=%dms packet=v%u/%uB A3=reserved\n",
                  WiFi.macAddress().c_str(), ESPNOW_CHANNEL, ESPNOW_PERIOD_MS,
                  (unsigned)REMOTE_VERSION, (unsigned)sizeof(TagRemotePacket));
}

static void clear_rx_status(void);
static uint8_t read_buttons(void);

static void initialize_ota()
{
    if (!ota_ready) return;
    ArduinoOTA.setHostname("uwb-tag");
    ArduinoOTA.setPasswordHash(TAG_OTA_PASSWORD_HASH);
    ArduinoOTA.onStart([]() {
        ota_active = true;
        synchronized = false;
        slot_pending = false;
        published_ranges.invalidate();
        button_state = 0;
        send_remote_packet(nullptr);
        dwt_forcetrxoff();
        Serial.println("[OTA] update started; ranging paused, remote released");
    });
    ArduinoOTA.onEnd([]() { Serial.println("[OTA] update complete; rebooting"); });
    ArduinoOTA.onError([](ota_error_t error) {
        Serial.printf("[OTA] error=%u; update failed\n", (unsigned)error);
        if (ota_active) {
            ota_active = false;
            synchronized = false;
            slot_pending = false;
            clear_rx_status();
        }
    });
    ArduinoOTA.begin();
    Serial.printf("[OTA] ready hostname=uwb-tag.local ip=%s port=3232 channel=%d authenticated=1\n",
                  WiFi.localIP().toString().c_str(), WiFi.channel());
}

static void service_ota()
{
    if (!ota_ready) return;
    if (WiFi.status() != WL_CONNECTED || WiFi.channel() != ESPNOW_CHANNEL) {
        Serial.println("[OTA] Wi-Fi lost/channel changed; OTA disabled, reboot to reconnect");
        ArduinoOTA.end();
        ota_ready = false;
        WiFi.disconnect();
        ESP_ERROR_CHECK(esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
        return;
    }
    const bool follow = millis()-last_follow_status_ms <= FOLLOW_STATUS_TIMEOUT_MS &&
                        controller_follow_enabled;
    if (follow || read_buttons() != 0 || calibration_busy || ranging_active) return;
    ArduinoOTA.handle();
    // Some ArduinoOTA transport exits do not invoke its error callback.
    if (ota_active) {
        Serial.println("[OTA] transfer returned without reboot; resuming after a new beacon");
        ota_active = false;
        synchronized = false;
        slot_pending = false;
        clear_rx_status();
    }
}

static uint8_t read_buttons(void)
{
    uint8_t bits = 0;
    for (int i = 0; i < 6; ++i) {
        if (digitalRead(button_pins[i]) == LOW) bits |= (uint8_t)(1U << i);
    }
    return bits;
}

static void service_remote(void)
{
    const uint32_t now = millis();
    const uint8_t raw = read_buttons();
    if (raw != button_raw) {
        button_raw = raw;
        button_changed_ms = now;
    }
    if (button_state != button_raw && now - button_changed_ms >= BUTTON_DEBOUNCE_MS) {
        button_state = button_raw;
        if (ranging_active) ++cycle_button_events;
        send_remote_packet("button-event");
        last_espnow_ms = now;
    }
    if (!ranging_active && now - last_espnow_ms >= ESPNOW_PERIOD_MS) {
        last_espnow_ms = now;
        send_remote_packet(nullptr);
    }
}

static void clear_rx_status(void)
{
    dwt_write32bitreg(SYS_STATUS_ID,
        SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
}

static void initialize_frame_addresses(void)
{
    tx_report[3] = (uint8_t)NET_PAN_ID;
    tx_report[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_report[7] = (uint8_t)TAG_ID;
    tx_report[8] = (uint8_t)(TAG_ID >> 8);
}

static bool receive_frame(uint32_t timeout_uus, uint16_t *data_len, bool start_receiver = true)
{
    last_rx_result = EZRT_DS_RX_OTHER_ERROR;
    if (start_receiver) {
        dwt_setrxtimeout(timeout_uus);
        uwb_rxenable(DWT_START_RX_IMMEDIATE);
    }

    uint32_t status;
    const uint32_t wait_started = millis();
    do {
        status = dwt_read32bitreg(SYS_STATUS_ID);
        if (millis() - wait_started > 30) {
            dwt_forcetrxoff();
            clear_rx_status();
            if (ranging_active) ++cycle_rx_software_timeouts;
            else Serial.println("[TAG0] RX software timeout");
            last_rx_result = EZRT_DS_RESPONSE_TIMEOUT;
            return false;
        }
    } while (!(status &
        (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)));

    if (!(status & SYS_STATUS_RXFCG_BIT_MASK)) {
        if (!ranging_active) {
            if (status & SYS_STATUS_ALL_RX_ERR) ++idle_rx_err_count;
            else ++idle_rx_to_count;
        }
        if (status & SYS_STATUS_RXFCE_BIT_MASK) last_rx_result = EZRT_DS_CRC_ERROR;
        else if (status & (SYS_STATUS_CPERR_BIT_MASK | SYS_STATUS_CIAERR_BIT_MASK))
            last_rx_result = EZRT_DS_STS_ERROR;
        else if (status & SYS_STATUS_ALL_RX_TO) last_rx_result = EZRT_DS_RESPONSE_TIMEOUT;
        else last_rx_result = EZRT_DS_RX_OTHER_ERROR;
        clear_rx_status();
        return false;
    }

    last_rx_status = status;
    last_rx_sts_good = uwb_sts_good(&last_rx_sts_quality);
    last_rx_result = last_rx_sts_good ? EZRT_DS_OK : EZRT_DS_STS_ERROR;
    if (!ranging_active) { ++idle_rx_ok_count; if (!last_rx_sts_good) ++idle_rx_sts_bad_count; }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (frame_len <= FCS_LEN) {
        return false;
    }

    *data_len = (uint16_t)(frame_len - FCS_LEN);
    if (*data_len > sizeof(rx_buffer)) {
        return false;
    }
    dwt_readrxdata(rx_buffer, *data_len, 0);
    return true;
}

static bool valid_common_header(uint16_t data_len)
{
    return data_len >= 10 &&
           read_u16_le(&rx_buffer[3]) == NET_PAN_ID;
}

static void process_beacon(uint16_t data_len)
{
    if (data_len < BEACON_SLOT_IDX + 2 || !valid_common_header(data_len)) {
        return;
    }
    if (read_u16_le(&rx_buffer[7]) != MASTER_ANCHOR_ID ||
        rx_buffer[9] != FUNC_BEACON) {
        return;
    }
    if (read_u16_le(&rx_buffer[BEACON_FRAME_IDX]) != TDMA_FRAME_MS ||
        read_u16_le(&rx_buffer[BEACON_SLOT_IDX]) != SLOT_DURATION_MS) {
        return;
    }

    const uint32_t now = millis();
    last_beacon_sequence = rx_buffer[BEACON_SEQ_IDX];
    last_beacon_ms = now;
    slot_due_ms = now + TAG_SLOT_DELAY_MS + ((uint32_t)TAG_ID * SLOT_DURATION_MS);
    synchronized = true;
    slot_pending = true;
    beacon_count++;
}

static bool send_uwb_frame(uint8_t *frame, uint16_t length, int mode)
{
    last_uwb_tx_error = "NONE";
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(length, frame, 0);
    dwt_writetxfctrl(length, 0, 1);
    if (uwb_starttx(mode) != DWT_SUCCESS) {
        last_uwb_tx_error = "TX_START";
        if (!ranging_active) Serial.println("[TAG0] UWB TX start failed");
        return false;
    }
    const uint32_t start = millis();
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (millis() - start > TX_TIMEOUT_MS) {
            dwt_forcetrxoff();
            last_uwb_tx_error = "TX_TIMEOUT";
            if (!ranging_active) Serial.println("[TAG0] UWB TX timeout");
            return false;
        }
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    return true;
}

static void frame_header(uint8_t *frame, uint16_t destination, uint8_t function, uint8_t seq)
{
    frame[0] = 0x41; frame[1] = 0x88; frame[2] = seq;
    write_u16_le(frame+3, NET_PAN_ID);
    write_u16_le(frame+5, destination);
    write_u16_le(frame+7, TAG_ID);
    frame[9] = function;
}

static bool wait_ds(uint8_t function, uint16_t anchor, uint8_t seq,
                    uint8_t timeout_result, uint8_t &failure_result)
{
    failure_result = timeout_result;
    const uint32_t start = micros();
    while (true) {
        const uint32_t elapsed = micros()-start;
        if (elapsed >= DS_RX_TIMEOUT_UUS) break;
        const uint32_t remaining = DS_RX_TIMEOUT_UUS - elapsed;
        if (remaining < 100) break;
        uint16_t length = 0;
        if (!receive_frame(remaining, &length)) {
            if (last_rx_result == EZRT_DS_CRC_ERROR ||
                last_rx_result == EZRT_DS_STS_ERROR ||
                last_rx_result == EZRT_DS_RX_OTHER_ERROR)
                failure_result = last_rx_result;
            continue;
        }
        if (!last_rx_sts_good) { failure_result = EZRT_DS_STS_ERROR; continue; }
        const uint16_t expected_length = function == DS_RESULT ? DS_RESULT_DATA_LEN : DS_DATA_LEN;
        if (length == expected_length && valid_common_header(length) &&
            rx_buffer[2] == seq && rx_buffer[9] == function &&
            read_u16_le(rx_buffer+5) == TAG_ID &&
            read_u16_le(rx_buffer+7) == anchor && rx_buffer[22] == DS_VERSION)
            return true;
    }
    return false;
}

static bool range_ds(int index, RangingDiagnostic &diagnostic)
{
    uint8_t frame[DS_FRAME_LEN] = {};
    const uint16_t anchor = 0xA0 + index;
    const uint8_t seq = sequence_number++;
    auto &exchange = diagnostic.exchange;
    exchange.peer = anchor;
    exchange.sequence = seq;
    frame_header(frame, anchor, DS_POLL, seq);
    frame[22] = DS_VERSION;
    dwt_forcetrxoff(); clear_rx_status();
    diagnostic.stage = "POLL_TX";
    if (!send_uwb_frame(frame, sizeof(frame), DWT_START_TX_IMMEDIATE)) {
        diagnostic.tx_error = last_uwb_tx_error;
        diagnostic.result = EZRT_DS_TX_ERROR;
        return false;
    }
    const uint32_t poll_tx = dwt_readtxtimestamplo32();
    diagnostic.stage = "RESPONSE_RX";
    if (!wait_ds(DS_RESPONSE, anchor, seq, EZRT_DS_RESPONSE_TIMEOUT,
                 diagnostic.result)) return false;
    const uint32_t responder_poll_rx = ac_get32(rx_buffer+10);
    const uint32_t responder_response_tx = ac_get32(rx_buffer+14);
    const uint64_t response_rx = get_rx_timestamp_u64();
    exchange.first_rx = ds_capture_rx(last_rx_status);
    exchange.first_rx.sts_good = last_rx_sts_good;
    exchange.first_rx.sts_quality = last_rx_sts_quality;
    diagnostic.response_dgc = (dwt_read8bitoffsetreg(0x30060,3) >> 4) & 7;
    const uint32_t scheduled = (response_rx + (uint64_t)DS_REPLY_UUS*UUS_TO_DWT_TIME) >> 8;
    const uint32_t final_tx = (uint32_t)(((uint64_t)(scheduled & 0xFFFFFFFEUL) << 8) + TX_ANT_DLY);
    exchange.poll_tx = poll_tx;
    exchange.response_rx = (uint32_t)response_rx;
    exchange.final_tx = final_tx;
    exchange.poll_rx = responder_poll_rx;
    exchange.response_tx = responder_response_tx;
    exchange.scheduled_tx = final_tx;
    frame[9] = DS_FINAL;
    ac_put32(frame+10, poll_tx);
    ac_put32(frame+14, (uint32_t)response_rx);
    ac_put32(frame+18, final_tx);
    dwt_setdelayedtrxtime(scheduled);
    diagnostic.stage = "FINAL_TX";
    if (!send_uwb_frame(frame, sizeof(frame), DWT_START_TX_DELAYED)) {
        diagnostic.tx_error = last_uwb_tx_error;
        diagnostic.result = EZRT_DS_TX_ERROR;
        return false;
    }
    exchange.actual_tx = dwt_readtxtimestamplo32();
    exchange.tx_captured = true;
    diagnostic.stage = "RESULT_RX";
    if (!wait_ds(DS_RESULT, anchor, seq, EZRT_DS_RESULT_TIMEOUT,
                 diagnostic.result)) return false;
    memcpy(&responder_counters[index], rx_buffer + DS_DATA_LEN,
           sizeof(responder_counters[index]));
    exchange.second_rx = ds_capture_rx(last_rx_status);
    exchange.second_rx.sts_good = last_rx_sts_good;
    exchange.second_rx.sts_quality = last_rx_sts_quality;
    diagnostic.result_dgc = (dwt_read8bitoffsetreg(0x30060,3) >> 4) & 7;
    diagnostic.stage = "RESULT_TIMESTAMPS";
    if (ac_get32(rx_buffer+10) != responder_poll_rx ||
        ac_get32(rx_buffer+14) != responder_response_tx) {
        diagnostic.result = EZRT_DS_TIMESTAMP_ERROR;
        return false;
    }
    exchange.final_rx = ac_get32(rx_buffer+18);
    exchange.intervals_captured = true;
    const double distance = ds_distance_cm(poll_tx, (uint32_t)response_rx, final_tx,
        ac_get32(rx_buffer+10), ac_get32(rx_buffer+14), ac_get32(rx_buffer+18));
    diagnostic.stage = "DISTANCE_INVALID";
    if (!std::isfinite(distance) || distance < .5 || distance > 32767) {
        diagnostic.result = EZRT_DS_DISTANCE_INVALID;
        return false;
    }
    const int16_t raw = (int16_t)lround(distance);
    diagnostic.raw_cm = raw;
    ranges_cm[index] = raw;
    range_received_ms[index] = millis();
    response_mask |= (uint8_t)(1U << index);
    diagnostic.stage = "OK";
    diagnostic.result = EZRT_DS_OK;
    diagnostic.success = true;
#if TAG_ENABLE_CIR_CAPTURE
    capture_cir(index, diagnostic);
#endif
    return true;
}

static void relay_calibration(ac_packet_t packet)
{
    ac_seal(&packet);
    const esp_err_t err = esp_now_send(espnow_broadcast_mac, (const uint8_t *)&packet, sizeof(packet));
    if (err != ESP_OK) Serial.printf("[CAL] ESP-NOW send failed: %d\n", (int)err);
}

static void service_calibration()
{
    ac_packet_t request = {};
    portENTER_CRITICAL(&calibration_lock);
    const bool pending = calibration_pending_ready;
    if (pending) { request = calibration_pending; calibration_pending_ready = false; }
    portEXIT_CRITICAL(&calibration_lock);
    if (pending) {
        if (request.request_id == calibration_cached.request_id) {
            relay_calibration(calibration_cached);
        } else if (calibration_busy && request.request_id != calibration_active.request_id) {
            request.type = AC_FAILED; request.error = 3;
            relay_calibration(request);
        } else if (!calibration_busy) {
            calibration_active = request; calibration_busy = true;
            calibration_started_ms = millis(); calibration_last_tx_ms = millis()-500;
            response_mask = 0; slot_pending = false;
            published_ranges.invalidate();
            Serial.printf("[CAL] start request=%lu\n", (unsigned long)request.request_id);
        }
    }
    if (!calibration_busy) return;
    if (millis()-calibration_started_ms >= AC_TIMEOUT_MS-1000) {
        calibration_cached = calibration_active;
        calibration_cached.type = AC_FAILED; calibration_cached.error = 4;
        calibration_busy = false; synchronized = false; slot_pending = false;
        relay_calibration(calibration_cached);
        Serial.println("[CAL] anchor result timeout");
        return;
    }
    if (millis()-calibration_last_tx_ms >= 500) {
        calibration_last_tx_ms = millis();
        uint8_t frame[10+sizeof(ac_packet_t)+FCS_LEN] = {};
        frame_header(frame, MASTER_ANCHOR_ID, AC_UWB_CONTROL, sequence_number++);
        memcpy(frame+10, &calibration_active, sizeof(calibration_active));
        dwt_forcetrxoff(); clear_rx_status();
        if (!send_uwb_frame(frame, sizeof(frame), DWT_START_TX_IMMEDIATE))
            Serial.println("[CAL] control UWB send failed");
    }
}

static void process_calibration(uint16_t length)
{
    if (!calibration_busy || length != 10+sizeof(ac_packet_t) ||
        !valid_common_header(length) || rx_buffer[9] != AC_UWB_CONTROL ||
        read_u16_le(rx_buffer+5) != TAG_ID ||
        read_u16_le(rx_buffer+7) != MASTER_ANCHOR_ID) return;
    ac_packet_t result;
    if (!ac_decode(rx_buffer+10, sizeof(result), &result) ||
        result.request_id != calibration_active.request_id ||
        (result.type != AC_RESULT && result.type != AC_FAILED)) return;
    if (result.type == AC_RESULT &&
        !ac_result_valid_for(&result, ac_requested_pair_mask(&calibration_active))) {
        result.type = AC_FAILED; result.error = 2;
        Serial.println("[CAL] rejected invalid anchor measurement");
    }
    calibration_cached = result; calibration_busy = false;
    synchronized = false; slot_pending = false;
    relay_calibration(result);
    Serial.printf("[CAL] completed type=%u error=%u\n", result.type, result.error);
}

static void send_report(void)
{
    adc_raw[0] = (uint16_t)analogRead(adc_pins[0]);
    adc_raw[1] = (uint16_t)analogRead(adc_pins[1]);
    tx_report[2] = sequence_number++;
    tx_report[REPORT_MASK_IDX] = response_mask & CONTROLLER_ANCHOR_MASK;
    for (int i = 0; i < REPORT_NUM_ANCHORS; ++i) {
        write_u16_le(&tx_report[REPORT_RANGE_IDX + i * 2], (uint16_t)ranges_cm[i]);
    }
    write_u16_le(&tx_report[REPORT_ADC0_IDX], adc_raw[0]);
    write_u16_le(&tx_report[REPORT_ADC1_IDX], adc_raw[1]);

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(sizeof(tx_report), tx_report, 0);
    dwt_writetxfctrl(sizeof(tx_report), 0, 0);
    if (uwb_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) {
        return;
    }

    const uint32_t started = millis();
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (millis() - started >= TX_TIMEOUT_MS) {
            return;
        }
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    report_count++;
}

static void perform_ranging(void)
{
    const uint32_t cycle_start = micros();
    static uint32_t previous_cycle_start_us = 0;
    const uint32_t cycle_interval_us = previous_cycle_start_us ?
        cycle_start - previous_cycle_start_us : 0;
    previous_cycle_start_us = cycle_start;
    RangingDiagnostic diagnostics[NUM_ANCHORS];
    cycle_rx_software_timeouts = cycle_button_events = 0;
    cycle_remote_send_error = ESP_OK;
    ranging_active = true;
    // Preserve last measured distances; response_mask identifies missing replies.
    response_mask = 0;

    /* Rotate the first responder on every cycle.  This separates an
     * anchor-specific RX problem from a deterministic first-slot timing
     * collision without changing the published A0/A1/A2 array indices. */
    const int first_anchor = ranging_count % NUM_ANCHORS;
    for (int slot = 0; slot < NUM_ANCHORS; ++slot) {
        const int i = (first_anchor + slot) % NUM_ANCHORS;
        published_sts_quality[i] = 0;
        diagnostics[i].start_us = micros() - cycle_start;
        if (diagnostics[i].start_us >= RANGE_CYCLE_BUDGET_US) {
            ++ds_failure[i];
            diagnostics[i].stage = "SLOT_DEADLINE";
            diagnostics[i].result = EZRT_DS_SLOT_DEADLINE;
            published_ds_result[i] = diagnostics[i].result;
            continue;
        }
        const uint32_t started = micros();
        if (range_ds(i, diagnostics[i])) ++ds_success[i];
        else {
            ++ds_failure[i];
            if (diagnostics[i].result == EZRT_DS_RESPONSE_TIMEOUT ||
                diagnostics[i].result == EZRT_DS_RESULT_TIMEOUT) ++ds_timeout[i];
            else if (diagnostics[i].result == EZRT_DS_CRC_ERROR) ++ds_crc_error[i];
            else if (diagnostics[i].result == EZRT_DS_STS_ERROR) ++ds_sts_error[i];
        }
        published_ds_result[i] = diagnostics[i].result;
        diagnostics[i].elapsed_us = micros() - started;
        service_remote();
    }

    const uint32_t cycle_elapsed_us = micros() - cycle_start;
    ranging_active = false;
    ranging_count++;
    // Publish only a completed cycle; button/periodic sends during ranging
    // continue to use the previous snapshot with its original sample ages.
    published_ranges.publish(ranges_cm, range_received_ms, response_mask);
    published_diagnostic_mask = 0;
    for (int i = 0; i < NUM_ANCHORS; ++i) {
        const auto &d = diagnostics[i];
        const auto response = tag_rx_power(d.exchange.first_rx, d.response_dgc);
        const auto result = tag_rx_power(d.exchange.second_rx, d.result_dgc);
        if (d.success) {
            published_sts_quality[i] =
                d.exchange.first_rx.sts_quality < d.exchange.second_rx.sts_quality ?
                d.exchange.first_rx.sts_quality : d.exchange.second_rx.sts_quality;
        }
        // Both received frames belong to this completed ranging exchange.
        if (!d.success || !response.valid || !result.valid) continue;
        const auto &worst = response.difference_db >= result.difference_db ? response : result;
        const double fp = std::round(worst.first_path_dbm * 100);
        const double rx = std::round(worst.received_dbm * 100);
        if (fp < INT16_MIN || fp > INT16_MAX || rx < INT16_MIN || rx > INT16_MAX) continue;
        published_first_path_cdbm[i] = (int16_t)fp;
        published_received_cdbm[i] = (int16_t)rx;
        published_diagnostic_mask |= (uint8_t)(1U << i);
    }
    send_remote_packet(nullptr);
    last_espnow_ms = millis();
    /* send_report() (legacy direct-UWB report to A0) is intentionally not
     * called: the real data path to P4 is ESP-NOW (send_remote_packet above).
     * A0 only printed debug text from it, but still paid the DW3000 RX/CPU
     * cost of a ~25 Hz direct frame that A1/A2 never receive, giving A0 a
     * slightly higher ranging-timeout rate than A1/A2. Dropping it equalizes
     * A0's per-cycle workload with A1/A2. */
    static uint32_t last_summary_ms = 0;
    const uint32_t log_now_ms = millis();
    const bool print_summary = log_now_ms-last_summary_ms >= 1000;
    if (print_summary) last_summary_ms = log_now_ms;
    /* The old print_detail block (every 5s) printed 3 anchors x 5 lines of
     * per-exchange DS-TWR timing/RX-power detail via blocking Serial.print().
     * At 115200 baud that is roughly 3 KB of text, ~100-250ms of blocked
     * loop time every single time it fired - long enough to miss a ranging
     * round with all three anchors at once (RangeHistory's 300ms reuse
     * window lapses mid-print), producing a periodic ~5s "A0/A1/A2
     * INCOMPLETE" dropout regardless of distance. It was debug-only output
     * for the DS-TWR bring-up and is not needed for normal operation, so it
     * has been removed; print_summary's single compact line stays. */
    if (print_summary) {
        Serial.printf("[DS_TIMING] measurement=%u target_ms=%u interval_us=%lu cycle_us=%lu budget_us=%lu buttons=%lu rx_sw_timeouts=%lu remote_send_error=%d\n",
            published_ranges.sequence, RANGE_TARGET_PERIOD_MS, (unsigned long)cycle_interval_us,
            (unsigned long)cycle_elapsed_us, (unsigned long)RANGE_CYCLE_BUDGET_US,
            (unsigned long)cycle_button_events,
            (unsigned long)cycle_rx_software_timeouts, cycle_remote_send_error);
        const uint8_t valid_mask = current_valid_mask(millis());
        Serial.printf("[TAG0] beaconless mask=0x%02X", valid_mask);
        for (int i = 0; i < NUM_ANCHORS; ++i) {
            if (valid_mask & (1U << i)) {
                Serial.printf(" A%d=%dcm", i, ranges_cm[i]);
            } else {
                Serial.printf(" A%d=NA", i);
            }
        }
        Serial.println();
    }
}

void setup(void)
{
    UART_init();
    remote_session_id = esp_random();
    initialize_frame_addresses();

    pinMode(PIN_LED_FOLLOW, OUTPUT);
    pinMode(PIN_LED_UWB_FAIL, OUTPUT);
    update_status_leds(millis());

    for (int i = 0; i < 6; ++i) pinMode(button_pins[i], INPUT_PULLUP);
    analogReadResolution(12);
    for (int i = 0; i < 2; ++i) {
        pinMode(adc_pins[i], INPUT);
        analogSetPinAttenuation(adc_pins[i], ADC_11db);
    }
    button_raw = button_state = read_buttons();
    initialize_espnow();

    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);
    dwt_softreset();
    delay(2);

    while (!dwt_checkidlerc()) {
        Serial.println("[TAG0] DW3000 idle check failed");
        delay(1000);
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        Serial.println("[TAG0] DW3000 initialization failed");
        while (true) delay(1000);
    }
    if (dwt_configure(&uwb_config) == DWT_ERROR) {
        Serial.println("[TAG0] DW3000 configuration failed");
        while (true) delay(1000);
    }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
    uwb_sts_init();
    dwt_configuretxrf(&txconfig_options);
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
    clear_rx_status();

#if UWB_BEACONLESS
    Serial.println("[TAG0] DW3000 target ready; beaconless ranging at 25 Hz target");
#else
    Serial.println("[TAG0] DW3000 target ready; waiting for A0 beacon");
#endif
    initialize_ota();
}

void loop(void)
{
    const uint32_t now = millis();

    service_remote();
    service_calibration();
    update_status_leds(now);
    service_cir_output();

#if UWB_BEACONLESS
    // Free-run at a fixed start-to-start period and reserve an occasional RX window for calibration.
    static uint32_t last_listen_ms = 0;
    static uint32_t next_range_due_ms = 0;
    static bool calibration_listen_window = false;
    synchronized = true;
    last_beacon_ms = now;
    if (!calibration_busy && !slot_pending) {
        if (now - last_listen_ms >= 500) {
            last_listen_ms = now;
            calibration_listen_window = true;
        } else if (!calibration_listen_window &&
                   time_reached(now, next_range_due_ms)) {
            slot_pending = true;
            slot_due_ms = now;
        }
    }
#endif

    if (!calibration_busy && synchronized && slot_pending && time_reached(now, slot_due_ms)) {
        slot_pending = false;
#if UWB_BEACONLESS
        next_range_due_ms = millis() + RANGE_PERIOD_MS;
#endif
        perform_ranging();
        service_cir_radio();
        return;
    }
    service_ota();
    service_cir_radio();

#if UWB_BEACONLESS
    if (!calibration_busy && !calibration_listen_window) {
        delay(1);
        return;
    }
#endif

    if (synchronized && now - last_beacon_ms > BEACON_TIMEOUT_MS) {
        synchronized = false;
        slot_pending = false;
        Serial.println("[TAG0] beacon timeout; waiting for resynchronization");
    }

    uint16_t data_len = 0;
    if (receive_frame(RX_SLICE_UUS, &data_len)) {
        process_calibration(data_len);
        if (!calibration_busy) process_beacon(data_len);
    }
#if UWB_BEACONLESS
    calibration_listen_window = false;
#endif

    service_remote();

    if (millis() - last_heartbeat_ms >= HEARTBEAT_MS) {
        last_heartbeat_ms = millis();
        Serial.printf("[TAG0] alive sync=%d beacons=%lu ranges=%lu reports=%lu\n",
                      synchronized ? 1 : 0,
                      (unsigned long)beacon_count,
                      (unsigned long)ranging_count,
                      (unsigned long)report_count);
        Serial.printf("[RXSTAT] idle ok=%lu sts_bad=%lu err=%lu timeout=%lu\n",
            (unsigned long)idle_rx_ok_count, (unsigned long)idle_rx_sts_bad_count,
            (unsigned long)idle_rx_err_count, (unsigned long)idle_rx_to_count);
        Serial.printf("[DS] success=%lu/%lu/%lu failed=%lu/%lu/%lu mode=DS-TWR\n",
            (unsigned long)ds_success[0], (unsigned long)ds_success[1], (unsigned long)ds_success[2],
            (unsigned long)ds_failure[0], (unsigned long)ds_failure[1], (unsigned long)ds_failure[2]);
    }
}
