#pragma once
#include "tag_remote_v6.h"

#define EZRT_V7_VERSION 7

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t sequence;
    int16_t distance_cm[4];
    uint16_t adc0_raw, adc1_raw, crc16;
    uint8_t version, tag_id, valid_mask, key_state;
    uint16_t measurement_sequence, measurement_age_ms;
    uint32_t session_id;
    uint8_t diagnostic_mask;
    int16_t first_path_cdbm[3], received_cdbm[3], sts_quality[3];
    uint8_t last_result[3];
    uint32_t success[3], failure[3], timeout[3], crc_error[3], sts_error[3];
    uint32_t responder_poll_rx[3], responder_response_tx_ok[3];
    uint32_t responder_response_tx_fail[3], responder_final_rx[3];
    uint32_t responder_result_tx_ok[3], responder_result_tx_fail[3];
    uint16_t responder_rx_good_frame[3], responder_poll_seen[3];
    uint16_t responder_reject_sts[3], responder_reject_length[3];
    uint16_t responder_reject_version[3], responder_reject_destination[3];
    uint16_t responder_reject_peer[3], responder_rx_error[3];
} ezrt_packet_v7_t;

static inline int ezrt_v7_valid(ezrt_packet_v7_t packet)
{
    if (packet.magic != 0x455A5254UL || packet.version != EZRT_V7_VERSION ||
        (packet.valid_mask & ~7U) || (packet.diagnostic_mask & ~7U) ||
        (packet.key_state & ~0x3FU) || packet.distance_cm[3] != 0) return 0;
    const uint16_t expected = packet.crc16;
    packet.crc16 = 0;
    const uint8_t *data = (const uint8_t *)&packet;
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < sizeof(packet); ++i) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = crc & 0x8000 ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc == expected;
}

