#pragma once
#include "tag_remote_v4.h"

#define EZRT_V5_VERSION 5

enum ezrt_ds_result_t : uint8_t {
    EZRT_DS_OK = 0,
    EZRT_DS_RESPONSE_TIMEOUT = 1,
    EZRT_DS_RESULT_TIMEOUT = 2,
    EZRT_DS_CRC_ERROR = 3,
    EZRT_DS_STS_ERROR = 4,
    EZRT_DS_RX_OTHER_ERROR = 5,
    EZRT_DS_TX_ERROR = 6,
    EZRT_DS_TIMESTAMP_ERROR = 7,
    EZRT_DS_DISTANCE_INVALID = 8,
    EZRT_DS_SLOT_DEADLINE = 9
};

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t sequence;
    int16_t distance_cm[4];
    uint16_t adc0_raw;
    uint16_t adc1_raw;
    uint16_t crc16;
    uint8_t version;
    uint8_t tag_id;
    uint8_t valid_mask;
    uint8_t key_state;
    uint16_t measurement_sequence;
    uint16_t measurement_age_ms;
    uint32_t session_id;
    uint8_t diagnostic_mask;
    int16_t first_path_cdbm[3];
    int16_t received_cdbm[3];
    int16_t sts_quality[3];
    uint8_t last_result[3];
    uint32_t success[3];
    uint32_t failure[3];
    uint32_t timeout[3];
    uint32_t crc_error[3];
    uint32_t sts_error[3];
} ezrt_packet_v5_t;

static inline int ezrt_v5_valid(ezrt_packet_v5_t packet)
{
    if (packet.magic != 0x455A5254UL || packet.version != EZRT_V5_VERSION ||
        (packet.valid_mask & ~7U) || (packet.diagnostic_mask & ~7U) ||
        (packet.diagnostic_mask & ~packet.valid_mask) ||
        (packet.key_state & ~0x3FU) || packet.distance_cm[3] != 0) return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (packet.last_result[i] > EZRT_DS_SLOT_DEADLINE) return 0;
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
