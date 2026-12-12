#pragma once
#include "tag_remote_v3.h"

#define EZRT_V4_VERSION 4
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
} ezrt_packet_v4_t;

static inline int ezrt_v4_valid(ezrt_packet_v4_t packet)
{
    if (packet.magic != 0x455A5254UL || packet.version != EZRT_V4_VERSION ||
        (packet.valid_mask & ~7U) || (packet.diagnostic_mask & ~7U) ||
        (packet.diagnostic_mask & ~packet.valid_mask) ||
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
