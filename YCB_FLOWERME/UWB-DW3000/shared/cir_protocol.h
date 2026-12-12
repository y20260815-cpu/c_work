#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define CIR_MAGIC 0x455A4349UL
#define CIR_HOST_RX 0x455A434AUL
#define CIR_VERSION 1
#define CIR_FRAME_RESULT 1
#define CIR_SAMPLES 128
#define CIR_CHUNK_SAMPLES 16
#define CIR_CHUNKS (CIR_SAMPLES / CIR_CHUNK_SAMPLES)
#define CIR_ACCUMULATOR_SAMPLES 1016

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t version;
    uint8_t frame;
    uint8_t tag_id;
    uint8_t anchor;
    uint32_t session_id;
    uint32_t capture_id;
    uint32_t captured_ms;
    uint32_t read_us;
    uint32_t peak_raw;
    int16_t raw_cm;
    uint16_t first_path_raw;
    uint16_t start;
    uint8_t exchange_sequence;
    uint8_t chunk_index;
    uint16_t crc16;
    uint8_t samples[CIR_CHUNK_SAMPLES * 6];
} cir_packet_t;

typedef struct __attribute__((packed)) {
    uint8_t source_mac[6];
    int8_t rssi;
    cir_packet_t packet;
} cir_relay_t;

static inline uint16_t cir_crc(cir_packet_t packet)
{
    packet.crc16 = 0;
    const uint8_t *bytes = (const uint8_t *)&packet;
    uint16_t crc = 0xffff;
    for (size_t i = 0; i < sizeof(packet); ++i) {
        crc ^= (uint16_t)bytes[i] << 8;
        for (int bit = 0; bit < 8; ++bit)
            crc = crc & 0x8000 ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static inline int cir_valid(const cir_packet_t *p)
{
    return p && p->magic == CIR_MAGIC && p->version == CIR_VERSION &&
        p->frame == CIR_FRAME_RESULT && p->tag_id == 0 && p->anchor < 3 &&
        p->capture_id != 0 && p->chunk_index < CIR_CHUNKS &&
        p->start <= CIR_ACCUMULATOR_SAMPLES-CIR_SAMPLES &&
        (p->first_path_raw >> 6) >= p->start &&
        (p->first_path_raw >> 6) < p->start+CIR_SAMPLES &&
        p->raw_cm > 0 && p->read_us > 0 && p->crc16 == cir_crc(*p);
}

static inline int cir_decode(const uint8_t *data, size_t length, cir_packet_t *packet)
{
    if (!data || !packet || length != sizeof(*packet)) return 0;
    memcpy(packet, data, sizeof(*packet));
    return cir_valid(packet);
}

#if defined(__cplusplus)
static_assert(sizeof(cir_packet_t) == 134, "CIR chunk wire size");
static_assert(sizeof(cir_relay_t) == 141, "CIR hosted envelope size");
#else
_Static_assert(sizeof(cir_packet_t) == 134, "CIR chunk wire size");
_Static_assert(sizeof(cir_relay_t) == 141, "CIR hosted envelope size");
#endif
