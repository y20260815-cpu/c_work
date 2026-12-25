#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "../../../shared/tag_remote_v6.h"

namespace TagRemoteProtocol {
constexpr uint32_t kMagic = 0x455A5254UL;
constexpr uint8_t kVersion = EZRT_V6_VERSION;
constexpr size_t kAnchorSlots = 4;
constexpr size_t kRelayHeaderSize = 7; // MAC[6], signed RSSI

struct __attribute__((packed)) PacketV1 {
    uint32_t magic;
    uint16_t sequence;
    int16_t distance_cm[2];
    uint16_t adc0_raw;
    uint16_t adc1_raw;
    uint16_t crc16;
    uint8_t version;
    uint8_t tag_id;
    uint8_t valid_mask;
    uint8_t key_state;
};

struct __attribute__((packed)) PacketV2 {
    uint32_t magic;
    uint16_t sequence;
    int16_t distance_cm[kAnchorSlots];
    uint16_t adc0_raw;
    uint16_t adc1_raw;
    uint16_t crc16;
    uint8_t version;
    uint8_t tag_id;
    uint8_t valid_mask;
    uint8_t key_state;
};

static_assert(sizeof(PacketV1) == 20, "EZRT v1 size");
static_assert(sizeof(PacketV2) == 24, "EZRT v2 size");
static_assert(offsetof(PacketV2, distance_cm) == 6, "EZRT v2 distance offset");
static_assert(offsetof(PacketV2, adc0_raw) == 14, "EZRT v2 ADC0 offset");
static_assert(offsetof(PacketV2, adc1_raw) == 16, "EZRT v2 ADC1 offset");
static_assert(offsetof(PacketV2, crc16) == 18, "EZRT v2 CRC offset");
static_assert(offsetof(PacketV2, version) == 20, "EZRT v2 version offset");
static_assert(offsetof(PacketV2, tag_id) == 21, "EZRT v2 tag ID offset");
static_assert(offsetof(PacketV2, valid_mask) == 22, "EZRT v2 mask offset");
static_assert(offsetof(PacketV2, key_state) == 23, "EZRT v2 keys offset");

struct Sample {
    uint16_t sequence = 0;
    int16_t distance_cm[kAnchorSlots] = {};
    uint16_t adc0_raw = 0;
    uint16_t adc1_raw = 0;
    uint8_t version = 0;
    uint8_t tag_id = 0;
    uint8_t valid_mask = 0;
    uint8_t key_state = 0;
    uint16_t measurement_sequence = 0;
    uint16_t measurement_age_ms = 0;
    uint32_t session_id = 0;
    uint8_t diagnostic_mask = 0;
    int16_t first_path_cdbm[3] = {};
    int16_t received_cdbm[3] = {};
    int16_t sts_quality[3] = {};
    uint8_t last_result[3] = {};
    uint32_t success[3] = {}, failure[3] = {}, timeout[3] = {};
    uint32_t crc_error[3] = {}, sts_error[3] = {};
    uint32_t responder_poll_rx[3] = {}, responder_response_tx_ok[3] = {};
    uint32_t responder_response_tx_fail[3] = {}, responder_final_rx[3] = {};
    uint32_t responder_result_tx_ok[3] = {}, responder_result_tx_fail[3] = {};
};

using PacketV3 = ezrt_packet_v3_t;
using PacketV4 = ezrt_packet_v4_t;
using PacketV5 = ezrt_packet_v5_t;
using PacketV6 = ezrt_packet_v6_t;
static_assert(sizeof(PacketV4) == 45, "EZRT v4 size");
static_assert(offsetof(PacketV4, diagnostic_mask) == 32, "EZRT v4 diagnostic offset");
static_assert(sizeof(PacketV5) == 114, "EZRT v5 size");
static_assert(sizeof(PacketV3) == 32, "EZRT v3 size");
static_assert(offsetof(PacketV3, measurement_sequence) == 24, "EZRT v3 sequence offset");

inline uint16_t crc16Ccitt(const uint8_t *data, size_t length)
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

template <typename Packet>
inline uint16_t packetCrc(Packet packet)
{
    packet.crc16 = 0;
    return crc16Ccitt(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet));
}

template <typename Packet>
inline bool decodeVersion(const uint8_t *data, uint8_t version,
                          uint8_t anchor_mask, Sample &out)
{
    Packet packet;
    memcpy(&packet, data, sizeof(packet));
    if (packet.magic != kMagic || packet.version != version ||
        (packet.valid_mask & ~anchor_mask) != 0 ||
        (packet.key_state & ~0x3FU) != 0 ||
        packet.crc16 != packetCrc(packet)) {
        return false;
    }

    Sample sample;
    sample.sequence = packet.sequence;
    for (size_t i = 0; i < sizeof(packet.distance_cm) / sizeof(packet.distance_cm[0]); ++i) {
        sample.distance_cm[i] = packet.distance_cm[i];
    }
    sample.adc0_raw = packet.adc0_raw;
    sample.adc1_raw = packet.adc1_raw;
    sample.version = packet.version;
    sample.tag_id = packet.tag_id;
    sample.valid_mask = packet.valid_mask;
    sample.key_state = packet.key_state;
    out = sample;
    return true;
}

inline bool decode(const uint8_t *data, size_t length, Sample &out)
{
    if (!data) return false;
    if (length == sizeof(PacketV1))
        return decodeVersion<PacketV1>(data, 1, 0x03, out);
    if (length == sizeof(PacketV2))
        return decodeVersion<PacketV2>(data, 2, 0x0F, out);
    if (length == sizeof(PacketV3)) {
        PacketV3 packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v3_valid(packet) ||
            !decodeVersion<PacketV3>(data, EZRT_V3_VERSION, 7, out)) return false;
        out.measurement_sequence = packet.measurement_sequence;
        out.measurement_age_ms = packet.measurement_age_ms;
        out.session_id = packet.session_id;
        return true;
    }
    if (length == sizeof(PacketV4)) {
        PacketV4 packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v4_valid(packet) ||
            !decodeVersion<PacketV4>(data, EZRT_V4_VERSION, 7, out)) return false;
        out.measurement_sequence = packet.measurement_sequence;
        out.measurement_age_ms = packet.measurement_age_ms;
        out.session_id = packet.session_id;
        out.diagnostic_mask = packet.diagnostic_mask;
        memcpy(out.first_path_cdbm, packet.first_path_cdbm, sizeof(out.first_path_cdbm));
        memcpy(out.received_cdbm, packet.received_cdbm, sizeof(out.received_cdbm));
        return true;
    }
    if (length == sizeof(PacketV5)) {
        PacketV5 packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v5_valid(packet) ||
            !decodeVersion<PacketV5>(data, EZRT_V5_VERSION, 7, out)) return false;
        out.measurement_sequence = packet.measurement_sequence;
        out.measurement_age_ms = packet.measurement_age_ms;
        out.session_id = packet.session_id;
        out.diagnostic_mask = packet.diagnostic_mask;
        memcpy(out.first_path_cdbm, packet.first_path_cdbm, sizeof(out.first_path_cdbm));
        memcpy(out.received_cdbm, packet.received_cdbm, sizeof(out.received_cdbm));
        memcpy(out.sts_quality, packet.sts_quality, sizeof(out.sts_quality));
        memcpy(out.last_result, packet.last_result, sizeof(out.last_result));
        memcpy(out.success, packet.success, sizeof(out.success));
        memcpy(out.failure, packet.failure, sizeof(out.failure));
        memcpy(out.timeout, packet.timeout, sizeof(out.timeout));
        memcpy(out.crc_error, packet.crc_error, sizeof(out.crc_error));
        memcpy(out.sts_error, packet.sts_error, sizeof(out.sts_error));
        return true;
    }
    if (length == sizeof(PacketV6)) {
        PacketV6 packet;
        memcpy(&packet, data, sizeof(packet));
        if (!ezrt_v6_valid(packet) ||
            !decodeVersion<PacketV6>(data, EZRT_V6_VERSION, 7, out)) return false;
        out.measurement_sequence = packet.measurement_sequence;
        out.measurement_age_ms = packet.measurement_age_ms;
        out.session_id = packet.session_id;
        out.diagnostic_mask = packet.diagnostic_mask;
        memcpy(out.first_path_cdbm, packet.first_path_cdbm, sizeof(out.first_path_cdbm));
        memcpy(out.received_cdbm, packet.received_cdbm, sizeof(out.received_cdbm));
        memcpy(out.sts_quality, packet.sts_quality, sizeof(out.sts_quality));
        memcpy(out.last_result, packet.last_result, sizeof(out.last_result));
        memcpy(out.success, packet.success, sizeof(out.success));
        memcpy(out.failure, packet.failure, sizeof(out.failure));
        memcpy(out.timeout, packet.timeout, sizeof(out.timeout));
        memcpy(out.crc_error, packet.crc_error, sizeof(out.crc_error));
        memcpy(out.sts_error, packet.sts_error, sizeof(out.sts_error));
        memcpy(out.responder_poll_rx, packet.responder_poll_rx, sizeof(out.responder_poll_rx));
        memcpy(out.responder_response_tx_ok, packet.responder_response_tx_ok, sizeof(out.responder_response_tx_ok));
        memcpy(out.responder_response_tx_fail, packet.responder_response_tx_fail, sizeof(out.responder_response_tx_fail));
        memcpy(out.responder_final_rx, packet.responder_final_rx, sizeof(out.responder_final_rx));
        memcpy(out.responder_result_tx_ok, packet.responder_result_tx_ok, sizeof(out.responder_result_tx_ok));
        memcpy(out.responder_result_tx_fail, packet.responder_result_tx_fail, sizeof(out.responder_result_tx_fail));
        return true;
    }
    return false;
}
}
