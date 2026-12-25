#include "../main/espnow/tag_remote_protocol.h"

#include <assert.h>
#include <stdio.h>

using namespace TagRemoteProtocol;

template <typename Packet>
static bool decodePacket(Packet packet, Sample &sample)
{
    packet.crc16 = packetCrc(packet);
    return decode(reinterpret_cast<const uint8_t *>(&packet), sizeof(packet), sample);
}

int main()
{
    const uint8_t crc_vector[] = "123456789";
    assert(crc16Ccitt(crc_vector, 9) == 0x29B1);
    static_assert(kRelayHeaderSize + sizeof(PacketV1) == 27, "v1 relay size");
    static_assert(kRelayHeaderSize + sizeof(PacketV2) == 31, "v2 relay size");

    PacketV2 v2 = {};
    v2.magic = kMagic;
    v2.sequence = 65535;
    v2.distance_cm[0] = 620;
    v2.distance_cm[1] = 396;
    v2.distance_cm[2] = 623;
    v2.adc0_raw = 1234;
    v2.adc1_raw = 4095;
    v2.version = 2;
    v2.valid_mask = 0x07;
    v2.key_state = 0x31;
    Sample sample;
    assert(decodePacket(v2, sample));
    assert(sample.sequence == 65535 && sample.version == 2);
    assert(sample.distance_cm[0] == 620 && sample.distance_cm[1] == 396);
    assert(sample.distance_cm[2] == 623 && sample.distance_cm[3] == 0);
    assert(sample.valid_mask == 7 && sample.key_state == 0x31);
    assert(sample.adc0_raw == 1234 && sample.adc1_raw == 4095);

    v2.distance_cm[3] = 750;
    v2.valid_mask = 0x0F;
    assert(decodePacket(v2, sample));
    assert(sample.distance_cm[3] == 750 && sample.valid_mask == 15);
    v2.valid_mask = 0;
    assert(decodePacket(v2, sample));
    assert(sample.valid_mask == 0 && sample.distance_cm[3] == 750);
    v2.sequence = 0;
    assert(decodePacket(v2, sample) && sample.sequence == 0);

    v2.valid_mask = 0x10;
    assert(!decodePacket(v2, sample));
    v2.valid_mask = 7;
    v2.key_state = 0x40;
    assert(!decodePacket(v2, sample));
    v2.key_state = 0;
    v2.version = 1;
    assert(!decodePacket(v2, sample));
    v2.version = 3;
    assert(!decodePacket(v2, sample));
    v2.version = 2;
    v2.magic = 0;
    assert(!decodePacket(v2, sample));
    v2.magic = kMagic;
    v2.crc16 = packetCrc(v2);
    const auto *bytes = reinterpret_cast<const uint8_t *>(&v2);
    assert(!decode(nullptr, sizeof(v2), sample));
    for (size_t size = 0; size < sizeof(v2); ++size)
        assert(!decode(bytes, size, sample));
    uint8_t corrupt[sizeof(v2) + 1] = {};
    memcpy(corrupt, bytes, sizeof(v2));
    assert(!decode(corrupt, sizeof(corrupt), sample));
    for (size_t i = 0; i < sizeof(v2); ++i) {
        corrupt[i] ^= 1;
        assert(!decode(corrupt, sizeof(v2), sample));
        corrupt[i] ^= 1;
    }

    PacketV1 v1 = {};
    v1.magic = kMagic;
    v1.sequence = 42;
    v1.distance_cm[0] = 111;
    v1.distance_cm[1] = 222;
    v1.adc0_raw = 333;
    v1.adc1_raw = 444;
    v1.version = 1;
    v1.tag_id = 5;
    v1.valid_mask = 3;
    v1.key_state = 0x20;
    assert(decodePacket(v1, sample));
    assert(sample.version == 1 && sample.sequence == 42 && sample.tag_id == 5);
    assert(sample.distance_cm[0] == 111 && sample.distance_cm[1] == 222);
    assert(sample.distance_cm[2] == 0 && sample.distance_cm[3] == 0);
    assert(sample.adc0_raw == 333 && sample.adc1_raw == 444);
    assert(sample.valid_mask == 3 && sample.key_state == 0x20);
    v1.valid_mask = 7;
    assert(!decodePacket(v1, sample));
    v1.valid_mask = 3;
    v1.version = 2;
    assert(!decodePacket(v1, sample));
    puts("tag_remote_protocol: all tests passed");
    PacketV3 v3 = {};
    v3.magic = kMagic;
    v3.version = EZRT_V3_VERSION;
    v3.valid_mask = 7;
    v3.distance_cm[0] = 100;
    v3.distance_cm[1] = 200;
    v3.distance_cm[2] = 300;
    v3.measurement_sequence = 65535;
    v3.measurement_age_ms = 42;
    v3.session_id = 123456;
    v3.key_state = 0x31;
    assert(decodePacket(v3, sample));
    assert(sample.version == 3 && sample.measurement_sequence == 65535);
    assert(sample.measurement_age_ms == 42 && sample.session_id == 123456);
    assert(sample.key_state == 0x31 && sample.valid_mask == 7);
    v3.crc16 = packetCrc(v3);
    assert(ezrt_v3_valid(v3));
    uint8_t v3_bytes[sizeof(v3)];
    memcpy(v3_bytes, &v3, sizeof(v3));
    for (size_t i = 0; i < sizeof(v3); ++i) {
        v3_bytes[i] ^= 1;
        assert(!decode(v3_bytes, sizeof(v3_bytes), sample));
        v3_bytes[i] ^= 1;
    }
    v3.valid_mask = 8;
    assert(!decodePacket(v3, sample));
    v3.valid_mask = 7;
    v3.distance_cm[3] = 1;
    assert(!decodePacket(v3, sample));
    v3.distance_cm[3] = 0;
    v3.key_state = 0x40;
    assert(!decodePacket(v3, sample));
    v3.key_state = 0;
    v3.measurement_age_ms = UINT16_MAX;
    assert(decodePacket(v3, sample) && sample.measurement_age_ms == UINT16_MAX);
    puts("tag_remote_protocol v3: all tests passed");
    PacketV4 v4 = {};
    v4.magic = kMagic;
    v4.version = EZRT_V4_VERSION;
    v4.valid_mask = v4.diagnostic_mask = 7;
    v4.measurement_sequence = 42;
    v4.session_id = 4321;
    v4.measurement_age_ms = 12;
    for (int i = 0; i < 3; ++i) {
        v4.distance_cm[i] = (int16_t)(300+i);
        v4.first_path_cdbm[i] = (int16_t)(-9000+i*100);
        v4.received_cdbm[i] = (int16_t)(-8000+i*100);
    }
    assert(decodePacket(v4, sample));
    assert(sample.version == 4 && sample.diagnostic_mask == 7);
    assert(sample.first_path_cdbm[0] == -9000 && sample.received_cdbm[2] == -7800);
    assert(sample.measurement_sequence == 42 && sample.session_id == 4321);
    assert(sample.measurement_age_ms == 12);
    v4.crc16 = packetCrc(v4);
    assert(ezrt_v4_valid(v4));
    uint8_t v4_bytes[sizeof(v4)+1] = {};
    memcpy(v4_bytes, &v4, sizeof(v4));
    for (size_t i = 0; i < sizeof(v4); ++i) {
        v4_bytes[i] ^= 1;
        assert(!decode(v4_bytes, sizeof(v4), sample));
        v4_bytes[i] ^= 1;
    }
    assert(!decode(v4_bytes, sizeof(v4_bytes), sample));
    for (size_t length = 33; length < sizeof(v4); ++length)
        assert(!decode(v4_bytes, length, sample));
    v4.diagnostic_mask = 8;
    assert(!decodePacket(v4, sample));
    v4.diagnostic_mask = 7;
    v4.valid_mask = 3;
    assert(!decodePacket(v4, sample));
    v4.diagnostic_mask = 0;
    assert(decodePacket(v4, sample) && sample.diagnostic_mask == 0);
    assert(decodePacket(v3, sample) && sample.diagnostic_mask == 0);
    puts("tag_remote_protocol v4: all tests passed");
    PacketV5 v5 = {};
    v5.magic = kMagic;
    v5.version = EZRT_V5_VERSION;
    v5.valid_mask = v5.diagnostic_mask = 7;
    v5.measurement_sequence = 77;
    for (int i = 0; i < 3; ++i) {
        v5.distance_cm[i] = (int16_t)(400+i);
        v5.first_path_cdbm[i] = (int16_t)(-9000+i*100);
        v5.received_cdbm[i] = (int16_t)(-8000+i*100);
        v5.sts_quality[i] = (int16_t)(90+i);
        v5.last_result[i] = (uint8_t)i;
        v5.success[i] = 100+i;
        v5.failure[i] = 10+i;
        v5.timeout[i] = 5+i;
        v5.crc_error[i] = 2+i;
        v5.sts_error[i] = 1+i;
    }
    assert(decodePacket(v5, sample));
    assert(sample.version == EZRT_V5_VERSION && sample.sts_quality[2] == 92);
    assert(sample.last_result[1] == EZRT_DS_RESPONSE_TIMEOUT);
    assert(sample.success[0] == 100 && sample.sts_error[2] == 3);
    v5.crc16 = packetCrc(v5);
    assert(ezrt_v5_valid(v5));
    v5.last_result[0] = 255;
    assert(!decodePacket(v5, sample));
    puts("tag_remote_protocol v5: all tests passed");
}
