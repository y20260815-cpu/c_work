#include "../main/espnow/cir_receiver.h"
#include <cassert>
#include <cstdio>

static cir_relay_t chunk(uint8_t index, uint32_t id = 1)
{
    cir_relay_t f = {};
    f.source_mac[5] = 1;
    auto &p = f.packet;
    p.magic = CIR_MAGIC; p.version = CIR_VERSION; p.frame = CIR_FRAME_RESULT;
    p.session_id = 12; p.capture_id = id; p.raw_cm = 632; p.read_us = 1700;
    p.first_path_raw = 700*64; p.start = 652; p.chunk_index = index;
    for (int i = 0; i < CIR_CHUNK_SAMPLES; ++i) {
        const int absolute = index*CIR_CHUNK_SAMPLES+i;
        const int value = absolute >= 30 && absolute <= 32 ? 100 :
                          absolute == 60 ? 1000 : 10;
        p.samples[i*6] = value & 255;
        p.samples[i*6+1] = value >> 8;
    }
    p.crc16 = cir_crc(p);
    return f;
}

int main()
{
    using Receiver = CirDiagnostics::Receiver;
    auto f = chunk(0);
    cir_packet_t decoded;
    assert(cir_decode(reinterpret_cast<const uint8_t *>(&f.packet),sizeof(f.packet),&decoded));
    assert(!cir_decode(nullptr,sizeof(f.packet),&decoded));
    assert(!cir_decode(reinterpret_cast<const uint8_t *>(&f.packet),sizeof(f.packet)-1,&decoded));
    for (size_t i = 0; i < sizeof(f.packet); ++i) {
        auto corrupted = f;
        reinterpret_cast<uint8_t *>(&corrupted.packet)[i] ^= 1;
        assert(!cir_valid(&corrupted.packet));
    }
    for (int invalid = 0; invalid < 8; ++invalid) {
        auto bad = f;
        switch (invalid) {
        case 0: bad.packet.chunk_index = CIR_CHUNKS; break;
        case 1: bad.packet.start = 900; break;
        case 2: bad.packet.anchor = 3; break;
        case 3: bad.packet.frame = 2; break;
        case 4: bad.packet.first_path_raw = 0; break;
        case 5: bad.packet.raw_cm = 0; break;
        case 6: bad.packet.capture_id = 0; break;
        case 7: bad.packet.read_us = 0; break;
        }
        bad.packet.crc16 = cir_crc(bad.packet);
        assert(!cir_valid(&bad.packet));
    }
    Receiver r;
    for (int i = CIR_CHUNKS-1; i >= 0; --i) {
        const auto c = chunk(i);
        assert(r.accept(c,1000000+(CIR_CHUNKS-i)*1000) ==
            (i == 0 ? Receiver::Event::Complete : Receiver::Event::Pending));
        if (i > 0) assert(r.accept(c,1000000+(CIR_CHUNKS-i)*1000) == Receiver::Event::Duplicate);
    }
    const auto a = r.analyze();
    assert(a.usable && a.noise == 10 && a.peak == 1000);
    assert(a.first_path == 700 && a.peak_index == 712 && a.early_index == 682);
    assert(r.accept(f,1010000) == Receiver::Event::Stale);
    CirDiagnostics::QualityCache cache;
    cache.observe(f.packet,a,1000000);
    assert(cache.reflectionEvidence(0,12,1000000));
    assert(cache.reflectionEvidence(0,12,4000000));
    assert(!cache.reflectionEvidence(0,12,4000001));
    assert(!cache.reflectionEvidence(0,13,1000000));
    assert(!cache.reflectionEvidence(1,12,1000000));
    assert(!cache.reflectionEvidence(0,12,999999));
    f = chunk(0,2);
    assert(r.accept(f,1100000) == Receiver::Event::Pending);
    auto mixed = chunk(1,2);
    mixed.packet.raw_cm++;
    mixed.packet.crc16 = cir_crc(mixed.packet);
    assert(r.accept(mixed,1101000) == Receiver::Event::Conflict);
    assert(r.accept(f,1102000) == Receiver::Event::Stale);
    f = chunk(0,3);
    assert(r.accept(f,1200000) == Receiver::Event::Pending);
    auto conflict = f;
    conflict.packet.samples[0]++;
    conflict.packet.crc16 = cir_crc(conflict.packet);
    assert(r.accept(conflict,1201000) == Receiver::Event::Conflict);
    f = chunk(0,4);
    assert(r.accept(f,1300000) == Receiver::Event::Pending);
    auto source = chunk(1,4);
    source.source_mac[5] = 2;
    assert(r.accept(source,1301000) == Receiver::Event::Conflict);
    assert(!r.expire(3300000));
    assert(r.expire(3300001));
    assert(r.accept(f,3300002) == Receiver::Event::Stale);
    f = chunk(0,5);
    assert(r.accept(f,3400000) == Receiver::Event::Pending);
    assert(r.accept(chunk(1,5),5400001) == Receiver::Event::Stale);
    f = chunk(0,1);
    f.packet.session_id++;
    f.packet.crc16 = cir_crc(f.packet);
    assert(r.accept(f,5500000) == Receiver::Event::Pending);
    const uint8_t minus_one[] = {255,255,255};
    assert(CirDiagnostics::signed18(minus_one) == -1);
    puts("cir_transport: all tests passed");
}
