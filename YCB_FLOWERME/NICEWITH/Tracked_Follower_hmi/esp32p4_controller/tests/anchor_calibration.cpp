#include "../../shared/anchor_calibration_protocol.h"
#include "../../shared/tag_ds_twr_protocol.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <initializer_list>

int main()
{
    static_assert(sizeof(ac_packet_t) == 30, "wire size");
    ac_packet_t p = {};
    p.request_id = 123; p.type = AC_REQUEST; ac_seal(&p);
    ac_packet_t decoded;
    assert(ac_decode((const uint8_t *)&p, sizeof(p), &decoded));
    assert(ac_requested_pair_mask(&decoded) == AC_ALL_PAIRS_MASK);
    p.valid_mask = AC_PAIR_01_MASK;
    ac_seal(&p);
    assert(ac_decode((const uint8_t *)&p, sizeof(p), &decoded));
    assert(ac_requested_pair_mask(&decoded) == AC_PAIR_01_MASK);
    assert(!ac_decode((const uint8_t *)&p, sizeof(p)-1, &decoded));
    p.type = AC_RESULT; p.valid_mask = 7;
    for (int i = 0; i < 3; ++i) {
        p.distance_cm[i] = 100; p.samples[i] = 12; p.spread_cm[i] = 5;
    }
    ac_seal(&p);
    assert(ac_result_valid(&p));
    for (size_t i = 0; i < sizeof(p); ++i) {
        auto bad = p; ((uint8_t *)&bad)[i] ^= 1;
        assert(!ac_decode((const uint8_t *)&bad, sizeof(bad), &decoded));
    }
    p.samples[2] = 7; assert(!ac_result_valid(&p));
    p.samples[2] = 12; p.spread_cm[1] = 21; assert(!ac_result_valid(&p));
    p.spread_cm[1] = 20; assert(ac_result_valid(&p));
    p.distance_cm[0] = 201; assert(!ac_result_valid(&p));
    p.distance_cm[0] = 100; p.type = AC_FAILED; assert(!ac_result_valid(&p));
    p.type = AC_RESULT; p.valid_mask = 3; assert(!ac_result_valid(&p));
    p.valid_mask = 7; assert(ac_result_valid(&p));
    // Independent clock rates cancel in symmetric double-sided ranging.
    const uint32_t tof = 200, da = 200000000, db = 210000000;
    assert(std::fabs(ac_tof(db+2*tof, da+2*tof, da, db)-tof) < .001);
    assert(ac_tof(0,0,0,0) < 0);
    ac_packet_t summary = {};
    const uint16_t samples[] = {101,99,100,102,98,101,99,100,150,50,101,100};
    ac_summarize(&summary, 0, samples, 12);
    assert(summary.distance_cm[0] == 100 && summary.spread_cm[0] == 4);
    assert(summary.valid_mask == 1 && summary.samples[0] == 12);
    summary.type = AC_RESULT;
    assert(ac_result_valid_for(&summary, AC_PAIR_01_MASK));
    assert(!ac_result_valid(&summary));
    auto legacy_pair = summary;
    legacy_pair.type = AC_FAILED;
    legacy_pair.error = 1;
    legacy_pair.spread_cm[0] = 6;
    assert(ac_pair01_result_applicable(&legacy_pair));
    legacy_pair.error = 2;
    assert(ac_pair01_result_applicable(&legacy_pair));
    legacy_pair.samples[0] = 7;
    assert(!ac_pair01_result_applicable(&legacy_pair));
    legacy_pair.samples[0] = AC_MIN_SAMPLES;
    legacy_pair.error = 4;
    assert(!ac_pair01_result_applicable(&legacy_pair));
    ac_summarize(&summary, 1, samples, 7);
    assert(summary.valid_mask == 1);
    const uint16_t unstable[] = {80,100,100,100,100,100,100,120};
    ac_summarize(&summary, 2, unstable, 8);
    assert(summary.valid_mask == 1 && summary.spread_cm[2] == 40);
    ac_summarize(&summary, 0, samples, 7);
    assert(summary.valid_mask == 0 && summary.samples[0] == 7);
    ac_summarize(&summary, 0, samples, 12);
    ac_summarize(&summary, 0, samples, 0);
    assert(summary.valid_mask == 0 && summary.samples[0] == 0);
    assert(summary.distance_cm[0] == 0 && summary.spread_cm[0] == 0);
    // Independent clock rates, unequal reply delays, and low-32 wrap.
    for (double rate : {.99998, 1.0, 1.00002}) {
        const double flight = 200, reply_a = 225000000, reply_b = 230000000;
        const uint32_t pt = 0xFFF00000;
        const uint32_t pr = 0xFF000000;
        const uint32_t st = pr + (uint32_t)(reply_b * rate);
        const uint32_t sr = pt + (uint32_t)(reply_b + 2*flight);
        const uint32_t ft = sr + (uint32_t)reply_a;
        const uint32_t fr = st + (uint32_t)((reply_a+2*flight)*rate);
        const double cm = ds_distance_cm(pt,sr,ft,pr,st,fr);
        const double expected = flight/(499.2e6*128)*299702547*100;
        assert(std::fabs(cm-expected) < .3);
    }
    // Physical distances around 5 m, independent clocks and timestamp wrap.
    const double cm_per_tick = 299702547.0*100/(499.2e6*128);
    for (double distance_cm : {490.0,500.0,510.0,650.0}) {
        for (double tag_rate : {.99998,1.0,1.00002}) {
            for (double anchor_rate : {.99998,1.0,1.00002}) {
                for (uint32_t start : {0U,0xFFF00000U}) {
                    const double flight = distance_cm/cm_per_tick;
                    const double reply_anchor = DS_REPLY_UUS*65536.0;
                    const double reply_tag = (DS_REPLY_UUS+100)*65536.0;
                    const auto stamp = [](uint32_t origin, double elapsed, double rate) {
                        return origin+(uint32_t)std::llround(elapsed*rate);
                    };
                    const uint32_t pt = start, pr = 0xFF000000U;
                    const uint32_t st = stamp(pr,reply_anchor,anchor_rate);
                    const uint32_t sr = stamp(pt,reply_anchor+2*flight,tag_rate);
                    const uint32_t ft = stamp(pt,reply_anchor+2*flight+reply_tag,tag_rate);
                    const uint32_t fr = stamp(pr,reply_anchor+reply_tag+2*flight,anchor_rate);
                    const double measured = ds_distance_cm(pt,sr,ft,pr,st,fr);
                    assert(std::fabs(measured-distance_cm) < .5);
                }
            }
        }
    }
    assert(ds_distance_cm(0,0,100,0,100,200) < 0);
    assert(ds_distance_cm(0,1500000001U,1500000101U,0,100,200) < 0);
    puts("anchor_calibration: protocol and DS-TWR passed");
}
