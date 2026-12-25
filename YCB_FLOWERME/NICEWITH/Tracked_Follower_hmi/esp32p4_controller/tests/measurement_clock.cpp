#include "../main/espnow/measurement_clock.h"
#include <cassert>
#include <cstdio>

int main()
{
    using namespace TagRemoteProtocol;
    MeasurementClock clock;
    Sample sample;
    sample.version = 3;
    sample.session_id = 1;
    sample.measurement_sequence = 65535;
    sample.measurement_age_ms = 20;
    assert(clock.observe(sample, 1000000));
    assert(clock.session_changed && clock.sampled_us == 980000);
    sample.sequence++;
    sample.key_state = 1;
    sample.measurement_age_ms = 10;
    assert(!clock.observe(sample, 1100000));
    assert(clock.sampled_us == 980000);
    assert(clock.fresh(1280000));
    assert(!clock.fresh(1280001));
    sample.measurement_sequence = 0;
    assert(clock.observe(sample, 1200000));
    assert(!clock.session_changed && clock.sampled_us == 1190000);
    sample.measurement_sequence = 65535;
    assert(!clock.observe(sample, 1210000));
    sample.measurement_sequence = 0;
    sample.measurement_age_ms = 100;
    assert(!clock.observe(sample, 1250000));
    assert(clock.sampled_us == 1150000);
    sample.session_id = 2;
    assert(clock.observe(sample, 1260000) && clock.session_changed);
    sample.measurement_sequence++;
    sample.measurement_age_ms = UINT16_MAX;
    assert(clock.observe(sample, 1300000));
    assert(!clock.fresh(1300000));
    sample.version = 2;
    assert(clock.observe(sample, 1400000) && clock.fresh(1400000));
    clock = {};
    sample.version = EZRT_V4_VERSION;
    sample.measurement_sequence = 1;
    sample.measurement_age_ms = 0;
    assert(clock.observe(sample, 2000000));
    sample.measurement_age_ms = 100;
    assert(!clock.observe(sample, 2100000));
    assert(clock.sampled_us == 2000000 && clock.fresh(2300000));
    assert(!clock.fresh(2300001));
    clock = {};
    sample.version = EZRT_V5_VERSION;
    sample.measurement_sequence = 2;
    sample.measurement_age_ms = 5;
    assert(clock.observe(sample, 3000000));
    assert(clock.sampled_us == 2995000);
    std::puts("measurement_clock PASS");
}
