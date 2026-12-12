#include "../../tag_target/range_snapshot.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
    RangeSnapshot snapshot;
    assert(snapshot.valid_mask(100, 300) == 0);
    int16_t working[3] = {100, 200, 300};
    uint32_t timestamps[3] = {100, 110, 120};
    snapshot.publish(working, timestamps, 7);
    assert(snapshot.valid_mask(120, 300) == 7);
    assert(snapshot.sequence == 1 && snapshot.age_ms(120) == 20);

    // A new, partially measured cycle must not alter a transmitted snapshot.
    working[0] = 150;
    timestamps[0] = 200;
    assert(snapshot.distance_cm[0] == 100);
    assert(snapshot.received_ms[0] == 100);
    assert(snapshot.valid_mask(200, 300) == 7);

    snapshot.publish(working, timestamps, 5);
    assert(snapshot.distance_cm[0] == 150);
    assert(snapshot.valid_mask(200, 300) == 5);
    assert(snapshot.valid_mask(420, 300) == 5);
    assert(snapshot.valid_mask(421, 300) == 1);
    assert(snapshot.valid_mask(500, 300) == 1);
    assert(snapshot.valid_mask(501, 300) == 0);
    assert(snapshot.received_ms[0] == 200);

    working[1] = 0;
    snapshot.publish(working, timestamps, 7);
    assert(snapshot.valid_mask(200, 300) == 5);
    const auto sequence = snapshot.sequence;
    snapshot.invalidate();
    assert(snapshot.valid_mask(200, 300) == 0);
    assert(snapshot.sequence == sequence && snapshot.age_ms(200) == UINT16_MAX);

    working[1] = 200;
    timestamps[0] = timestamps[1] = timestamps[2] = UINT32_MAX - 99;
    snapshot.publish(working, timestamps, 7);
    assert(snapshot.sequence == sequence + 1);
    assert(snapshot.valid_mask(200, 300) == 7);
    assert(snapshot.valid_mask(201, 300) == 0);
    snapshot.sequence = UINT16_MAX;
    snapshot.publish(working, timestamps, 7);
    assert(snapshot.sequence == 0);
    for (int16_t raw : {100, 900, 101, 450, 102}) {
        working[0] = raw;
        timestamps[0] = timestamps[1] = timestamps[2] = 1000;
        snapshot.publish(working, timestamps, 7);
        assert(snapshot.distance_cm[0] == raw);
    }
    std::puts("tag_range_snapshot PASS");
}
