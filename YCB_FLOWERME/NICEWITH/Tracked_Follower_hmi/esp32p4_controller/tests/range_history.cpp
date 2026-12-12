#include "../main/uwb_geometry.h"
#include <cassert>
#include <cmath>
#include <cstdio>

int main()
{
    UwbGeometry::RangeHistory history;
    float input[3] = {100, 200, 300};
    float ranges[3] = {};
    int64_t times[3] = {};

    assert(history.read(1000000, ranges, times) == 0);
    history.update(input, 5, 1000000);
    assert(history.read(1000000, ranges, times) == 5);
    assert(ranges[0] == 100 && ranges[1] == 0 && ranges[2] == 300);
    assert(times[0] == 1000000 && times[1] == 0 && times[2] == 1000000);

    input[0] = 110;
    input[1] = 210;
    input[2] = 310;
    history.update(input, 2, 1100000);
    assert(history.read(1300000, ranges, times) == 7);
    assert(ranges[0] == 100 && ranges[1] == 210 && ranges[2] == 300);
    assert(times[0] == 1000000 && times[1] == 1100000 && times[2] == 1000000);
    assert(history.read(1300001, ranges, times) == 2);
    assert(ranges[0] == 0 && ranges[1] == 210 && ranges[2] == 0);

    input[0] = 90;
    history.update(input, 1, 990000);
    assert(history.read(1300001, ranges, times) == 2);
    assert(ranges[0] == 0);

    input[0] = std::nanf("");
    history.update(input, 1, 1400000);
    assert(history.read(1400000, ranges, times) == 2);

    const UwbGeometry::Installation installation{80,100,100,50,0,true};
    history.reset();
    float raw[3] = {400,400,310};
    const float noise[2] = {10,10};
    history.update(raw, 7, 2000000);
    for (int cycle = 0; cycle < 3; ++cycle) {
        const auto mask = history.read(2000000 + cycle*100000, ranges, times);
        const auto fit = UwbGeometry::fitRearRanges(installation, ranges, mask, noise);
        assert(fit.pose.valid && fit.ranges_cm[2] == 310);
        assert(std::fabs(fit.correction_cm[0]) > .5f);
        assert(ranges[0] == 400 && ranges[1] == 400 && ranges[2] == 310);
        assert(history.ranges_cm[0] == 400 && history.ranges_cm[1] == 400);
    }
    assert(history.read(2300001, ranges, times) == 0);
    assert(!UwbGeometry::fitRearRanges(installation, ranges, 0, noise).pose.valid);
    puts("range_history: all tests passed");
}
