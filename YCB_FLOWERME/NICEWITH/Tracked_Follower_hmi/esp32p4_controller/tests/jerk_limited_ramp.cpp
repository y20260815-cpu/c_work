#include "../main/can/jerk_limited_ramp.h"

#include <assert.h>
#include <initializer_list>
#include <math.h>

constexpr bool configuredProfilesTest()
{
    const float times[] = {0.5f, 1.5f, 5.0f};
    for (float seconds : times) {
        for (int direction : {-1, 1}) {
            for (int stopping = 0; stopping < 2; ++stopping) {
                JerkLimitedRamp::Axis axis;
                axis.reset(stopping ? (float)direction : 0.0f);
                const float target = stopping ? 0.0f : (float)direction;
                float previous = stopping ? 1.0f : 0.0f;
                float output = previous;
                for (int step = 1; step <= (int)(seconds * 13.0f) + 2; ++step) {
                    output = fabsf(axis.update(target,
                        stopping ? 0.5f : seconds,
                        stopping ? seconds : 0.5f, 0.1f));
                    if (output < 0.0f || output > 1.0f) return false;
                    if (stopping ? output > previous : output < previous) return false;
                    const bool arrived = stopping ? output == 0.0f : output == 1.0f;
                    if (arrived && step * 0.1f < seconds * 0.7f) return false;
                    previous = output;
                }
                if (stopping ? output != 0.0f : output != 1.0f) return false;
            }
        }
    }
    return true;
}
static_assert(configuredProfilesTest(),
              "0.5/1.5/5 second acceleration and deceleration in both directions");

constexpr bool shortPressAndReleaseTest()
{
    JerkLimitedRamp::Axis axis;
    float output = 0.0f;
    for (int step = 0; step < 3; ++step) {
        output = axis.update(0.3f, 5.0f, 1.5f, 0.1f);
        if (output <= 0.0f || output >= 0.3f) return false;
    }
    if (axis.update(0.0f, 5.0f, 1.5f, 0.1f) == 0.0f) return false;
    for (int step = 0; step < 30; ++step)
        output = axis.update(0.0f, 5.0f, 1.5f, 0.1f);
    if (output != 0.0f) return false;
    axis.reset();
    return axis.update(0.0f, 5.0f, 1.5f, 0.1f) == 0.0f;
}
static_assert(shortPressAndReleaseTest(),
              "A 300 ms press ramps up; normal release ramps down; safety reset is immediate");

constexpr bool independentTimesTest()
{
    JerkLimitedRamp::Axis quick;
    JerkLimitedRamp::Axis slow;
    quick.reset(1.0f);
    slow.reset(1.0f);
    float quick_output = 1.0f, slow_output = 1.0f;
    for (int step = 0; step < 3; ++step) {
        quick_output = quick.update(0.0f, 5.0f, 0.5f, 0.1f);
        slow_output = slow.update(0.0f, 0.5f, 5.0f, 0.1f);
    }
    if (!(quick_output < slow_output)) return false;
    quick.reset();
    slow.reset();
    for (int step = 0; step < 3; ++step) {
        quick_output = quick.update(1.0f, 0.5f, 5.0f, 0.1f);
        slow_output = slow.update(1.0f, 5.0f, 0.5f, 0.1f);
    }
    return quick_output > slow_output;
}
static_assert(independentTimesTest(), "Acceleration and deceleration settings act independently");

int main()
{
    JerkLimitedRamp::Axis quick;
    JerkLimitedRamp::Axis slow;
    float quick_at_200ms = 0.0f;
    float slow_at_200ms = 0.0f;
    float quick_final = 0.0f;
    float slow_final = 0.0f;
    for (int step = 0; step < 100; ++step) {
        const float quick_output = quick.update(1.0f, 0.5f, 0.5f, 0.02f);
        const float slow_output = slow.update(1.0f, 1.5f, 1.5f, 0.02f);
        quick_final = quick_output;
        slow_final = slow_output;
        if (step == 9) {
            quick_at_200ms = quick_output;
            slow_at_200ms = slow_output;
        }
        assert(quick_output >= 0.0f && quick_output <= 1.0f);
        assert(slow_output >= 0.0f && slow_output <= 1.0f);
    }
    assert(quick_at_200ms > slow_at_200ms);
    assert(fabsf(quick_final - 1.0f) < 0.0002f);
    assert(fabsf(slow_final - 1.0f) < 0.0002f);

    JerkLimitedRamp::Axis deceleration;
    deceleration.reset(1.0f);
    JerkLimitedRamp::Axis quick_deceleration;
    quick_deceleration.reset(1.0f);
    float slow_decel_output = 0.0f;
    float quick_decel_output = 0.0f;
    for (int step = 0; step < 10; ++step) {
        slow_decel_output = deceleration.update(0.0f, 0.5f, 1.5f, 0.02f);
        quick_decel_output = quick_deceleration.update(0.0f, 0.5f, 0.5f, 0.02f);
    }
    assert(slow_decel_output > quick_decel_output);

    JerkLimitedRamp::Axis reversing;
    reversing.reset(0.5f);
    bool reached_zero = false;
    float reversing_output = 0.0f;
    for (int step = 0; step < 300; ++step) {
        reversing_output = reversing.update(-1.0f, 0.5f, 0.5f, 0.02f);
        if (reversing_output == 0.0f) reached_zero = true;
        if (reversing_output < 0.0f) assert(reached_zero);
        assert(reversing_output >= -1.0f && reversing_output <= 1.0f);
    }
    assert(reversing_output < 0.0f);

    return 0;
}
