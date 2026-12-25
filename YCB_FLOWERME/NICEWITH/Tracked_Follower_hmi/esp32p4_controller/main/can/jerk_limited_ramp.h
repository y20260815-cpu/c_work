#pragma once

#include <cmath>

namespace JerkLimitedRamp {
class Axis {
public:
    constexpr float update(float target, float acceleration_time_s,
                 float deceleration_time_s, float dt_s)
    {
        target = clamp(target, -1.0f, 1.0f);
        acceleration_time_s = boundedTime(acceleration_time_s);
        deceleration_time_s = boundedTime(deceleration_time_s);
        if (!(dt_s >= 0.001f)) dt_s = 0.001f;
        if (dt_s > 0.100f) dt_s = 0.100f;

        const float error = target - _output;
        if (fabsf(error) < 0.0002f && fabsf(_rate) < 0.005f) {
            _output = target;
            _rate = 0.0f;
            return _output;
        }

        const bool reversing = _output * target < 0.0f;
        const bool accelerating = !reversing &&
            fabsf(target) > fabsf(_output);
        const float ramp_time_s = accelerating
            ? acceleration_time_s : deceleration_time_s;
        const float max_rate = 1.25f / ramp_time_s;
        const float jerk = 6.25f / (ramp_time_s * ramp_time_s);
        float desired_rate = fminf(max_rate, sqrtf(2.0f * jerk * fabsf(error)));
        if (error < 0.0f) desired_rate = -desired_rate;

        float rate_delta = desired_rate - _rate;
        const float max_rate_delta = jerk * dt_s;
        if (rate_delta > max_rate_delta) rate_delta = max_rate_delta;
        if (rate_delta < -max_rate_delta) rate_delta = -max_rate_delta;

        const float old_output = _output;
        const float old_rate = _rate;
        _rate += rate_delta;
        float next_output = old_output + (old_rate + _rate) * 0.5f * dt_s;

        if ((old_output > 0.0f && target < 0.0f && next_output <= 0.0f) ||
            (old_output < 0.0f && target > 0.0f && next_output >= 0.0f)) {
            _output = 0.0f;
            _rate = 0.0f;
            return _output;
        }

        if ((target - old_output) * (target - next_output) <= 0.0f) {
            next_output = target;
            _rate = 0.0f;
        } else if (next_output > 1.0f || next_output < -1.0f) {
            next_output = clamp(next_output, -1.0f, 1.0f);
            _rate = 0.0f;
        }

        _output = next_output;
        return _output;
    }

    constexpr void reset(float output = 0.0f)
    {
        _output = clamp(output, -1.0f, 1.0f);
        _rate = 0.0f;
    }

private:
    static constexpr float clamp(float value, float minimum, float maximum)
    {
        return value < minimum ? minimum : value > maximum ? maximum : value;
    }

    static constexpr float boundedTime(float seconds)
    {
        if (!(seconds >= 0.5f)) return 0.5f;
        return seconds > 5.0f ? 5.0f : seconds;
    }

    float _output = 0.0f;
    float _rate = 0.0f;
};
}
