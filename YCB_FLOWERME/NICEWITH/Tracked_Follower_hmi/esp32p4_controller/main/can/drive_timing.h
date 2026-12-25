#pragma once
// P4 ramp settings and STM32 0x701 brake-delay encoding.
struct DriveTiming {
    static constexpr unsigned encodeBrakeDelay(float milliseconds) {
        return !(milliseconds >= 100.0f) ? 20u : milliseconds >= 1000.0f ? 200u :
               (unsigned)(milliseconds / 5.0f + 0.5f);
    }
    static constexpr unsigned accelIndex(bool follow) { return follow ? 5 : 6; }
    static constexpr unsigned decelIndex(bool follow) { return follow ? 4 : 7; }
    // BEMF RPM is diagnostic during pivot; do not let it skew wheel PWM.
    static constexpr bool pivotFeedbackBypass(bool can, bool tagged,
        float left, float right, float output_left, float output_right) {
        return can && tagged &&
            (left * right < 0.0f || output_left * output_right < 0.0f);
    }
    static constexpr bool innerZero(bool can, bool tagged, int command, int other) {
        return can && tagged && command == 0 && other != 0;
    }
    static constexpr float decelStep(unsigned raw, unsigned elapsed_ms) {
        return float(elapsed_ms) / float(raw * 100u);
    }
};
