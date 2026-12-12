#pragma once

namespace FollowDirection {
constexpr float wrap(float degrees) {
    while (degrees > 180) degrees -= 360;
    while (degrees < -180) degrees += 360;
    return degrees;
}

constexpr float kTrackingHalfWidthDeg = 60.0f;

// The measured full-circle bearing is relative to the selected travel axis.
struct Alignment {
    bool active = false;
    bool initial_pending = true;
    bool rear_recovery = false;
    int turn_sign = 0;
    long long cooldown_until = 0;

    constexpr void cancel() {
        active = false;
        rear_recovery = false;
        turn_sign = 0;
    }

    constexpr bool update(float bearing, bool near_target, long long now) {
        const float angle = wrap(bearing);
        const float magnitude = angle < 0 ? -angle : angle;
        if (active) {
            if (magnitude >= 90) rear_recovery = true;
            const bool crossed_front = magnitude < 90 &&
                angle * (turn_sign < 0 ? 1.0f : -1.0f) <= 0;
            // A sign change at +/-180 is the rear seam, not completion.
            if (magnitude <= 10 || crossed_front) {
                cancel();
                initial_pending = false;
                cooldown_until = now + 1000000;
            } else if (!initial_pending && !rear_recovery && !near_target) {
                cancel();
            }
        } else if ((initial_pending && magnitude >= 25) ||
                   magnitude >= 90 ||
                   (near_target && now >= cooldown_until && magnitude >= 25)) {
            active = true;
            rear_recovery = magnitude >= 90;
            turn_sign = angle > 0 ? -1 : 1;
        } else if (initial_pending) {
            initial_pending = false;
        }
        return active;
    }
};
}
