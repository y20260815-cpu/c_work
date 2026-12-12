#include "../main/follow_direction.h"
#include <initializer_list>
using namespace FollowDirection;

constexpr bool initialAlignment() {
    Alignment front, left, right;
    if (front.update(0, false, 0) || front.initial_pending) return false;
    if (!left.update(-150, false, 0) || left.turn_sign != 1) return false;
    if (!right.update(150, false, 0) || right.turn_sign != -1) return false;
    if (!right.update(40, false, 100000)) return false;
    return !right.update(10, false, 200000) && !right.initial_pending;
}
static_assert(initialAlignment());

constexpr bool rearReentry() {
    Alignment a;
    if (a.update(0, false, 0)) return false;
    if (!a.update(100, false, 100000) || a.turn_sign != -1) return false;
    if (!a.update(40, false, 200000)) return false;
    if (a.update(5, false, 300000)) return false;
    // Rear recovery must not wait for the near-target cooldown.
    return a.update(-100, false, 400000) && a.turn_sign == 1;
}
static_assert(rearReentry());

constexpr bool rearSeam() {
    for (int sign : {-1, 1}) {
        Alignment a;
        if (!a.update(sign*179.0f, false, 0)) return false;
        const int turn = a.turn_sign;
        if (!a.update(sign*-179.0f, false, 100000) || a.turn_sign != turn)
            return false;
        if (!a.update(sign*60.0f, false, 200000)) return false;
        // A genuine forward zero crossing completes the latched turn.
        if (a.update(sign*-12.0f, false, 300000)) return false;
    }
    return true;
}
static_assert(rearSeam());

constexpr bool terminalAlignment() {
    Alignment a;
    a.update(0, false, 0);
    if (a.update(30, false, 100000)) return false;
    if (!a.update(30, true, 200000)) return false;
    if (a.update(9, true, 300000)) return false;
    if (a.update(30, true, 400000)) return false;
    if (!a.update(30, true, 1300000)) return false;
    if (a.update(30, false, 1400000)) return false;
    a.cancel();
    return !a.active && a.turn_sign == 0;
}
static_assert(terminalAlignment());

constexpr bool terminalToRear() {
    Alignment a;
    a.update(0, false, 0);
    if (!a.update(30, true, 100000)) return false;
    if (!a.update(110, false, 200000)) return false;
    if (!a.update(60, false, 300000)) return false;
    return !a.update(10, false, 400000);
}
static_assert(terminalToRear());

int main() {}
