#include "../main/can/lift_control.h"

constexpr bool holdAndRelease()
{
    LiftControl control;
    return LiftControl::encode(control.update(0, false)) == 0 &&
           LiftControl::encode(control.update(1, false)) == 0x08 &&
           LiftControl::encode(control.update(1, false)) == 0x08 &&
           LiftControl::encode(control.update(0, false)) == 0 &&
           LiftControl::encode(control.update(2, false)) == 0x10 &&
           LiftControl::encode(control.update(0, false)) == 0;
}

constexpr bool conflictingContacts()
{
    LiftControl control;
    return LiftControl::encode(control.update(1, false)) == 0x08 &&
           LiftControl::encode(control.update(3, false)) == 0 &&
           LiftControl::encode(control.update(2, false)) == 0x10 &&
           LiftControl::encode(control.update(3, false)) == 0 &&
           LiftControl::encode(control.update(0, false)) == 0;
}

constexpr bool emergencyRequiresRelease()
{
    LiftControl control;
    return LiftControl::encode(control.update(1, false)) == 0x08 &&
           LiftControl::encode(control.update(1, true)) == 0 &&
           LiftControl::encode(control.update(1, false)) == 0 &&
           LiftControl::encode(control.update(2, false)) == 0 &&
           LiftControl::encode(control.update(0, false)) == 0 &&
           LiftControl::encode(control.update(2, false)) == 0x10;
}

constexpr bool validWireStates()
{
    for (unsigned keys = 0; keys < 256; ++keys) {
        const auto bits = LiftControl::encode(keys);
        if (bits != 0 && bits != 0x08 && bits != 0x10) return false;
        if (LiftControl::encode(keys, true) != 0) return false;
    }
    return true;
}

static_assert(holdAndRelease(), "Lift output must follow held contacts, not toggle");
static_assert(conflictingContacts(), "Both held contacts must disable both outputs");
static_assert(emergencyRequiresRelease(), "A held key must not rearm after emergency/OTA inhibition");
static_assert(validWireStates(), "CAN data[6] must never contain both lift bits or unrelated bits");
