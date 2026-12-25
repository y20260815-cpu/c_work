#include "../class/data_class/manual_brake_control.h"

using ManualBrakeControl::State;
using ManualBrakeControl::update;

constexpr State initial = {false, false};
constexpr State heldAtStartup = update(initial, true, true, true);
static_assert(!heldAtStartup.release, "startup requires a released switch");
constexpr State armed = update(initial, true, true, false);
constexpr State held = update(armed, true, true, true);
static_assert(held.release, "a fresh held request releases when eligible");
static_assert(!update(held, true, true, false).release, "switch release reapplies");
static_assert(!update(held, false, true, true).release, "timeout reapplies");
static_assert(!update(held, true, false, true).release, "interlock reapplies");
static_assert(!update(update(held, false, true, true), true, true, true).release,
		"recovery requires a new switch release");
