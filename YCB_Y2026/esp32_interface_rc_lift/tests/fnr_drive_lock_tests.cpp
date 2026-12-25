#include "../src/class/espCan/fnr_drive_lock.h"

using FnrDriveLock::State;
using FnrDriveLock::update;

constexpr State start = update(State(), 100, 10, true, true);
static_assert(start.timing && !start.locked, "idle starts timing");
static_assert(!update(start, 600099, 10, true, true).locked, "not before ten minutes");
constexpr State locked = update(start, 600100, 10, true, true);
static_assert(locked.locked, "locks after ten minutes");
static_assert(update(locked, 600101, 10, true, false).locked, "drive request does not unlock");
static_assert(!update(locked, 600102, 10, false, true).locked, "neutral unlocks");
static_assert(!update(start, 300000, 10, true, false).timing, "nonzero command resets timer");
constexpr State restarted = update(update(start, 300000, 10, true, false), 300001, 10, true, true);
static_assert(!update(restarted, 600100, 10, true, true).locked, "new idle interval starts fresh");
static_assert(!update(State(), 999999, 0, true, true).timing, "disabled does not start");
static_assert(update(locked, 600101, 0, true, true).locked, "neutral is required even if disabled");
constexpr State maxStart = update(State(), 10, 120, true, true);
static_assert(!update(maxStart, 7200009, 120, true, true).locked, "not before 120 minutes");
static_assert(update(maxStart, 7200010, 120, true, true).locked, "locks after 120 minutes");
constexpr State wrapStart = update(State(), 0xffffff00U, 10, true, true);
static_assert(update(wrapStart, (uint32_t)(0xffffff00U + 600000U), 10, true, true).locked,
              "timeout survives millis rollover");
static_assert(FnrDriveLock::validMinutes(0) && FnrDriveLock::validMinutes(120), "valid limits");
static_assert(!FnrDriveLock::validMinutes(121) && !FnrDriveLock::validMinutes(15), "invalid settings");
