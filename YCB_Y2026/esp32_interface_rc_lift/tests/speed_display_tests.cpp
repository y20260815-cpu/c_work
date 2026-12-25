#include "../src/class/espCan/speed_display.h"

static_assert(SpeedDisplay::selectedRpm(-120, 300, SpeedDisplay::M1) == 120.0f, "M1 source");
static_assert(SpeedDisplay::selectedRpm(120, -300, SpeedDisplay::M2) == 300.0f, "M2 source");
static_assert(SpeedDisplay::selectedRpm(120, -300, SpeedDisplay::Average) == 210.0f, "average magnitudes");
static_assert(SpeedDisplay::selectedRpm(-32768, 0, SpeedDisplay::M1) == 32768.0f, "minimum signed RPM");
static_assert(SpeedDisplay::selectedRpm(0, 0, SpeedDisplay::Average) == 0.0f, "stopped");
static_assert(SpeedDisplay::isValid(SpeedDisplay::Average), "highest supported source");
static_assert(!SpeedDisplay::isValid(3), "invalid source");
