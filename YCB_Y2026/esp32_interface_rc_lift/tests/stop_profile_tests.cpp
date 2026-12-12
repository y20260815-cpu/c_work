#include "../src/class/drv_navi/switch_navi/stop_profile.h"

static_assert(StopProfile::throttle(0.3f, true) == 0.3f, "throttle must override cruise");
static_assert(StopProfile::throttle(0.0f, true) == 1.0f, "cruise must work without throttle");
static_assert(StopProfile::throttle(0.0f, false) == 0.0f, "idle must request stop");
static_assert(StopProfile::outputAt(0.5f, 0, 2000) == 0.5f, "preserve stop start");
static_assert(StopProfile::outputAt(1.0f, 1000, 2000) == 0.5f, "full speed midpoint");
static_assert(StopProfile::outputAt(0.5f, 1000, 2000) == 0.25f, "half speed midpoint");
static_assert(StopProfile::outputAt(1.0f, 1980, 2000) > 0.0f, "full speed stays nonzero");
static_assert(StopProfile::outputAt(0.5f, 1980, 2000) > 0.0f, "half speed stays nonzero");
static_assert(StopProfile::outputAt(1.0f, 2000, 2000) == 0.0f, "full speed stops on time");
static_assert(StopProfile::outputAt(0.5f, 2000, 2000) == 0.0f, "half speed stops on time");
static_assert(StopProfile::outputAt(0.5f, 2100, 2000) == 0.0f, "late update stops");
static_assert(StopProfile::outputAt(0.002f, 1980, 2000) <= 0.002f, "low speed must not rise");
static_assert(StopProfile::outputAt(0.5f, 80, 100) > 0.0f, "minimum duration remains active");
static_assert(StopProfile::outputAt(0.5f, 100, 100) == 0.0f, "minimum duration completes");
static_assert(StopProfile::outputAt(0.5f, 4980, 5000) > 0.0f, "maximum duration remains active");
static_assert(StopProfile::outputAt(0.5f, 5000, 5000) == 0.0f, "maximum duration completes");
static_assert(StopProfile::outputAt(0.5f, uint32_t(0x000003d8U - 0xfffffff0U), 1000) == 0.0f,
              "elapsed time must survive millis rollover");
