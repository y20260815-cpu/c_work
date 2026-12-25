#include "../class/pwm16/bemf_monitoring.h"

static_assert(!BemfMonitoring::useFilteredSample(true, 0.0f, 100.0f, 30.0f),
		"unpowered motor uses the FET-off sample");
static_assert(BemfMonitoring::useFilteredSample(false, 0.05f, 100.0f, 30.0f),
		"existing low-drive filtered path is retained");
static_assert(BemfMonitoring::canTrackOffset(true, 100.1f, 100.0f, 0.0f, 100.0f, 30.0f),
		"stationary midpoint can track small drift");
static_assert(!BemfMonitoring::canTrackOffset(true, 101.0f, 100.0f, 0.0f, 100.0f, 30.0f),
		"rotation signal is not absorbed before the RPM filter rises");
static_assert(!BemfMonitoring::canTrackOffset(true, 100.0f, 100.0f, -100.0f, 100.0f, 30.0f),
		"coasting motor retains its offset");
static_assert(!BemfMonitoring::canTrackOffset(false, 100.0f, 100.0f, 0.0f, 100.0f, 30.0f),
		"driving motor does not track offset");

constexpr bool sustainedCoastingRetainsOffset()
{
	float offset = 100.0f;
	for(unsigned i = 0; i < 600; ++i) {
		if(BemfMonitoring::canTrackOffset(true, 101.0f, offset, 100.0f, 100.0f, 30.0f))
			offset += 0.05f * (101.0f - offset);
	}
	return offset == 100.0f;
}

static_assert(sustainedCoastingRetainsOffset(), "six seconds of coasting must not erase BEMF");
