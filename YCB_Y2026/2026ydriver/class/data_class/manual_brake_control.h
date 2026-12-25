#pragma once

namespace ManualBrakeControl {
struct State {
	bool armed;
	bool release;
};

constexpr State update(State previous, bool fresh, bool eligible, bool requested)
{
	return !fresh || !eligible ? State{false, false}
			: !requested ? State{true, false}
			: State{previous.armed, previous.armed};
}
}
