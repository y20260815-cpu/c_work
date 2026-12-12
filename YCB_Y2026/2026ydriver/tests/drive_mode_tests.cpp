#include "../class/data_class/drive_mode.h"

constexpr bool local_interlock()
{
	DriveModeControl mode;
	auto command = mode.localCommand(false, false, true, false, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, false, false, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	mode.localCommand(false, false, false, false, 4095, 4095);
	command = mode.localCommand(true, false, false, false, 4095, 4095);
	if(command.motor1 != 1 || command.motor2 != 1) return false;
	command = mode.localCommand(true, false, false, false, 800, 3800);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, false, false, 2300, 3800);
	if(command.motor1 != 0.5f || command.motor2 != 0.5f) return false;
	command = mode.localCommand(true, false, false, false, 0, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, false, false, 3800, 3800);
	if(command.motor1 != 1 || command.motor2 != 1) return false;
	command = mode.localCommand(false, true, false, false, 4095, 4095);
	if(command.motor1 != -1 || command.motor2 != -1) return false;
	command = mode.localCommand(true, false, true, false, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 1) return false;
	command = mode.localCommand(false, true, false, true, 4095, 4095);
	if(command.motor1 != -1 || command.motor2 != 0) return false;
	command = mode.localCommand(false, false, true, false, 4095, 4095);
	if(command.motor1 != -1 || command.motor2 != 1) return false;
	command = mode.localCommand(false, false, false, true, 4095, 4095);
	if(command.motor1 != 1 || command.motor2 != -1) return false;
	command = mode.localCommand(true, true, true, false, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, true, true, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, false, false, 0, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	// After standby release, neutral is a normal stop; the next drive
	// command must work without re-confirming neutral.
	command = mode.localCommand(false, false, false, false, 4095, 4095);
	if(command.motor1 != 0 || command.motor2 != 0) return false;
	command = mode.localCommand(true, false, false, false, 4095, 4095);
	return command.motor1 == 1 && command.motor2 == 1;
}

constexpr bool can_interlock()
{
	DriveModeControl mode;
	mode.select(DriveModeControl::Can);
	if(mode.acceptCan(100, 0) || mode.acceptCan(0, 100)) return false;
	if(!mode.acceptCan(0, 0) || !mode.acceptCan(1000, -1000)) return false;
	if(mode.acceptCan(1001, 0) || mode.acceptCan(10, 10)) return false;
	if(!mode.acceptCan(0, 0)) return false;
	mode.invalidateNeutral();
	return !mode.acceptCan(1, 0);
}

constexpr bool emergency_gesture()
{
	DriveModeControl mode(DriveModeControl::Can);
	if(mode.emergencyGesture(false, false, 0) || mode.emergencyGesture(false, false, 50)) return false;
	for(uint32_t cycle = 0; cycle < 3; ++cycle) {
		const uint32_t start = 100U + cycle * 200U;
		if(mode.emergencyGesture(true, false, start)
				|| mode.emergencyGesture(true, false, start + 50U)
				|| mode.emergencyGesture(false, false, start + 100U)
				|| mode.emergencyGesture(false, false, start + 149U)) return false;
		if(mode.emergencyGesture(false, false, start + 150U) != (cycle == 2U)) return false;
	}
	return true;
}

constexpr bool gesture_resets_on_reverse()
{
	DriveModeControl mode(DriveModeControl::Can);
	mode.emergencyGesture(false, false, 0);
	mode.emergencyGesture(false, false, 50);
	mode.emergencyGesture(true, false, 100);
	mode.emergencyGesture(true, false, 150);
	mode.emergencyGesture(false, true, 200);
	mode.emergencyGesture(false, true, 250);
	mode.emergencyGesture(false, false, 300);
	return !mode.emergencyGesture(false, false, 350);
}

static_assert(local_interlock(), "Local requires neutral and applies both VRs");
static_assert(can_interlock(), "CAN requires both motors neutral after switch, invalid data, or timeout");
static_assert(emergency_gesture(), "Local gesture requires three debounced forward-neutral cycles");
static_assert(gesture_resets_on_reverse(), "Reverse interrupts the gesture");
