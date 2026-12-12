#ifndef DRIVE_MODE_H_
#define DRIVE_MODE_H_

#include <stdint.h>

class DriveModeControl
{
public:
	enum Mode : uint8_t { Local = 0, Can = 1 };
	struct MotorCommands { float motor1; float motor2; };

	constexpr explicit DriveModeControl(Mode initial = Local) : mode_(initial) {}
	constexpr Mode mode() const { return mode_; }
	constexpr void select(Mode mode) { mode_ = mode; neutral_ = false; gesture_ = Gesture(); }
	constexpr void invalidateNeutral() { neutral_ = false; }
	constexpr bool waitingForNeutral() const { return !neutral_; }
	static constexpr float normalizeVr(uint16_t raw)
	{
		constexpr uint16_t VR_MIN = 800U;
		constexpr uint16_t VR_MAX = 3800U;
		const uint16_t clamped = raw < VR_MIN ? VR_MIN : (raw > VR_MAX ? VR_MAX : raw);
		return (float)(clamped - VR_MIN) / (float)(VR_MAX - VR_MIN);
	}

	constexpr bool acceptCan(int16_t motor1, int16_t motor2)
	{
		if(motor1 < -1000 || motor1 > 1000 || motor2 < -1000 || motor2 > 1000) {
			neutral_ = false;
			return false;
		}
		if(motor1 == 0 && motor2 == 0) neutral_ = true;
		return neutral_;
	}

	constexpr MotorCommands localCommand(bool forward, bool reverse, bool left, bool right,
			uint16_t vr1, uint16_t vr2)
	{
		if(!neutral_) {
			if(!forward && !reverse && !left && !right) neutral_ = true;
			return { 0.0f, 0.0f };
		}
		if((forward && reverse) || (left && right)) return { 0.0f, 0.0f };
		const float level1 = normalizeVr(vr1);
		const float level2 = normalizeVr(vr2);
		const float duty = level1 * level2;
		if(!forward && !reverse) {
			if(left) return { -duty, duty };
			if(right) return { duty, -duty };
			return { 0.0f, 0.0f };
		}
		const float signed_duty = forward ? duty : -duty;
		return { left ? 0.0f : signed_duty, right ? 0.0f : signed_duty };
	}

	constexpr bool emergencyGesture(bool forward, bool reverse, uint32_t now)
	{
		const uint8_t input = (forward ? 1U : 0U) | (reverse ? 2U : 0U);
		if(input != gesture_.pending) {
			gesture_.pending = input;
			gesture_.since = now;
			return false;
		}
		if(input == gesture_.stable || now - gesture_.since < 50U) return false;
		gesture_.stable = input;
		if(input == 0U) {
			if(gesture_.armed) ++gesture_.count;
			gesture_.armed = true;
			return gesture_.count >= 3U;
		}
		if(input == 1U && gesture_.armed) return false;
		gesture_.count = 0;
		gesture_.armed = false;
		return false;
	}

private:
	struct Gesture {
		uint8_t pending = 0xffU;
		uint8_t stable = 0xffU;
		uint8_t count = 0U;
		bool armed = false;
		uint32_t since = 0U;
	};
	Mode mode_;
	bool neutral_ = false;
	Gesture gesture_;
};

#endif
