#ifndef STM32_AS300D_500_H_
#define STM32_AS300D_500_H_

#include <stdint.h>
#include "../system_model_config.h"

class STM32_AS300D_500
{
public:
	static constexpr bool CAN_INPUT_ONLY = true;
	// Set true only when the WCS1600 current sensor is installed.
	static constexpr bool CURRENT_SENSOR_PRESENT = true;
	static constexpr bool CAN_SELECT_VOLTAGE = false;
	static constexpr uint16_t ACCEL_MS = 500U;
	static constexpr uint16_t DECEL_MS = 500U;
	static constexpr uint16_t BRAKE_DELAY_MS = 300U;
	static constexpr PID_CONTROL_CONFIG PID = {
		false,
		0.8f,
		0.1f,
		0.0f
	};
	static constexpr float NOMINAL_VOLTAGE = 48.0f;
	/* Test setting: 20 V low-voltage limit (production: 42 V). */
	static constexpr float LOW_VOLTAGE_LIMIT = 20.0f;
	static constexpr float HIGH_VOLTAGE_LIMIT = 60.0f;
	static constexpr float CURRENT_LIMIT_A = 80.0f;
	static constexpr uint8_t MOTOR1_REVERSED = 0U;
	static constexpr uint8_t MOTOR2_REVERSED = 0U;
};

#endif
