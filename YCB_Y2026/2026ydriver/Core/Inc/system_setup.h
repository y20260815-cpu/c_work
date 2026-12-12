#ifndef SYSTEM_SETUP_H_
#define SYSTEM_SETUP_H_

#define DM_DRIVER 1
#define FND_DRIVER 2
#define PCB_TYPE DM_DRIVER
#define PCB_HAS_FND 1
#if PCB_TYPE != DM_DRIVER && PCB_TYPE != FND_DRIVER
#error "Unsupported PCB_TYPE"
#endif

#define SYSTEM_NAME "YDRIVER"

/* Reported on UART3 as $VER,<model>,<version>,<build time> for the monitor. */
#define FIRMWARE_VERSION "1.0.0"

#ifdef __cplusplus
#include <stdint.h>
#include "../../class/system_model_config.h"

class SystemModel
{
public:
	static constexpr bool CAN_INPUT_ONLY = false;
	static constexpr bool CURRENT_SENSOR_PRESENT = true;
	static constexpr bool CAN_SELECT_VOLTAGE = false;
	static constexpr uint16_t ACCEL_MS = 500U;
	static constexpr uint16_t DECEL_MS = 500U;
	static constexpr uint16_t BRAKE_DELAY_MS = 300U;
	static constexpr PID_CONTROL_CONFIG PID = { true, 0.8f, 0.1f, 0.0f };
	static constexpr float NOMINAL_VOLTAGE = 48.0f;
	static constexpr float HIGH_VOLTAGE_LIMIT = 60.0f;
	static constexpr float CURRENT_LIMIT_A = 250.0f;
	static constexpr uint8_t MOTOR1_REVERSED = 0U;
	static constexpr uint8_t MOTOR2_REVERSED = 0U;
};

static_assert(SystemModel::CAN_SELECT_VOLTAGE == 0 || SystemModel::CAN_SELECT_VOLTAGE == 1,
		"Invalid model CAN voltage-selection policy");
static_assert(SystemModel::ACCEL_MS >= 500U && SystemModel::ACCEL_MS <= 10000U
		&& SystemModel::ACCEL_MS % 10U == 0U, "Invalid model acceleration time");
static_assert(SystemModel::DECEL_MS >= 500U && SystemModel::DECEL_MS <= 10000U,
		"Invalid model deceleration time");
static_assert(SystemModel::BRAKE_DELAY_MS >= 100U && SystemModel::BRAKE_DELAY_MS <= 2000U
		&& SystemModel::BRAKE_DELAY_MS % 10U == 0U, "Invalid model brake delay");
static_assert(SystemModel::PID.Kp >= 0.0f && SystemModel::PID.Ki >= 0.0f
		&& SystemModel::PID.Kd == 0.0f, "Only PI control is implemented");
static_assert((SystemModel::NOMINAL_VOLTAGE == 24.0f
		|| SystemModel::NOMINAL_VOLTAGE == 48.0f)
		&& SystemModel::HIGH_VOLTAGE_LIMIT > SystemModel::NOMINAL_VOLTAGE
		&& SystemModel::HIGH_VOLTAGE_LIMIT <= SystemModel::NOMINAL_VOLTAGE * 1.25f,
		"Invalid model voltage protection limits");
static_assert(SystemModel::CURRENT_LIMIT_A > 0.0f && SystemModel::CURRENT_LIMIT_A <= 250.0f,
		"Model current limit must not exceed 250A");
static_assert(SystemModel::MOTOR1_REVERSED <= 1U && SystemModel::MOTOR2_REVERSED <= 1U,
		"Invalid model motor polarity");
#endif
#endif
