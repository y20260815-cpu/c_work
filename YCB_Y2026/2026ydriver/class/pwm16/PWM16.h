/*
 * PWM16.h
 *
 *  Created on: Dec 31, 2023
 *      Author: thpark
 */

#ifndef PWM16_PWM16_H_
#define PWM16_PWM16_H_

#define PWM_SET_TIME_OUT 4
// 1ms마다 target PWM을 추종하는 최대 변화량 (0.0~1.0 기준)
// ex) 0.1f -> 10ms 만에 0->full 도달 (10스텝 × 0.1 = 1.0)
#define SLEW_RATE_PER_MS  0.1f

#define FET_MAX 950//850
#define PWM_DAED_TIME 50//100 //dead time
#define PID_LOW_SPEED_THRESHOLD  500.0f  // RPM 이하에서만 PID 적용
#define PID_LOW_SPEED_EXIT_THRESHOLD 600.0f
#define PID_ENTRY_CORRECTION_LIMIT 0.05f
#define PID_NORMAL_CORRECTION_LIMIT 0.20f
#define PID_ENTRY_LIMIT_TICKS 20U
// BEMF noise reaches ~+/-300 rpm; ignore errors below this so the P term
// does not chatter at steady state.
#define PID_ERROR_DEADBAND_RPM 80.0f
// Correction may change at most this much per 10 ms tick, so single-sample
// BEMF spikes cannot step the drive PWM.
#define PID_OUTPUT_SLEW_PER_10MS 0.01f
// Command ramp step above which the motor is considered accelerating; the
// S-curve leads then and PID stays in the small-correction range.
#define PID_RAMP_DETECT_STEP 0.001f
#define RPM_FILTER_ALPHA_LOW_SPEED 0.12f
#define RPM_FILTER_ALPHA_NORMAL 0.30f
// stopping-distance-based deceleration rate from it.
#define VREF_MEASURE_TIME_OUT 10
#define FILTER_SENSITIVITY 0.1f
// Mechanical electromagnetic-brake start sequence (10 ms control task).
// RPM is deliberately excluded: the shaft cannot rotate while applied.
#define EMB_PRELOAD_TIME_MS          300U
#define EMB_RELEASE_SETTLE_TIME_MS   200U
#define EMB_PRELOAD_PWM              0.15f
#define EMB_PRELOAD_MAX_CURRENT_A    8.0f
#define EMB_PRELOAD_DERATED_PWM      0.08f
#define EMB_CONTROL_PERIOD_MS        10U
#define EMB_PRELOAD_TICKS            (EMB_PRELOAD_TIME_MS / EMB_CONTROL_PERIOD_MS)
#define EMB_RELEASE_SETTLE_TICKS     (EMB_RELEASE_SETTLE_TIME_MS / EMB_CONTROL_PERIOD_MS)
// Apply the mechanical brake only after both motors remain nearly stopped.
#define EMB_APPLY_MAX_RPM            50.0f
#define EMB_STOP_CONFIRM_TIME_MS     300U
#define EMB_STOP_CONFIRM_TICKS       (EMB_STOP_CONFIRM_TIME_MS / EMB_CONTROL_PERIOD_MS)

// PWM short-brake control (1 ms update)
#define SHORT_BRAKE_RAMP_PER_MS       0.00010f
#define SHORT_BRAKE_INITIAL_DUTY      0.003f
#define SHORT_BRAKE_LOW_SPEED_PWM     0.08f
#define SHORT_BRAKE_LOW_SPEED_RELEASE 0.005f
#define SHORT_BRAKE_DUTY_RELEASE_STEP 0.002f
#define SHORT_BRAKE_FEEDFORWARD_MAX   0.10f
#define SHORT_BRAKE_FEEDFORWARD_GAIN  1.50f
#define SHORT_BRAKE_FEEDFORWARD_STEP  0.001f
#define SHORT_BRAKE_PWM_PERIOD        1024

class PWM16
{
private:
int decay_cnt=PWM_SET_TIME_OUT;
int m1_pwm,m2_pwm;
float m1_value=0.0f, m2_value=0.0f;  // 초기화 추가
//uint8_t motor_dir1, motor_dir2;
float fm1_pwm, fm2_pwm;
float f_exPWM1,f_exPWM2;

uint8_t prev_direction1 = 0xFF;
uint8_t prev_direction2 = 0xFF;
// Zero-drive short-brake state (all low-side FETs on) per motor
uint8_t prev_short1 = 0xFF;
uint8_t prev_short2 = 0xFF;
DoubleF_VALUE avr_rpm;//

DoubleF_VALUE fpwm;
DoubleF_VALUE fex_pwm;
I_PWM ipwm;
int tt_out=10;
DoubleF_VALUE Button_Stop_process(I_PWM iPWM, uint8_t stop_bt, uint8_t dir);
MOTOR_DIRECTION mot_dir;
//----------------------------
//MOTOR_DIRECTION pub_md_polarity;
//DoubleF_VALUE pub_set_pwm;

int pub_pwm1;
int pub_pwm2;
int pub_pwm3;
int pub_pwm4;
int pub_pwm5;
int pub_pwm6;
int pub_pwm7;
int pub_pwm8;
//----------------------------
void DisableAllFETs_Dual();
	void Apply_PWM_Direct(DoubleF_VALUE fSetPwm);
float get_m1_filter(float value);
float get_m2_filter(float value);
DoubleF_VALUE Dual_Motor_GetVelocty(bool bridgeDisabled, bool motor1Off,
		bool motor2Off, DoubleF_VALUE &bemfSample);
void Update_BEMF(bool bridgeDisabled, bool motor1Off, bool motor2Off);
uint8_t stop_throttle=0;
uint8_t over_cnt=10;

// 각 모터별 브레이크 상태 추적
uint8_t m1_stop_pwm=0;    // M1 PWM 정지 감지
uint8_t m2_stop_pwm=0;    // M2 PWM 정지 감지
uint8_t m1_stop_rpm=0;    // M1 RPM 정지 감지
uint8_t m2_stop_rpm=0;    // M2 RPM 정지 감지
uint8_t m1_over_cnt=EMB_STOP_CONFIRM_TICKS;
uint8_t m2_over_cnt=EMB_STOP_CONFIRM_TICKS;

// BEMF 측정 중 플래그 (측정 중에는 Apply_PWM_Direct 차단)
uint8_t bemf_busy=0;

enum EMB_START_STATE : uint8_t {
	EMB_APPLIED = 0,
	EMB_PRELOAD,
	EMB_RELEASE_SETTLE,
	EMB_RUN
};
EMB_START_STATE emb_start_state=EMB_APPLIED;
uint16_t emb_start_ticks=0;
uint8_t emb_preload_overcurrent=0;

// Per-motor low-side PWM short-brake state
float short_brake_base_duty_m1=0.0f;
float short_brake_base_duty_m2=0.0f;
float short_brake_duty_m1=0.0f;
float short_brake_duty_m2=0.0f;
float short_brake_applied_duty_m1=0.0f;
float short_brake_applied_duty_m2=0.0f;
float short_brake_entry_pwm_m1=0.0f;
float short_brake_entry_pwm_m2=0.0f;
uint8_t short_brake_active_m1=0;
uint8_t short_brake_active_m2=0;
void ApplyShortBrakeDuty(uint8_t brake_m1, float duty_m1,
		uint8_t brake_m2, float duty_m2);
float UpdateOneShortBrake_1ms(uint8_t brake_request,
		float source_pwm_abs, float target_pwm_abs,
		float &base_duty, float &output_duty,
		float &entry_pwm, uint8_t &active);

// Slew-rate: 1ms 루프에서 target을 천천히 추종하는 현재 출력값
DoubleF_VALUE slew_pwm;

    //float ki1, kd1;
    float integral1, prev_error1;
    //float ki2, kd2;
    float integral2, prev_error2;
	uint8_t pid_active_m1=0;
	uint8_t pid_active_m2=0;
	uint8_t pid_entry_ticks_m1=0;
	uint8_t pid_entry_ticks_m2=0;
	float prev_raw_target1=0.0f;
	float prev_raw_target2=0.0f;
    float PID_Compute1(float error);
    float PID_Compute2(float error);
    DoubleF_VALUE pidCalibration(uint8_t disable_pid, DoubleF_VALUE input, DoubleF_VALUE pid_pwm);

public:
PWM16();
PWM_DATA pwm;
DoubleF_VALUE rpm;
DoubleF_VALUE target_rpm;
DoubleF_VALUE error_rpm;
DoubleF_VALUE pid_pwm;
DoubleF_VALUE drive_pwm;

// 10ms Update_PWM이 계산한 최종 목표 PWM (1ms slew가 추종할 target)
DoubleF_VALUE target_slew_pwm;

uint8_t brake_on_flag=0;
uint8_t stop_rpm_flag=0;  // BEMF RPM 감속 완료 플래그 (avr_rpm < 400 × 10샘플)
float vref1_measured=2.5f, vref2_measured=2.5f;
float bemf_offset1, bemf_offset2;
uint8_t vref_measure_timeout=VREF_MEASURE_TIME_OUT;
int decelElapsedTime=0;

virtual ~PWM16();
void PWM16_START();
void Update_PWM(uint8_t disable_pid, float target_pwm1, float target_pwm2);
void Measure_BEMF_BridgeDisabled();
void RequestDriveEnable(uint8_t enable, float measured_current_a,
		uint8_t disable_pid);
uint8_t IsElectromagneticBrakeReleased() const {
	return (emb_start_state == EMB_RUN) ? 1U : 0U;
}
uint8_t IsElectromagneticBrakeStarting() const {
	return (emb_start_state == EMB_PRELOAD || emb_start_state == EMB_RELEASE_SETTLE) ? 1U : 0U;
}
uint8_t IsShortBrakeActiveM1() const { return short_brake_active_m1; }
uint8_t IsShortBrakeActiveM2() const { return short_brake_active_m2; }
float LimitElectromagneticBrakeStartPwm(float requested_pwm) const;
void Dual_Motor_set_pwm10(MOTOR_DIRECTION dm_polar, DoubleF_VALUE fSetPwm, uint8_t disable_pid);
//void Get_Motor_Vref(uint8_t time_out);
void CheckBrakeState(float source_pwm1, float source_pwm2, bool brake_delay_elapsed);
	void UpdateShortBrakeControl_1ms(uint8_t brake_m1, uint8_t brake_m2,
		float source_pwm_abs_m1, float source_pwm_abs_m2,
		float target_pwm_abs_m1, float target_pwm_abs_m2);
DoubleF_VALUE GetShortBrakeDuty();
void ResetShortBrakeControl();
void Calibrate_BEMF_Offset();
//void PWM_1ms();
};

#endif /* PWM16_PWM16_H_ */
