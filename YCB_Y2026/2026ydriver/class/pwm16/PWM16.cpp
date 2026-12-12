/*
 * PWM16.cpp
 *
 *  Created on: Dec 31, 2023
 *      Author: thpark
 */
#include "extern.h"
#include "PWM16.h"
#include <math.h>


PWM16 *pPWM;

#define INTEGRAL_MAX_LIMIT 500.0f   // 적분값 최대 제한 (Ki 기여 최대 0.024 수준 유지)
float PWM16::PID_Compute1(float error) {
	float kp=pidCONF.Kp;
	//float derivative1 = error - prev_error1;
	//float rpm_to_pwm_scale = 1.0f / MOTOR_MAX_RPM;  // 3600rpm 기준이면 약 0.00028

	// 적분 Anti-windup: 적분값이 너무 커지지 않도록 제한
	integral1 += error;
	
	// 적분값 제한 (Anti-windup)
	if (integral1 > INTEGRAL_MAX_LIMIT) integral1 = INTEGRAL_MAX_LIMIT;
	if (integral1 < -INTEGRAL_MAX_LIMIT) integral1 = -INTEGRAL_MAX_LIMIT;
	
    prev_error1 = error;
    //float error = target_rpm - current_rpm;
    //float pwm = rpm_to_pwm_scale * kp * error;
    float pwm = pidCONF.rpm_to_pwm_scale * (kp * error+ pidCONF.Ki * integral1);
    //float pwm = rpm_to_pwm_scale * (kp * error+ ki * integral + kd * derivative);
    return pwm;
    //return kp * error + ki * integral + kd * derivative;
}

float PWM16::PID_Compute2(float error) {

	float kp=pidCONF.Kp;
    //float derivative2 = error - prev_error2;
    //pDataClass->rpm_to_pwm_scale = 1.0f / MOTOR_MAX_RPM;  // 3600rpm 기준이면 약 0.00028
    
    integral2 += error;
    
    // 적분값 제한 (Anti-windup)
	if (integral2 > INTEGRAL_MAX_LIMIT) integral2 = INTEGRAL_MAX_LIMIT;
	if (integral2 < -INTEGRAL_MAX_LIMIT) integral2 = -INTEGRAL_MAX_LIMIT;
    
    prev_error2 = error;
    //float error = target_rpm - current_rpm;
    //float pwm = rpm_to_pwm_scale * kp * error;
    float pwm = pidCONF.rpm_to_pwm_scale * (kp * error+ pidCONF.Ki * integral2);
    //float pwm = rpm_to_pwm_scale * (kp * error+ ki * integral + kd * derivative);
    return pwm;
    //return kp * error + ki * integral + kd * derivative;
}

PWM16::PWM16()
{
	// TODO Auto-generated constructor stub
	PWM16_START();
	pidCONF.Kp=SystemModel::PID.Kp;
	pidCONF.Ki=SystemModel::PID.Ki;
	pidCONF.Kd=SystemModel::PID.Kd;
	integral1=integral2=0;
	m1_value=0.0f;
	m2_value=0.0f;  // 초기화 추가
	// bemf_offset is input-referred; startup calibration replaces these
	// nominal values with the measured PC4/PC5 midpoint.
	bemf_offset1=BEMF_ADC_ZERO_VOLTAGE/OPAMP_GAIN;
	bemf_offset2=BEMF_ADC_ZERO_VOLTAGE/OPAMP_GAIN;
	rpm.f1=0.0f;
	rpm.f2=0.0f;  // 재부팅 직후 쓰레기값 방지
	observed_rpm.f1=0.0f;
	observed_rpm.f2=0.0f;
	drive_pwm.f1=0.0f;
	drive_pwm.f2=0.0f;
}

PWM16::~PWM16()
{
	// TODO Auto-generated destructor stub
}

void PWM16::PWM16_START()
{
	HAL_GPIO_WritePin(pSD_GPIO_Port, pSD_Pin, GPIO_PIN_RESET);
	DisableAllFETs_Dual();
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim3,TIM_CHANNEL_4);

	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim2,TIM_CHANNEL_4);
}


void PWM16::DisableAllFETs_Dual(){
	htim2.Instance->CCR1=0;
	htim2.Instance->CCR2=1024;//invert
	htim2.Instance->CCR3=0;
	htim2.Instance->CCR4=1024;//invert

	htim3.Instance->CCR1=0;
	htim3.Instance->CCR2=1024;//invert
	htim3.Instance->CCR3=0;
	htim3.Instance->CCR4=1024;//invert
}

void PWM16::Calibrate_BEMF_Offset() {
    float adc_raw1, adc_raw2;
    uint32_t sum1 = 0, sum2 = 0;
    const int samples = 100;

    DisableAllFETs_Dual(); // 모든 FET 비활성화 (정지 상태 보장)

    // Average the raw DMA samples: the filtered ladcValue starts at 0 and is
    // still converging here, and a 16-bit sum overflows (100 x ~2000).
    for (int i = 0; i < samples; i++) {
        sum1 += adc_buf[8];
        sum2 += adc_buf[9];
        HAL_Delay(1); // 1ms 대기
    }

    adc_raw1 = (float)sum1 / (float)samples;
    adc_raw2 = (float)sum2 / (float)samples;

    bemf_offset1 = (adc_raw1 / 4095.0f) * 3.3f / OPAMP_GAIN;
    bemf_offset2 = (adc_raw2 / 4095.0f) * 3.3f / OPAMP_GAIN;

    printf("BEMF offset calibrated: %.1f / %.1f\r\n", bemf_offset1, bemf_offset2);
}

DoubleF_VALUE PWM16::Dual_Motor_GetVelocty(){
#if 1
	const uint8_t samples = 3;
	float motor_spec_voltage = pDataClass->batt.motor_spec_voltage;
	if(motor_spec_voltage < 1.0f)
		motor_spec_voltage = DEFAULT_BATTERY_VOLTAGE;
	const float bemf_to_rpm = MOTOR_MAX_RPM / motor_spec_voltage;
	uint32_t adc_sum1 = 0;
	uint32_t adc_sum2 = 0;

	// Keep the FET-off window short: while all FETs are off the winding
	// current freewheels through the body diodes into the DC-link and pumps
	// the bus voltage up, which matters most on a fully charged battery.
	// 50 us settle was too short: sampling landed inside the diode-freewheel
	// transient and gave +/-25% rpm jitter. 80 us settle + 10 us gaps also
	// spans distinct ADC conversions so the 3-sample average is real.
	DisableAllFETs_Dual();
	delay_us(80);
	for(uint8_t i = 0; i < samples; i++) {
		adc_sum1 += adc_buf[8];
		adc_sum2 += adc_buf[9];
		delay_us(10);
	}

	float adc1 = (float)adc_sum1 / (float)samples;
	float adc2 = (float)adc_sum2 / (float)samples;
	// At zero drive PWM the instantaneous ADC can briefly collapse to the
	// midpoint even while the rotor is still coasting. The 10 ms filtered BEMF
	// retains the decaying motor voltage and avoids a false 700 RPM -> 0 jump.
	if(fabsf(pDataClass->inputRaw.target_pwm.f1) <= 0.05f
			&& fabsf(rpm.f1) >= MOTOR_MIN_RPM)
		adc1 = (float)pDataClass->ladcValue[8];
	if(fabsf(pDataClass->inputRaw.target_pwm.f2) <= 0.05f
			&& fabsf(rpm.f2) >= MOTOR_MIN_RPM)
		adc2 = (float)pDataClass->ladcValue[9];
	const float bemf1 = (adc1 / 4095.0f) * 3.3f / OPAMP_GAIN;
	const float bemf2 = (adc2 / 4095.0f) * 3.3f / OPAMP_GAIN;
	static float filtered_rpm1 = 0.0f;
	static float filtered_rpm2 = 0.0f;

	auto calculate_rpm = [bemf_to_rpm](float bemf, float offset,
			float target_pwm,
			float previous_rpm) -> float {

		float value = fabsf(bemf - offset) * bemf_to_rpm;
		bool reverse;
		// BEMF cannot measure direction: the drive sign (target_pwm) wins and
		// while coasting the previous rotation sign is kept (GPIO FNR unused).
		if(target_pwm < -0.01f) reverse = true;
		else if(target_pwm > 0.01f) reverse = false;
		else reverse = (previous_rpm < 0.0f);
		// Stopped-state hysteresis: floating-terminal noise reaches ~1.5x
		// MOTOR_MIN_RPM, so leaving the zero state without a drive command
		// requires 2x. Once rotating, track down to MOTOR_MIN_RPM as before.
		float detect_rpm = MOTOR_MIN_RPM;
		if(previous_rpm == 0.0f && fabsf(target_pwm) <= 0.05f)
			detect_rpm = MOTOR_MIN_RPM * 2.0f;
		if(value < detect_rpm) return 0.0f;
		if(value > MOTOR_MAX_RPM) value = MOTOR_MAX_RPM;

		return reverse ? -value : value;
	};

	float rpm1 = calculate_rpm(bemf1, bemf_offset1,
			pDataClass->inputRaw.target_pwm.f1,
			filtered_rpm1);
	float rpm2 = calculate_rpm(bemf2, bemf_offset2,
			pDataClass->inputRaw.target_pwm.f2,
			filtered_rpm2);

	auto filter_rpm = [](float value, float &filtered, float target_pwm) -> float {
		// Physical slew limit: the shaft cannot change hundreds of rpm in one
		// 10 ms tick, so clamp each sample before the IIR filter. A lone zero
		// while driving fast is BEMF noise, not a stop; it enters the slew
		// path and ramps down instead of resetting, so a real stall still
		// reaches zero within a few ticks.
		const float max_step = 300.0f;
		const uint8_t hold_zero = (value == 0.0f)
				&& fabsf(target_pwm) > 0.10f
				&& fabsf(filtered) > 2.0f * MOTOR_MIN_RPM;
		if(value == 0.0f && !hold_zero) {
			filtered = 0.0f;
		}
		else if(value != 0.0f && filtered * value < 0.0f) {
			filtered = value;
		}
		else {
			float limited = value;
			if(limited > filtered + max_step) limited = filtered + max_step;
			else if(limited < filtered - max_step) limited = filtered - max_step;
			const float target_rpm = fabsf(target_pwm) * CONTROL_TARGET_MAX_RPM;
			const float alpha = target_rpm < PID_LOW_SPEED_THRESHOLD
					? RPM_FILTER_ALPHA_LOW_SPEED : RPM_FILTER_ALPHA_NORMAL;
			filtered += alpha * (limited - filtered);
		}
		return filtered;
	};

	DoubleF_VALUE measured_rpm;
	measured_rpm.f1 = filter_rpm(rpm1, filtered_rpm1,
			pDataClass->inputRaw.target_pwm.f1);
	measured_rpm.f2 = filter_rpm(rpm2, filtered_rpm2,
			pDataClass->inputRaw.target_pwm.f2);
	// Low-speed BEMF is noisy. Blend it with a PWM motor model for display
	// only; never use this estimate for PID, stall detection or braking.
	auto observe_rpm = [](float raw_rpm, float actual_pwm) -> float {
		const float magnitude = fabsf(raw_rpm);
		float bemf_weight = (magnitude - 300.0f) / 400.0f;
		if(bemf_weight < 0.10f) bemf_weight = 0.10f;
		if(bemf_weight > 1.00f) bemf_weight = 1.00f;
		const float model_rpm = actual_pwm * CONTROL_TARGET_MAX_RPM;
		return bemf_weight * raw_rpm + (1.0f - bemf_weight) * model_rpm;
	};
	observed_rpm.f1 = observe_rpm(measured_rpm.f1, drive_pwm.f1);
	observed_rpm.f2 = observe_rpm(measured_rpm.f2, drive_pwm.f2);
	return measured_rpm;
#else
	uint16_t adc_raw1;
	uint16_t sum1 = 0;
	const int samples = 10;
	DoubleF_VALUE _rpm;
	float BEMF_GAIN = MOTOR_MAX_RPM/24.0f;//pDataClass->batt.motor_spec_voltage;//150.0f; //3600rpm/24V
	float vf1_measured;
	float vBEMF1;
	float m_rpm1,m_rpm2;
	//offset를 정의 기존거(LM2904(2opAMP)-BEMF 수정한거)
	//bemf_offset1=42.51f;
	//bemf_offset2=42.01f;
//(LM2902(4opAMP)-BEMF 수정한거)
	//bemf_offset1=43.82f;
	//bemf_offset2=43.29f;
    // offset 통일 (평균값 사용)
	DisableAllFETs_Dual();
	delay_us(50);

    for (int i = 0; i < samples; i++) {
        sum1 += pDataClass->ladcValue[8];
        sum2 += pDataClass->ladcValue[9];
        HAL_Delay(1); // 1ms 대기
    }

    adc_raw1 = sum1 / samples;

	vf1_measured = (adc_raw1 / 4095.0f) * 3.3f/OPAMP_GAIN;

	vBEMF1 = fabsf(vf1_measured-bemf_offset1);

    m_rpm1=(vBEMF1*BEMF_GAIN);
    m_rpm2=0.0f;

    if(pDataClass->inputRaw.target_pwm.f1 < -0.01f) {
    	m_rpm1 = -m_rpm1;
    }
    else if(pDataClass->inputRaw.target_pwm.f1 <= 0.01f) {
    	m_rpm1 = 0.0f;
    }
//ff rr motor rpm differ++
 //   if(m_rpm1<0) m_rpm1 *=(0.915f);
 //   if(m_rpm2<0) m_rpm2 *=(0.915f);
//ff rr motor rpm differ--

    if (fabsf(m_rpm1) < MOTOR_MIN_RPM) m_rpm1 = 0.0f;
    if (fabsf(m_rpm2) < MOTOR_MIN_RPM) m_rpm2 = 0.0f;

    if(m_rpm1>=MOTOR_MAX_RPM) m_rpm1=MOTOR_MAX_RPM;
    if(m_rpm1<=-MOTOR_MAX_RPM) m_rpm1=-MOTOR_MAX_RPM;
    if(m_rpm2>=MOTOR_MAX_RPM) m_rpm2=MOTOR_MAX_RPM;

    // Spike filter: 속도 '급락'만 차단 (BEMF 노이즈), 증가(가속)는 자유 통과
    // 이전값 대비 크기가 40% 이상 갑자기 줄어들면 1샘플 노이즈로 판단
    static float prev_bem_rpm1 = 0.0f, prev_bem_rpm2 = 0.0f;
    float mag1 = fabsf(m_rpm1), prev_mag1 = fabsf(prev_bem_rpm1);
    float mag2 = fabsf(m_rpm2), prev_mag2 = fabsf(prev_bem_rpm2);
    if (m_rpm1 == 0.0f) {
        prev_bem_rpm1 = 0.0f;
    } else if (prev_mag1 > 0.0f && (prev_mag1 - mag1) > prev_mag1 * 0.40f) {
        m_rpm1 = prev_bem_rpm1;  // sudden drop blocked: BEMF noise
    } else {
        prev_bem_rpm1 = m_rpm1;
    }
    if (m_rpm2 == 0.0f) {
        prev_bem_rpm2 = 0.0f;
    } else if (prev_mag2 > 0.0f && (prev_mag2 - mag2) > prev_mag2 * 0.40f) {
        m_rpm2 = prev_bem_rpm2;  // sudden drop blocked: BEMF noise
    } else {
        prev_bem_rpm2 = m_rpm2;
    }

	_rpm.f1=m_rpm1;
	_rpm.f2=m_rpm2;
    //cprintf(C_RED,"@@@@ vf1_measured: %.2f^%.2f rpm(%.0f|%.0f) vBEMF( %.2f| %.2f) vf_measured(%.2f|%.2f) bemf_offset(%.2f|%.2f)\r\n",vf1_measured, vf2_measured, _rpm.f1, _rpm.f2, vBEMF1, vBEMF2, vf1_measured, vf2_measured, bemf_offset1, bemf_offset2);
	return _rpm;
#endif
}


void PWM16::Dual_Motor_set_pwm10(MOTOR_DIRECTION dm_polar, DoubleF_VALUE fSetPwm, uint8_t disable_pid)
{
	int mLeftMotorPwm, mRigjtMotorPwm;
	int pwm1=0,pwm2=0,pwm3=0,pwm4=0,pwm5=0,pwm6=0,pwm7=0,pwm8=0;
	uint8_t dir1, dir2;

	mLeftMotorPwm =  (int)(fminf(fabsf(fSetPwm.f1), 1.0f) * FET_MAX);
    mRigjtMotorPwm = (int)(fminf(fabsf(fSetPwm.f2), 1.0f) * FET_MAX);

    // 부호 → 정방향(0), 역방향(1)
    uint8_t raw_dir1 = (fSetPwm.f1 >= 0.0f) ? 0 : 1;
    uint8_t raw_dir2 = (fSetPwm.f2 >= 0.0f) ? 0 : 1;

    // polar 적용: 물리적 방향 반전 여부
    dir1 = (dm_polar.m1_dir == 1) ? !raw_dir1 : raw_dir1;
    dir2 = (dm_polar.m2_dir == 1) ? !raw_dir2 : raw_dir2;

    // 방향 변경 시 데드타임 확보
    if ((dir1 != prev_direction1) || (dir2 != prev_direction2)) {
        DisableAllFETs_Dual();
        delay_us(5); // μs 단위 데드타임 확보
    }
    prev_direction1 = dir1;
    prev_direction2 = dir2;

    if(disable_pid) {
        const float rpm_per_count = MOTOR_MAX_RPM / FET_MAX;
        rpm.f1 = copysignf(mLeftMotorPwm * rpm_per_count, fSetPwm.f1);
        rpm.f2 = copysignf(mRigjtMotorPwm * rpm_per_count, fSetPwm.f2);
        observed_rpm = rpm;
    }
    else {
		//BEMF++
		// Seed the stopped-voltage midpoint before the first BEMF calculation.
		if(mLeftMotorPwm == 0 && bemf_offset1 == 0.0f)
			bemf_offset1 = ((float)adc_buf[8] / 4095.0f) * 3.3f / OPAMP_GAIN;
		if(mRigjtMotorPwm == 0 && bemf_offset2 == 0.0f)
			bemf_offset2 = ((float)adc_buf[9] / 4095.0f) * 3.3f / OPAMP_GAIN;

		// Continue measuring BEMF while the motor is coasting after drive PWM
		// reaches zero. The measured speed is also used by the stop brake logic.
		rpm = Dual_Motor_GetVelocty();

		// Each stopped motor tracks its own BEMF midpoint independently.
		if(mLeftMotorPwm == 0 && fabsf(rpm.f1) < MOTOR_MIN_RPM) {
			float offset = ((float)adc_buf[8] / 4095.0f) * 3.3f / OPAMP_GAIN;
			if(bemf_offset1 == 0.0f) bemf_offset1 = offset;
			else bemf_offset1 += 0.05f * (offset - bemf_offset1);
			rpm.f1 = 0.0f;
		}
		if(mRigjtMotorPwm == 0 && fabsf(rpm.f2) < MOTOR_MIN_RPM) {
			float offset = ((float)adc_buf[9] / 4095.0f) * 3.3f / OPAMP_GAIN;
			if(bemf_offset2 == 0.0f) bemf_offset2 = offset;
			else bemf_offset2 += 0.05f * (offset - bemf_offset2);
			rpm.f2 = 0.0f;
		}
		// Recovery from a corrupted midpoint: a wrong offset keeps the computed
		// rpm above MOTOR_MIN_RPM forever, which blocks the rpm-gated tracking
		// above (rpm pegs at MOTOR_MAX_RPM). After 3 s of continuous zero drive
		// the motor is mechanically stopped, so re-track regardless of rpm.
		static uint16_t zero_pwm_ticks1 = 0, zero_pwm_ticks2 = 0;
		if(mLeftMotorPwm == 0) { if(zero_pwm_ticks1 < 60000) zero_pwm_ticks1++; }
		else zero_pwm_ticks1 = 0;
		if(mRigjtMotorPwm == 0) { if(zero_pwm_ticks2 < 60000) zero_pwm_ticks2++; }
		else zero_pwm_ticks2 = 0;
		if(zero_pwm_ticks1 > 300 && fabsf(rpm.f1) >= MOTOR_MIN_RPM) {
			float offset = ((float)adc_buf[8] / 4095.0f) * 3.3f / OPAMP_GAIN;
			bemf_offset1 += 0.05f * (offset - bemf_offset1);
		}
		if(zero_pwm_ticks2 > 300 && fabsf(rpm.f2) >= MOTOR_MIN_RPM) {
			float offset = ((float)adc_buf[9] / 4095.0f) * 3.3f / OPAMP_GAIN;
			bemf_offset2 += 0.05f * (offset - bemf_offset2);
		}
		//BEMF--
    }

//M1
	if(mLeftMotorPwm > 0)
	{
		if(dir1==0){
			pwm1=pwm2=mLeftMotorPwm;
			pwm2=pwm1+PWM_DAED_TIME;
		}
		else {
			pwm3=pwm4=mLeftMotorPwm;
			pwm4=pwm3+PWM_DAED_TIME;
		}
	}
	else {
		// Inverted low-side channels must be off at zero drive.
		pwm2 = pwm4 = 1024;
	}
//M2
	if(mRigjtMotorPwm > 0)
	{
		if(dir2==0){
			pwm5=pwm6=mRigjtMotorPwm;
			pwm6=pwm5+PWM_DAED_TIME;
		}
		else {
			pwm7=pwm8=mRigjtMotorPwm;
			pwm8=pwm7+PWM_DAED_TIME;
		}
	}
	else {
		pwm6 = pwm8 = 1024;
	}
	htim3.Instance->CCR1=pwm1;
	htim3.Instance->CCR2=pwm2;
	htim3.Instance->CCR3=pwm3;
	htim3.Instance->CCR4=pwm4;

	htim2.Instance->CCR1=pwm5;
	htim2.Instance->CCR2=pwm6;
	htim2.Instance->CCR3=pwm7;
	htim2.Instance->CCR4=pwm8;
}

void PWM16::ApplyShortBrakeDuty(uint8_t brake_m1, float duty_m1,
		uint8_t brake_m2, float duty_m2)
{
	if(duty_m1 < 0.0f) duty_m1 = 0.0f;
	if(duty_m1 > 1.0f) duty_m1 = 1.0f;
	if(duty_m2 < 0.0f) duty_m2 = 0.0f;
	if(duty_m2 > 1.0f) duty_m2 = 1.0f;

	/*
	 * High-side outputs remain OFF. The low-side channels use LOW polarity:
	 * CCR=1024 is coast and CCR=0 is full low-side short braking.
	 */
	if(brake_m1) {
		uint16_t ccr_m1 = (uint16_t)((1.0f - duty_m1)
				* (float)SHORT_BRAKE_PWM_PERIOD);
		htim3.Instance->CCR1 = 0;
		htim3.Instance->CCR2 = ccr_m1;
		htim3.Instance->CCR3 = 0;
		htim3.Instance->CCR4 = ccr_m1;
	}
	if(brake_m2) {
		uint16_t ccr_m2 = (uint16_t)((1.0f - duty_m2)
				* (float)SHORT_BRAKE_PWM_PERIOD);
		htim2.Instance->CCR1 = 0;
		htim2.Instance->CCR2 = ccr_m2;
		htim2.Instance->CCR3 = 0;
		htim2.Instance->CCR4 = ccr_m2;
	}
}

void PWM16::ResetShortBrakeControl()
{
	short_brake_base_duty_m1 = 0.0f;
	short_brake_base_duty_m2 = 0.0f;
	short_brake_duty_m1 = 0.0f;
	short_brake_duty_m2 = 0.0f;
	short_brake_applied_duty_m1 = 0.0f;
	short_brake_applied_duty_m2 = 0.0f;
	short_brake_entry_pwm_m1 = 0.0f;
	short_brake_entry_pwm_m2 = 0.0f;
	short_brake_active_m1 = 0;
	short_brake_active_m2 = 0;
}

DoubleF_VALUE PWM16::GetShortBrakeDuty()
{
	DoubleF_VALUE duty;
	duty.f1 = short_brake_applied_duty_m1;
	duty.f2 = short_brake_applied_duty_m2;
	return duty;
}

float PWM16::UpdateOneShortBrake_1ms(uint8_t brake_request,
		float source_pwm_abs, float target_pwm_abs,
		float &base_duty, float &output_duty,
		float &entry_pwm, uint8_t &active)
{
	if(!brake_request) {
		base_duty = 0.0f;
		output_duty = 0.0f;
		entry_pwm = 0.0f;
		active = 0;
		return 0.0f;
	}

	if(!active) {
		active = 1;
		base_duty = SHORT_BRAKE_INITIAL_DUTY;
		output_duty = SHORT_BRAKE_INITIAL_DUTY;
		entry_pwm = target_pwm_abs;
		if(entry_pwm < 0.05f) entry_pwm = 0.05f;
	}

	// Normal brake feel follows the existing deceleration trajectory instead
	// of an independent time ramp.
	float decel_progress = 1.0f - (target_pwm_abs / entry_pwm);
	if(decel_progress < SHORT_BRAKE_INITIAL_DUTY) {
		decel_progress = SHORT_BRAKE_INITIAL_DUTY;
	}
	if(decel_progress > 1.0f) decel_progress = 1.0f;

	// Taper braking near zero command to avoid a continuous full short.
	if(target_pwm_abs < SHORT_BRAKE_LOW_SPEED_PWM) {
		float low_speed_scale =
				target_pwm_abs / SHORT_BRAKE_LOW_SPEED_PWM;
		decel_progress *= low_speed_scale;
		if(decel_progress < SHORT_BRAKE_INITIAL_DUTY)
			decel_progress = SHORT_BRAKE_INITIAL_DUTY;
	}
	base_duty = decel_progress;

	float target_duty = base_duty;

	// Use the difference between the ramped target and the requested command.
	float command_drop = target_pwm_abs - source_pwm_abs;
	if(command_drop < 0.0f) command_drop = 0.0f;
	float feedforward_duty = (entry_pwm > 0.05f)
			? (command_drop / entry_pwm) * SHORT_BRAKE_FEEDFORWARD_GAIN
			: 0.0f;
	if(feedforward_duty > SHORT_BRAKE_FEEDFORWARD_MAX)
		feedforward_duty = SHORT_BRAKE_FEEDFORWARD_MAX;
	if(feedforward_duty > target_duty) target_duty = feedforward_duty;

	if(target_duty > 1.0f) target_duty = 1.0f;

	if(target_duty < 0.0f) target_duty = 0.0f;

	float rise_step = SHORT_BRAKE_RAMP_PER_MS;
	if(feedforward_duty > output_duty) {
		rise_step = SHORT_BRAKE_FEEDFORWARD_STEP;
	}
	if(output_duty < target_duty) {
		// Slew toward the target duty to avoid a torque step.
		output_duty += rise_step;
		if(output_duty > target_duty) output_duty = target_duty;
	}
	else if(output_duty > target_duty) {
		// Release braking gradually to avoid a torque step.
		float release_step = (target_pwm_abs < SHORT_BRAKE_LOW_SPEED_PWM)
				? SHORT_BRAKE_LOW_SPEED_RELEASE
				: SHORT_BRAKE_DUTY_RELEASE_STEP;
		output_duty -= release_step;
		if(output_duty < target_duty) output_duty = target_duty;
	}

	return output_duty;
}

void PWM16::UpdateShortBrakeControl_1ms(uint8_t brake_m1, uint8_t brake_m2,
		float source_pwm_abs_m1, float source_pwm_abs_m2,
		float target_pwm_abs_m1, float target_pwm_abs_m2)
{
    // Applied mechanical brake also holds both motors at 100% low-side short.
    // Protection is checked by the caller before reaching this controller.
    if(brake_on_flag && emb_start_state == EMB_APPLIED) {
        short_brake_active_m1 = short_brake_active_m2 = 1U;
        short_brake_applied_duty_m1 = short_brake_applied_duty_m2 = 1.0f;
        ApplyShortBrakeDuty(1U, 1.0f, 1U, 1.0f);
        return;
    }

	if(!brake_m1 && !brake_m2) {
		ResetShortBrakeControl();
		return;
	}

	float duty_m1 = UpdateOneShortBrake_1ms(brake_m1,
			source_pwm_abs_m1, target_pwm_abs_m1,
			short_brake_base_duty_m1, short_brake_duty_m1,
			short_brake_entry_pwm_m1,
			short_brake_active_m1);
	float duty_m2 = UpdateOneShortBrake_1ms(brake_m2,
			source_pwm_abs_m2, target_pwm_abs_m2,
			short_brake_base_duty_m2, short_brake_duty_m2,
			short_brake_entry_pwm_m2,
			short_brake_active_m2);

	short_brake_applied_duty_m1 = brake_m1 ? duty_m1 : 0.0f;
	short_brake_applied_duty_m2 = brake_m2 ? duty_m2 : 0.0f;
	ApplyShortBrakeDuty(brake_m1, short_brake_applied_duty_m1,
			brake_m2, short_brake_applied_duty_m2);
}

DoubleF_VALUE PWM16::pidCalibration(uint8_t disable_pid, DoubleF_VALUE input, DoubleF_VALUE pid_pwm)
{
    DoubleF_VALUE result;
    
    if (disable_pid) {
        result = input;
    } else {
        result.f1 = input.f1 + pid_pwm.f1;
        result.f2 = input.f2 + pid_pwm.f2;
        
        // PWM 제한
        if (result.f1 > 1.0f) result.f1 = 1.0f;
        if (result.f1 < -1.0f) result.f1 = -1.0f;
        if (result.f2 > 1.0f) result.f2 = 1.0f;
        if (result.f2 < -1.0f) result.f2 = -1.0f;
    }
    
    return result;
}

void PWM16::Update_PWM(uint8_t disable_pid, float target_pwm1, float target_pwm2)
{
	disable_pid = (disable_pid != 0U || SystemModel::PID.disable) ? 1U : 0U;
	MOTOR_DIRECTION md_polarity;
	DoubleF_VALUE set_pwm;
    DoubleF_VALUE raw_target_pwm;
    DoubleF_VALUE out_pwm;

    md_polarity.m1_dir = pDataClass->motor1_polarity;
    md_polarity.m2_dir = pDataClass->motor2_polarity;
	// NOTE: CheckBrakeState는 ten_millisec_routine()에서 Update_PWM 호출 후 별도 호출됨
	// 이곳에서 중복 호출 시 brake 타이머가 2배 속도로 감소하는 버그 발생 → 제거

	raw_target_pwm.f1 = target_pwm1;  // -1.0~1.0
	raw_target_pwm.f2 = target_pwm2;
	
	// 스로틀 정지 구간에서는 PID 적분 동결 (Anti-windup)
	if (stop_throttle) {
		integral1 = 0;
		integral2 = 0;
	}

    float current_rpm1  = pDataClass->inputRaw.rpm.f1;
    float current_rpm2  = pDataClass->inputRaw.rpm.f2;

    // 보호: 비정상 rpm 값 방지
    if (isnan(current_rpm1) || fabsf(current_rpm1) > 100000.0f) current_rpm1 = 0.0f;
    if (isnan(current_rpm2) || fabsf(current_rpm2) > 100000.0f) current_rpm2 = 0.0f;

    // Convert the operator command to the measured motor-speed range.
    // MOTOR_MAX_RPM is also used by the BEMF conversion, so changing it here
    // would change the measured RPM itself. Keep a separate control target.
    target_rpm.f1 = raw_target_pwm.f1 * CONTROL_TARGET_MAX_RPM;
    target_rpm.f2 = raw_target_pwm.f2 * CONTROL_TARGET_MAX_RPM;

    // Dual_Motor_GetVelocty() already returns signed RPM:
    // forward is positive and reverse is negative. Applying motor polarity
    // again here reverses the measured sign twice and makes reverse-direction
    // RPM error incorrect.
    error_rpm.f1 = target_rpm.f1 - current_rpm1;
    error_rpm.f2 = target_rpm.f2 - current_rpm2;
    
    // BEMF speed is unreliable near standstill.  Keep feed-forward/S-curve
    // control below 500 rpm and enter closed loop only after both target and
    // measured speed exceed 600 rpm.  Direction reversal also re-arms PID.
    auto update_pid_gate = [](float target, float measured, uint8_t &active,
			uint8_t &entry_ticks) -> uint8_t {
		const uint8_t same_direction = (target * measured) > 0.0f;
		if(active) {
			if(!same_direction || fabsf(target) < PID_LOW_SPEED_THRESHOLD
					|| fabsf(measured) < PID_LOW_SPEED_THRESHOLD) {
				active = 0;
				entry_ticks = 0;
			}
		}
		else if(same_direction && fabsf(target) >= PID_LOW_SPEED_EXIT_THRESHOLD
				&& fabsf(measured) >= PID_LOW_SPEED_EXIT_THRESHOLD) {
			active = 1;
			entry_ticks = PID_ENTRY_LIMIT_TICKS;
		}
		return active;
	};

    const uint8_t pid_gate_m1 = update_pid_gate(target_rpm.f1, current_rpm1,
			pid_active_m1, pid_entry_ticks_m1);
    const uint8_t pid_gate_m2 = update_pid_gate(target_rpm.f2, current_rpm2,
			pid_active_m2, pid_entry_ticks_m2);

    // Small errors are BEMF measurement noise, not real speed deviation.
    auto deadband = [](float error) -> float {
		return (fabsf(error) < PID_ERROR_DEADBAND_RPM) ? 0.0f : error;
	};

    // While the command ramp is still moving, the S-curve leads the motor;
    // wide PID authority there only amplifies the ramp-lag error.
    const uint8_t ramping_m1 =
			fabsf(raw_target_pwm.f1 - prev_raw_target1) > PID_RAMP_DETECT_STEP;
    const uint8_t ramping_m2 =
			fabsf(raw_target_pwm.f2 - prev_raw_target2) > PID_RAMP_DETECT_STEP;
    prev_raw_target1 = raw_target_pwm.f1;
    prev_raw_target2 = raw_target_pwm.f2;

    const float pid_prev1 = pid_pwm.f1;
    const float pid_prev2 = pid_pwm.f2;

    // Stop, explicit disable, and low-speed operation reset the integrator.
    if (disable_pid || stop_throttle) {
        pid_pwm.f1 = 0.0f;
        pid_pwm.f2 = 0.0f;
		integral1 = integral2 = 0.0f;
		pid_active_m1 = pid_active_m2 = 0;
		pid_entry_ticks_m1 = pid_entry_ticks_m2 = 0;
    }
    else {
		if(pid_gate_m1) pid_pwm.f1 = PID_Compute1(deadband(error_rpm.f1));
		else { pid_pwm.f1 = 0.0f; integral1 = 0.0f; prev_error1 = error_rpm.f1; }
		if(pid_gate_m2) pid_pwm.f2 = PID_Compute2(deadband(error_rpm.f2));
		else { pid_pwm.f2 = 0.0f; integral2 = 0.0f; prev_error2 = error_rpm.f2; }
    }

    // Limit the correction to +/-5% right after PID entry and while the
    // command ramp is active; allow +/-20% only in steady state.
    const float pid_limit1 = (pid_entry_ticks_m1 || ramping_m1)
			? PID_ENTRY_CORRECTION_LIMIT : PID_NORMAL_CORRECTION_LIMIT;
    const float pid_limit2 = (pid_entry_ticks_m2 || ramping_m2)
			? PID_ENTRY_CORRECTION_LIMIT : PID_NORMAL_CORRECTION_LIMIT;
    pid_pwm.f1 = fmaxf(fminf(pid_pwm.f1, pid_limit1), -pid_limit1);
    pid_pwm.f2 = fmaxf(fminf(pid_pwm.f2, pid_limit2), -pid_limit2);

    // Slew-limit the applied correction so one noisy RPM sample cannot step
    // the drive PWM. Reset paths above (0.0f) still converge within a few
    // ticks through the same limiter.
    if(!disable_pid && !stop_throttle) {
		pid_pwm.f1 = fmaxf(fminf(pid_pwm.f1, pid_prev1 + PID_OUTPUT_SLEW_PER_10MS),
				pid_prev1 - PID_OUTPUT_SLEW_PER_10MS);
		pid_pwm.f2 = fmaxf(fminf(pid_pwm.f2, pid_prev2 + PID_OUTPUT_SLEW_PER_10MS),
				pid_prev2 - PID_OUTPUT_SLEW_PER_10MS);
    }
	if(pid_active_m1 && pid_entry_ticks_m1) pid_entry_ticks_m1--;
	if(pid_active_m2 && pid_entry_ticks_m2) pid_entry_ticks_m2--;

    // [전속도 PID] 저속/고속 구분 없이 스로틀 입력이 있으면 항상 PID 보정 적용
    // - 고속 부하 보상: 스로틀 80%에서 부하로 RPM 저하 시 자동 보정
    // - 스로틀 100% 포화 구간은 클램프로 인해 보정 불가 (물리적 한계)
    // - stop_throttle 구간은 적분 windup 방지를 위해 비활성

#if 1
    // PID 출력 보정 적용: 전속도 구간 (스로틀 있을 때 항상)
    if(disable_pid || stop_throttle){
        out_pwm = raw_target_pwm;
    }
    else
    {
		 out_pwm=pidCalibration(disable_pid, raw_target_pwm, pid_pwm);
    }
#else
    out_pwm=raw_target_pwm;
#endif

    // 데드존 적용
    if (fabsf(out_pwm.f1) < DEADZONE_THRESHOLD) out_pwm.f1 = 0.0f;
    if (fabsf(out_pwm.f2) < DEADZONE_THRESHOLD) out_pwm.f2 = 0.0f;

    // 범위 제한
    out_pwm.f1 = fmaxf(fminf(out_pwm.f1, 1.0f), -1.0f);
    out_pwm.f2 = fmaxf(fminf(out_pwm.f2, 1.0f), -1.0f);

    set_pwm.f1 = out_pwm.f1;
    set_pwm.f2 = out_pwm.f2;

   // printf("set_pwm[%.2f^%.2f] out_pwm[%.2f^%.2f] pid_pwm[%.2f^%.2f]\r\n",set_pwm.f1, set_pwm.f2, out_pwm.f1, out_pwm.f2, pid_pwm.f1, pid_pwm.f2);

    // PRELOAD is the only state allowed to drive against the applied
    // mechanical brake. Its command is limited before reaching this method.
    if(brake_on_flag && emb_start_state != EMB_PRELOAD) {
        set_pwm.f1 = set_pwm.f2 = 0;
        integral1 = integral2 = 0;
    }

    // Store the actual drive command for control diagnostics.
    drive_pwm = set_pwm;

    //printf("POLARITY: m1_dir[%d] m2_dir[%d] jenhujin[%d]\r\n",  md_polarity.m1_dir, md_polarity.m2_dir, pDataClass->ctl_pwm.io.ctrl_relay.jenhujin);
    // 듀얼 모터 PWM 출력 적용
    Dual_Motor_set_pwm10(md_polarity, set_pwm, disable_pid);

#if 0
    printf("@TogStop[%d^%d] curRPM[%+05d^%+05d] targetPWM[%+03.2f^%+03.2f] targetRPM[%+05d^%+05d] errRPM[%+05d^%+05d] pidPWM[%+03.2f^%+03.2f] setPWM[%+03.2f^%+03.2f] BK_delay[%02d] stopRPM[%d] stopTHRO[%d]  ovCNT[%02d] avrRPM[%+05d^%+05d] bakF[%d]\r\n",
			pDataClass->inputRaw.io.ctrl_relay.u8, 0,
			(int)rpm.f1, (int)rpm.f2,raw_target_pwm.f1, raw_target_pwm.f2,
			(int)target_rpm.f1, (int)target_rpm.f2,
			(int)error_rpm.f1, (int)error_rpm.f2,
			pid_pwm.f1, pid_pwm.f2,	set_pwm.f1, set_pwm.f2,
			(int)pDataClass->brake_delay, stop_rpm_flag, stop_throttle, over_cnt,(int)avr_rpm.f1, (int)avr_rpm.f2, brake_on_flag);
#endif
}

float PWM16::LimitElectromagneticBrakeStartPwm(float requested_pwm) const
{
	if(!IsElectromagneticBrakeStarting()) return 0.0f;

	float pwm_limit = emb_preload_overcurrent
			? EMB_PRELOAD_DERATED_PWM : EMB_PRELOAD_PWM;
	if(emb_start_state == EMB_PRELOAD) {
		// Build holding torque smoothly instead of applying a 15% step.
		float phase = (float)emb_start_ticks / (float)EMB_PRELOAD_TICKS;
		if(phase < 0.0f) phase = 0.0f;
		if(phase > 1.0f) phase = 1.0f;
		pwm_limit *= phase;
	}
	return copysignf(fminf(fabsf(requested_pwm), pwm_limit), requested_pwm);
}

void PWM16::RequestDriveEnable(uint8_t enable, float measured_current_a,
		uint8_t disable_pid)
{
	if(!enable) return;
	if(disable_pid) {
		// Open-loop control starts without preload or brake-release settling.
		ResetShortBrakeControl();
		brake_on_flag = 0;
		emb_start_state = EMB_RUN;
		emb_start_ticks = 0;
		emb_preload_overcurrent = 0;
		return;
	}
	if(brake_on_flag && emb_start_state != EMB_PRELOAD) {
		emb_start_state = EMB_APPLIED;
		emb_start_ticks = 0;
	}

	// Do not reset the start timer on a brief current peak; that caused an
	// unpredictable delayed launch. Derate only the preload command instead.
	emb_preload_overcurrent =
			(measured_current_a > EMB_PRELOAD_MAX_CURRENT_A) ? 1U : 0U;

	switch(emb_start_state) {
	case EMB_APPLIED:
		// Release the brake on the first drive request.
		ResetShortBrakeControl();
		brake_on_flag = 0;
		emb_start_state = EMB_RUN;
		emb_start_ticks = 0;
		break;
	case EMB_PRELOAD:
		if(++emb_start_ticks >= EMB_PRELOAD_TICKS) {
			brake_on_flag = 0;
			emb_start_state = EMB_RELEASE_SETTLE;
			emb_start_ticks = 0;
		}
		break;
	case EMB_RELEASE_SETTLE:
		if(++emb_start_ticks >= EMB_RELEASE_SETTLE_TICKS) {
			emb_start_state = EMB_RUN;
			emb_start_ticks = 0;
		}
		break;
	case EMB_RUN:
	default:
		break;
	}

	m1_stop_pwm = m2_stop_pwm = 0;
	m1_stop_rpm = m2_stop_rpm = 0;
	m1_over_cnt = m2_over_cnt = EMB_STOP_CONFIRM_TICKS;
	stop_throttle = 0;
	if(pDataClass != 0) pDataClass->sysFlag.stop_throttle = 0;
}

void PWM16::CheckBrakeState(float source_pwm1, float source_pwm2, bool brake_delay_elapsed)
{
    // The apply delay starts from the source-command zero transition, not
    // from completion of the target/drive PWM deceleration ramp.
    m1_stop_pwm = (source_pwm1 == 0.0f);
    m2_stop_pwm = (source_pwm2 == 0.0f);
    stop_throttle = (m1_stop_pwm && m2_stop_pwm) ? 1U : 0U;
    pDataClass->sysFlag.stop_throttle = stop_throttle;

    // RPM remains diagnostic; it does not postpone mechanical brake application.
    avr_rpm.f1 = get_m1_filter(rpm.f1);
    avr_rpm.f2 = get_m2_filter(rpm.f2);
    m1_stop_rpm = (fabsf(avr_rpm.f1) < EMB_APPLY_MAX_RPM);
    m2_stop_rpm = (fabsf(avr_rpm.f2) < EMB_APPLY_MAX_RPM);
    stop_rpm_flag = (m1_stop_rpm && m2_stop_rpm) ? 1U : 0U;

    if(!stop_throttle) {
        integral1 = integral2 = 0.0f;
        return;
    }

    // Use elapsed time rather than task calls, which can be delayed by UART.
    if(!brake_delay_elapsed) {
        return;
    }
    brake_on_flag = 1;
    emb_start_state = EMB_APPLIED;
    emb_start_ticks = 0;
    emb_preload_overcurrent = 0;
}

float PWM16::get_m1_filter(float value)
{
  m1_value=(m1_value*(1-FILTER_SENSITIVITY))+(value*FILTER_SENSITIVITY);
  return m1_value;
}

float PWM16::get_m2_filter(float value)
{
  m2_value=(m2_value*(1-FILTER_SENSITIVITY))+(value*FILTER_SENSITIVITY);
  return m2_value;
}
