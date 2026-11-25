/*
 * foc_control.c
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#include <stdint.h>
#include"foc_control.h"

#define foc_align_ramp_max 100 // increments of 1 to reach this number, with 1 moving at interval of foc_align_ramp_rate ms
#define foc_align_ramp_rate 10 //ms
#define foc_align_settle_time 500 //ms

volatile float target_Iq_cmd = 0.0f;

FOC foc_maxon;
FOC foc_nema17;

// init command for both stepper and bldc

void foc_bldc_init(FOC *foc, float vdff, float vqff, float idff, float iqff){
    foc->FF_Vd = vdff;
    foc->FF_Vq = vqff;
    foc->FF_Id = idff;
    foc->FF_Iq = iqff;
}

void foc_bldc_align(BLDCMotor *motor, EncoderABZ *enc, ParkClarke *pc, float Vbus, float V_align) // keep V_align small at first
{
    pc->Vq = 0.0f;
    pc->theta_e = 0.0f;              // use whatever your angle field is called
    pc->sin_theta = 0.0f;            // sin(0), cos(0), if your inv_park uses cached values
    pc->cos_theta = 1.0f;

    // ramp the voltage so the rotor doesn't snap violently
    for (int i = 1; i <= foc_align_ramp_max; i++) {
        pc->Vd = V_align * (i / (float)foc_align_ramp_max);
        inv_park_transform(pc);
        inv_clarke_transform(pc);
        spwm_update(motor, pc, Vbus);
        HAL_Delay(foc_align_ramp_rate);               // ~1 s ramp
    }

    HAL_Delay(foc_align_settle_time);                  // let it settle and stop oscillating

    encoder_update(enc);
    // record offset, see below

    pc->Vd = 0.0f;
}

void foc_stepper_align(BLDCMotor *motor, EncoderABZ *enc, ParkClarke *pc, float Vbus, float V_align){
    // fixed d-axis vector at electrical angle 0 (all on coil A)
    pc->Vq = 0.0f;
    pc->theta_e = 0;
    pc->theta_e_rad = 0.0f;
    pc->sin_theta = 0.0f;
    pc->cos_theta = 1.0f;

    // ramp voltage preventing unsafe snap in to place
    for (int i = 1; i <= foc_align_ramp_max; i++) {
        pc->Vd = V_align * (i / (float)foc_align_ramp_max);
        inv_park_transform(pc);        // v_alpha = Vd, v_beta = 0
    	pc->v_a = pc->v_alpha;    // coil A: V_A - V_C
    	pc->v_b = pc->v_beta;     // coil B: V_B - V_C
    	pc->v_c = 0.0f;			  // common leg: duty = 0.5
        spwm_update(motor, pc, Vbus);
        HAL_Delay(foc_align_ramp_rate);
    }

    HAL_Delay(500);                    // let it settle

    // record the offset: make theta_e read 0 at this rotor position
    encoder_update(enc);
    pc->offset_e = 0;                  // must be 0 before measuring
    theta_e_calc(pc, enc, motor->Npp);
    pc->offset_e = (uint16_t)(0u - pc->theta_e);

    // release: zero voltage (50% duty on all three legs)
    pc->Vd = 0.0f;
    pc->Vq = 0.0f;
    inv_park_transform(pc);
	pc->v_a = pc->v_alpha;   // coil A voltage (V_A - V_C)
	pc->v_b = pc->v_beta;    // coil B voltage (V_B - V_C)
	pc->v_c = 0.0f;
    spwm_update(motor, pc, Vbus);
}

void foc_bldc(FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float target_Iq, float Vbus, float dt){

	/* update encoder readings */

	// get position encoder vals
	encoder_update(enc);

	// get speed inferred val (filtered using lpf)
	encoder_speed(enc, dt, lpf1);

	// get electrical angle measurement
	theta_e_calc(pc,enc,motor->Npp);




	/* constrain and prepare current target */

	if (target_Iq > motor->Imax){
		target_Iq = motor->Imax;
	}
	target_Iq += foc->FF_Iq; // add feedforward current Iq

	float target_Id = foc->FF_Id; // add feedforward current Id



	/* obtain current reading d&q */

	// clarke transform, obtains pointers ia ib
	clarke_transform(pc, cs);

	// park transform
	park_transform(pc);

	// ADD LP x2 HERE IF NECESSARY



	/* pid on current to get output voltage */

	// 2x pid
//	pc->Vd = PID_calc(target_Id, pid_vd, dt, pc->Id);
//	pc->Vq = PID_calc(target_Iq, pid_vq, dt, pc->Iq);

	pc->Vd = 0.0f;
	pc->Vq = 1.5f;



	/* voltage lag compensation */

	// constrain voltage in bounds
//	pc->Vd = pc->Vd - (target_Iq * enc->angular_velocity * motor->Npp * motor->Lphase) + foc->FF_Vd;
//	pc->Vq = pc->Vq + (target_Id * enc->angular_velocity * motor->Npp * motor->Lphase)  + foc->FF_Vq;

	// clamping
	float Vqd_max = 0.5f * Vbus;
	if (pc->Vd >  Vqd_max) pc->Vd =  Vqd_max;
	if (pc->Vd < -Vqd_max) pc->Vd = -Vqd_max;
	float Vq_lim = sqrtf(Vqd_max*Vqd_max - pc->Vd*pc->Vd);
	if (pc->Vq >  Vq_lim) pc->Vq =  Vq_lim;
	if (pc->Vq < -Vq_lim) pc->Vq = -Vq_lim;



	/* obtain pwm signals */

	// inv park

	inv_park_transform(pc);
	inv_clarke_transform(pc);

	// update motor
	spwm_update(motor, pc, Vbus);
}

void foc_stepper(FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float target_Iq, float Vbus, float dt){

	/* update encoder readings */

	// get position encoder vals
	encoder_update(enc);
	// get speed inferred val (filtered using lpf)
	//encoder_speed(enc, dt, lpf1);

	// get electrical angle measurement
	theta_e_calc(pc,enc,motor->Npp);




	/* constrain and prepare current target */

	if (target_Iq > motor->Imax){
		target_Iq = motor->Imax;
	}
	target_Iq += foc->FF_Iq; // add feedforward current Iq
	target_Iq_cmd = target_Iq;
	float target_Id = foc->FF_Id; // add feedforward current Id



	/* obtain current reading d&q */

	// changes made due to removal of clarke transform
	pc->i_alpha = cs->i_a;
	pc->i_beta  = cs->i_b;

	// park transform
	park_transform(pc);

	// ADD LP x2 HERE IF NECESSARY



	/* pid on current to get output voltage */

	// 2x pid
	pc->Vd = PID_calc(target_Id, pid_vd, dt, pc->Id);
	pc->Vq = PID_calc(target_Iq, pid_vq, dt, pc->Iq);

	//pc->Vd = 0.0f;
	//pc->Vq = -1.5f;





	/* voltage lag compensation */

	// constrain voltage in bounds
//	pc->Vd = pc->Vd - (target_Iq * enc->angular_velocity * motor->Npp * motor->Lphase) + foc->FF_Vd;
//	pc->Vq = pc->Vq + (target_Id * enc->angular_velocity * motor->Npp * motor->Lphase)  + foc->FF_Vq;

	// clamping
	float Vqd_max = 0.5f * Vbus;
	if (pc->Vd >  Vqd_max) pc->Vd =  Vqd_max;
	if (pc->Vd < -Vqd_max) pc->Vd = -Vqd_max;
	float Vq_lim = sqrtf(Vqd_max*Vqd_max - pc->Vd*pc->Vd);
	if (pc->Vq >  Vq_lim) pc->Vq =  Vq_lim;
	if (pc->Vq < -Vq_lim) pc->Vq = -Vq_lim;



	/* obtain pwm signals */

	// inv park

	inv_park_transform(pc);

	// replacement for missing clarke transform
	pc->v_a = pc->v_alpha;   // coil A voltage (V_A - V_C)
	pc->v_b = pc->v_beta;    // coil B voltage (V_B - V_C)
	pc->v_c = 0.0f;          // common leg, 50% duty

	// update motor
	spwm_update(motor, pc, Vbus);
}

// pid speed loop implementation
void stepper_speed_foc(float target_speed, PID *pid_speed, FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float Vbus, float dt){

	static float target_Iq = 0;

	if (pid_speed->counter > 10){
		encoder_pll_update(enc, &pll, dt * 10, PLL_WN);
		//encoder_speed(enc, dt * 10, lpf1);


		static float speed_ref = 0.0f;
		static uint8_t ref_init = 0;
		if (!ref_init) { speed_ref = enc->angular_velocity; ref_init = 1; }

		float step = 300.0f * dt * 10;                       // 300 rad/s^2, since this block runs every 10 ticks
		if      (target_speed > speed_ref + step) speed_ref += step;
		else if (target_speed < speed_ref - step) speed_ref -= step;
		else                                      speed_ref  = target_speed;



		target_Iq = PID_calc_speed(speed_ref, pid_speed, dt * 10, enc->angular_velocity);
		pid_speed->counter = 1;
	}


	foc_stepper(foc, motor, enc, lpf1, pc, cs, pid_vd, pid_vq, target_Iq, Vbus, dt);
	pid_speed->counter ++;
	//GPIOB->ODR ^= GPIO_PIN_5; // testing sample rate purposes
}
//
//float stepper_position_foc(float target_position, PID *pid_speed, FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float Vbus, float dt){
//
//	static float target_speed = 0;
//
//	if (pid_speed->counter > 200){
//		enc->rad
//		target_speed = PID_calc_speed(target_speed, pid_speed, dt * 200, enc->rad);
//
//	return target_speed
//	}
//}

void stepper_position_foc(float target_pos, PID *pid_speed, FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float Vbus, float dt){

	static float   target_Iq    = 0.0f;
	static float   target_speed = 0.0f;   // held between position updates
	static uint8_t pos_div      = 0;

	if (pid_speed->counter > 10){

		// outer loop: runs every 5th speed update (every 50 FOC ticks)
		if (++pos_div >= 5){
			pos_div = 0;

			float pos_err = target_pos - enc->rad;
			if (fabsf(pos_err) < position_deadband) pos_err = 0.0f;

			target_speed = kp_position * pos_err;
			if (target_speed >  position_loop_max_speed) target_speed =  position_loop_max_speed;
			if (target_speed < -position_loop_max_speed) target_speed = -position_loop_max_speed;
		}

		// middle loop: speed PI, every 10 FOC ticks as before
		encoder_speed(enc, dt * 10, lpf1);
		target_Iq = PID_calc_speed(target_speed, pid_speed, dt * 10, enc->angular_velocity);
		pid_speed->counter = 1;
	}

	foc_stepper(foc, motor, enc, lpf1, pc, cs, pid_vd, pid_vq, target_Iq, Vbus, dt);
	pid_speed->counter++;
}
