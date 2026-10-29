/*
 * foc_control.c
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#include <stdint.h>
#include"foc_control.h"
#include "config.h"
#include "filters.h"
#include "encoder_abz.h"
#include "pid_control.h"
#include "current_sense.h"
#include "park_clarke.h"
#include "main.h" // for last_foc_time, no idea if that will work
#include "bldc_commands.h"

uint32_t last_foc_time;

// need sorting every instance of dt

void foc_bldc_init(FOC *foc, float vdff, float vqff, float idff, float iqff){
    foc->FF_Vd = vdff;
    foc->FF_Vq = vqff;
    foc->FF_Id = idff;
    foc->FF_Iq = iqff;
}

void foc_bldc(FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float target_Iq){

	/* calculate time difference */

	uint32_t current_foc_time = HAL_GetTick();
	float dt = current_foc_time - last_foc_time;
	last_foc_time = current_foc_time;


	/* update encoder readings */

	// get position encoder vals
	encoder_update(enc);

	// get speed inferred val (filtered using lpf)
	encoder_speed(enc, dt, lpf1);

	// get electrical angle measurement
	theta_e_calc(pc,enc);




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
	pc->Vd = PID_calc(target_Id, pid_vd, dt, pc->Id);
	pc->Vq = PID_calc(target_Iq, pid_vq, dt, pc->Iq);





	/* voltage lag compensation */

	// constrain voltage in bounds
	pc->Vd = pc->Vd - target_Id * enc->angular_velocity * motor->Lphase + foc->FF_Vq;
	pc->Vq = pc->Vq - target_Iq * motor->Lphase + foc->FF_Vq;



	/* obtain pwm signals */

	// inv park
	// clark
	// return both voltages
}

