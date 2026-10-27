/*
 * foc_control.h
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#ifndef INC_FOC_CONTROL_H_
#define INC_FOC_CONTROL_H_

void foc_bldc(){

	/* calculate time difference */

	// dt =




	/* update encoder readings */

	// encoder_update();
	// encoder_speed_calc(lpf);
	// theta_e_calc();




	/* constrain current target */

	// current_target = (currentinbounds) + FF_Iq



	/* obtain current reading d&q */

	// obtain pointers ia ib
	// clarke transform
	// park transform
	// 2x lpf



	/* pid on voltages */

	// 2x pid


	/* voltage lag compensation */

	// constrain voltage in bounds
	// vd = vd-id_target*shaftvelocity*npp*Lq + vd_ff
	// vq = vq-...*Ld + vq_ff



	/* obtain pwm signals */

	// inv park
	// clark
	// return both voltages
}

void foc_stepper(){

	/* calculate time difference */

	// dt =




	/* update encoder readings */

	// encoder_update();
	// encoder_speed_calc(lpf);
	// theta_e_calc();




	/* constrain current target */

	// current_target = (currentinbounds) + FF_Iq



	/* obtain current reading d&q */

	// obtain pointers ia ib
	// clarke transform
	// park transform
	// 2x lpf



	/* pid on voltages */

	// 2x pid


	/* voltage lag compensation */

	// constrain voltage in bounds
	// vd = vd-id_target*shaftvelocity*npp*Lq + vd_ff
	// vq = vq-...*Ld + vq_ff



	/* obtain pwm signals */

	// inv park
	// clark
	// return both voltages
}


#endif /* INC_FOC_CONTROL_H_ */
