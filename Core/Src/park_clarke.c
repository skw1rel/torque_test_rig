/*
 * park_clarke.c
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#include "park_clarke.h"
#include "config.h"
#include "current_sense.h"
#include <math.h>


ParkClarke pc; // maxon

void ParkTransform_init(ParkClarke *pc){
	pc->offset_e = 0;
}

void theta_e_calc (ParkClarke *pc, EncoderABZ *enc, uint16_t npp){

	// function requires encoder reading already updated
	uint16_t counts = (uint16_t)(enc->counter & 0x0FFF);
    pc->theta_m = (uint16_t)(counts << 4); // conversion of encoder reading in line with Npp
    pc->theta_e = (uint16_t)((uint32_t)pc->theta_m * npp);

    pc->theta_e = (uint16_t)(pc->theta_e + pc->offset_e);

    // find theta in radians, thought this might be useful later?
    pc->theta_e_rad = (float)pc->theta_e * theta2rad;

}

// i need to make both clarke transform functions sign change with rotor direction sign

void park_transform(ParkClarke *pc){

	pc->sin_theta = sinf(pc->theta_e_rad);
	pc->cos_theta = cosf(pc->theta_e_rad);

	pc->Id =  pc->i_alpha * pc->cos_theta + pc->i_beta * pc->sin_theta; // numerical calculation for park transformation
	pc->Iq = -pc->i_alpha * pc->sin_theta + pc->i_beta * pc->cos_theta; // numerical calculation for park transformation

}

void inv_park_transform(ParkClarke *pc){

	pc->v_alpha = pc->Vd * pc->cos_theta - pc->Vq * pc->sin_theta; // numerical calculation for inverse park transformation
	pc->v_beta  = pc->Vd * pc->sin_theta + pc->Vq * pc->cos_theta; // numerical calculation for inverse park transformation
}

// i need to make both clarke transform functions sign change with rotor direction sign


void clarke_transform(ParkClarke *pc, CurrentSense *cs){
	pc->i_alpha = cs->i_a;
	pc->i_beta = one_over_root_three * (cs->i_a + (2.0f * cs->i_b)); // numerical calculation for clarke transformation
}

void inv_clarke_transform(ParkClarke *pc) {
    pc->v_a = pc->v_alpha;
    pc->v_b = -0.5f * pc->v_alpha + (root_three_over_two * pc->v_beta); // numerical calculation for inverse clarke transformation
    pc->v_c = -0.5f * pc->v_alpha - (root_three_over_two * pc->v_beta); // numerical calculation for inverse clarke transformation
}
