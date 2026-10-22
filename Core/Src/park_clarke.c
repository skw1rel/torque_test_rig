/*
 * park_clarke.c
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#include "park_clarke.h"
#include "config.h"
#include "bldc_commands.h"
#include "current_sense.h"
#include <math.h>

ParkClarke pc; // maxon

void ParkTransform_init(ParkClarke *pc, int num_pole_pairs){
	pc->npp = num_pole_pairs;
	pc->offset_e = 0;
}

void theta_e_calc (ParkClarke *pc/*, QuadEncoder *enc*/){

	// function requires encoder reading already updated
	uint16_t counts = (uint16_t)0;//(enc->counter & 0x0FFF);
    pc->theta_m = (uint16_t)(counts << 4);
    pc->theta_e = (uint16_t)((uint32_t)pc->theta_m * pc->npp);

    //if (enc->direction == ANTICLOCKWISE) pc->theta_e = (uint16_t)(-pc->theta_e);

    pc->theta_e = (uint16_t)(pc->theta_e + pc->offset_e);

    // find theta in radians, thought this might be useful later?
    pc->theta_e_rad = (float)pc->theta_e * theta2rad;

}

void park_transform(ParkClarke *pc){

	pc->sin_theta = sinf(pc->theta_e_rad);
	pc->cos_theta = cosf(pc->theta_e_rad);

	pc->Id =  pc->i_alpha * pc->cos_theta + pc->i_beta * pc->sin_theta;
	pc->Iq = -pc->i_alpha * pc->sin_theta + pc->i_beta * pc->cos_theta;

}

void inv_park_transform(ParkClarke *pc){

	pc->v_alpha = pc->Vd * pc->cos_theta - pc->Vq * pc->sin_theta;
	pc->v_beta  = pc->Vd * pc->sin_theta + pc->Vq * pc->cos_theta;
}

void clarke_transform(ParkClarke *pc, CurrentSense *cs){
	pc->i_alpha = cs->i_a;
	pc->i_beta = one_over_root_three * (cs->i_a + (2.0f * cs->i_b));

}
