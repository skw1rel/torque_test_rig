/*
 * park_clarke.h
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#ifndef INC_PARK_CLARKE_H_
#define INC_PARK_CLARKE_H_

#include <stdint.h>
#include "config.h"

#define theta2rad (6.28318531f / 65536.0f)
#define one_over_root_three 0.5773503f

typedef struct {
	// input
	float i_alpha;
	float i_beta;

	// output
	float Id;
	float Iq;

	// inverse input
	float Vd;
	float Vq;

	// inverse output
	float v_alpha;
	float v_beta;

	// electrical angles
	uint16_t npp; // number of pole pairs
	uint16_t theta_m; // mechanical shaft angle
	uint16_t theta_e; // electrical angle
	float theta_e_rad;
	uint16_t offset_e;
	float sin_theta;
	float cos_theta;

} ParkClarke;

extern ParkClarke pc; // maxon

void ParkTransform_init(ParkClarke *pc, int num_pole_pairs);
void theta_e_calc (ParkClarke *pc/*, QuadEncoder *enc*/);
void trig_init(void);
void park_transform_calc(ParkClarke *pc);
void inv_park_transform_calc(ParkClarke *pc);

#endif /* INC_PARK_CLARKE_H_ */
