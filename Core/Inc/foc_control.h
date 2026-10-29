/*
 * foc_control.h
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#ifndef INC_FOC_CONTROL_H_
#define INC_FOC_CONTROL_H_

extern uint32_t last_foc_time;

typedef struct {
    float FF_Vd;
    float FF_Vq;
    float FF_Id;
    float FF_Iq;
} FOC;

extern FOC foc;

#endif /* INC_FOC_CONTROL_H_ */
