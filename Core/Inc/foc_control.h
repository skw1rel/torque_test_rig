/*
 * foc_control.h
 *
 *  Created on: 22 Oct 2026
 *      Author: kw1
 */

#ifndef INC_FOC_CONTROL_H_
#define INC_FOC_CONTROL_H_

#include "config.h"
#include "filters.h"
#include "encoder_abz.h"
#include "pid_control.h"
#include "current_sense.h"
#include "park_clarke.h"
#include "main.h"
#include "bldc_commands.h"

typedef struct {

    float FF_Vd;
    float FF_Vq;
    float FF_Id;
    float FF_Iq;

//    float pwm_a;
//    float pwm_b;
//    float pwm_c;

} FOC;

void foc_bldc_init(FOC *foc, float vdff, float vqff, float idff, float iqff); // works for both stepper and bldc
void foc_bldc_align(BLDCMotor *motor, EncoderABZ *enc, ParkClarke *pc, float Vbus, float V_align);
void foc_stepper_align(BLDCMotor *motor, EncoderABZ *enc, ParkClarke *pc, float Vbus, float V_align);
void foc_bldc(FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float target_Iq, float Vbus, float dt);
void foc_stepper(FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float target_Iq, float Vbus, float dt);
void stepper_speed_foc(float target_speed, PID *pid_speed, FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float Vbus, float dt);
void stepper_position_foc(float target_pos, PID *pid_speed, FOC *foc, BLDCMotor *motor, EncoderABZ *enc, LPF *lpf1, ParkClarke *pc, CurrentSense *cs, PID *pid_vd, PID *pid_vq, float Vbus, float dt);

extern FOC foc_maxon;
extern FOC foc_nema17;

extern volatile float target_Iq_cmd;

#endif /* INC_FOC_CONTROL_H_ */
