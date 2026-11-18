/*
 * pid_control.h
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#ifndef INC_PID_CONTROL_H_
#define INC_PID_CONTROL_H_

#include <math.h>

// global variables and what have you
typedef struct {
    float Kp, Ki, Kd;        // gains
    float integral;          // accumulated error
    float prev_error;        // for the derivative term
    float out_min, out_max;   // actuator limits
    int counter;
} PID;

extern PID pid; // speed pid1
extern PID pid_vd;
extern PID pid_vq;
extern PID pid_speed;
extern PID pid_pos;

void PID_init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max);
float PID_calc(float target, PID *pid, float dt, float measurement);
float PID_calc_speed(float target, PID *pid, float dt, float measurement);

#endif /* INC_PID_CONTROL_H_ */
