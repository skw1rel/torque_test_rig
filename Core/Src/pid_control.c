/*
 * pid_control.c
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#include "PID_control.h"
#include "config.h"

PID pid;
PID pid_vd;
PID pid_vq;
PID pid_speed;

// initialise pid constants and calculations
void PID_init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max)
{
    pid->Kp = Kp;  pid->Ki = Ki;  pid->Kd = Kd;
    pid->integral = 0.0f; // intialised at 0
    pid->prev_error = 0.0f; // initialised at 0
    pid->out_min = out_min;  pid->out_max = out_max;
    pid->counter = 21; // initialise at wrap for nested loop logic, want to change later
}

float PID_calc(float target, PID *pid, float dt, float measurement){

    float error = target - measurement;

    // Proportional
    float P = pid->Kp * error;

    // Integral
    pid->integral += error * dt;
    float I = pid->Ki * pid->integral;

    // Derivative
    float D = pid->Kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    float output = P + I + D;

    // Clamp and anti integral windup
    if (output > pid->out_max) {
        output = pid->out_max;
        pid->integral -= error * dt;
    } else if (output < pid->out_min) {
        output = pid->out_min;
        pid->integral -= error * dt;
    }
    // uncomment for uart useful code
//    static uint8_t n = 0;
//    if (++n >= 10) {
//        n = 0;
//        uart_print();      // measured speed, RPM
//    }
    return output;
}
