/*
 * pid_control.c
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#include "PID_control.h"
#include "config.h"

#define SPEED_I_SEP   2.0f    // rad/s: only integrate when |error| is below this
#define SPEED_I_FRAC  0.5f
#define SPEED_I_LEAK   0.05f    // s, how quickly the integral drains outside the window

#define PID_SPEED_MODE 1

PID pid;
PID pid_vd;
PID pid_vq;
PID pid_speed;
PID pid_pos;

// initialise pid constants and calculations
void PID_init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max)
{
    pid->Kp = Kp;  pid->Ki = Ki;  pid->Kd = Kd;
    pid->integral = 0.0f; // intialised at 0
    pid->prev_error = 0.0f; // initialised at 0
    pid->out_min = out_min;  pid->out_max = out_max;
    pid->counter = 21; // initialise at wrap for nested loop logic, want to change later
}

//float PID_calc_speed(float target, PID *pid, float dt, float measurement){
//
//    float error = target - measurement;
//
//    // Proportional
//    float P = pid->Kp * error;
//
//    // Integral
//    pid->integral += error * dt;
//    float I = pid->Ki * pid->integral;
//
//    // Derivative
//    float D = pid->Kd * (error - pid->prev_error) / dt;
//    pid->prev_error = error;
//
//    float output = P + I + D;
//
//    // Clamp and anti integral windup
//    if (output > pid->out_max) {
//        output = pid->out_max;
//        pid->integral -= error * dt;
//    } else if (output < pid->out_min) {
//        output = pid->out_min;
//        pid->integral -= error * dt;
//    }
//    // uncomment for uart useful code
////    static uint8_t n = 0;
////    if (++n >= 10) {
////        n = 0;
////        uart_print();      // measured speed, RPM
////    }
//    return output;
//}
float PID_calc_speed(float target, PID *pid, float dt, float measurement)
{
    float error = target - measurement;
    float P = pid->Kp * error;

#if SPEED_PID_MODE == 0
    // plain PI: always integrates, output clamp only, no anti-windup
    pid->integral += error * dt;
    float output = P + pid->Ki * pid->integral;
    if      (output > pid->out_max) output = pid->out_max;
    else if (output < pid->out_min) output = pid->out_min;
    return output;

#elif SPEED_PID_MODE == 1
    // conditional integration: stop integrating only while saturated and still pushing into the limit
    float integral_new = pid->integral + error * dt;
    float output = P + pid->Ki * integral_new;
    if (output > pid->out_max) {
        output = pid->out_max;
        if (error < 0.0f) pid->integral = integral_new;
    } else if (output < pid->out_min) {
        output = pid->out_min;
        if (error > 0.0f) pid->integral = integral_new;
    } else {
        pid->integral = integral_new;
    }
    return output;

#else
    // old version: separation window + leak + integral clamp
    if (fabsf(error) < SPEED_I_SEP) pid->integral += error * dt;
    else                            pid->integral -= pid->integral * (dt / SPEED_I_LEAK);

    float I_max = SPEED_I_FRAC * pid->out_max;
    float I = pid->Ki * pid->integral;
    if (I >  I_max) { I =  I_max; pid->integral =  I_max / pid->Ki; }
    if (I < -I_max) { I = -I_max; pid->integral = -I_max / pid->Ki; }

    float output = P + I;
    if      (output > pid->out_max) output = pid->out_max;
    else if (output < pid->out_min) output = pid->out_min;
    return output;
#endif

}

float PID_calc(float target, PID *pid, float dt, float measurement)
{
    float error = target - measurement;

    // proportional
    float P = pid->Kp * error;

    // integral: compute the candidate value, decide below whether to keep it
    float integral_new = pid->integral + error * dt;
    float I = pid->Ki * integral_new;

    // derivative (skipped when Kd = 0)
    float D = 0.0f;
    if (pid->Kd != 0.0f) {
        D = pid->Kd * (error - pid->prev_error) / dt;
    }
    pid->prev_error = error;

    float output = P + I + D;

    // clamp, with conditional integration (anti-windup)
    if (output > pid->out_max) {
        output = pid->out_max;
        if (error < 0.0f) pid->integral = integral_new;   // error is unwinding it, so allow
    } else if (output < pid->out_min) {
        output = pid->out_min;
        if (error > 0.0f) pid->integral = integral_new;   // same, other side
    } else {
        pid->integral = integral_new;                     // not saturated, integrate normally
    }

    return output;
}
