/*
 * bldc_commands.c
 *
 *  Created on: 20 Oct 2026
 *      Author: kw1
 */


/* Includes */
#include "bldc_commands.h"
#include "config.h"
#include "main.h"
#include <math.h>
#include "park_clarke.h"

#ifndef M_PI
#define M_PI 3.14159265358979f
#endif

#define TWO_PI          (2.0f * M_PI)

BLDCMotor maxon;
BLDCMotor nema17;

/* Functions */
// initialise motor
void bldc_init(BLDCMotor *motor, int num_pp, float L, float R, float V, float I, TIM_HandleTypeDef *pwm_timer, TIM_HandleTypeDef *update_timer,
               uint32_t ch_a, uint32_t ch_b, uint32_t ch_c,
               GPIO_TypeDef *en_port, uint16_t en_pins)
{
   motor->pwm_timer    = pwm_timer;
   motor->update_timer = update_timer;
   motor->channel_a    = ch_a;
   motor->channel_b    = ch_b;
   motor->channel_c    = ch_c;
   motor->en_port      = en_port;
   motor->en_pins      = en_pins;

   motor->Vnom = V;
   motor->Imax = I;
   motor->Lphase = L;
   motor->Rphase = R;
   motor->Npp = num_pp;

   motor->arr              = BLDC_ARR;
   motor->mid_duty         = BLDC_ARR / 2.0f; // division by 2 to get 50% duty
   motor->update_freq_hz   = BLDC_UPDATE_HZ;
   motor->electrical_angle = 0.0f;
   motor->current_dir      = BLDC_CLOCKWISE;
   motor->running          = 0;
   motor->step_size        = 0.0f;

   bldc_amplitude(motor, bldc_amp_default);
   bldc_speed(motor, bldc_freq_default);

   HAL_TIM_Base_Stop_IT(motor->update_timer);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_a);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_b);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_c);
   HAL_GPIO_WritePin(motor->en_port, motor->en_pins, GPIO_PIN_RESET);
}

// motor direction
void bldc_direction(BLDCMotor *motor, BLDCDirection direction)
{
	// direction logic: reverse the sine rotation by flipping the step sign
	if (motor->current_dir != direction)
	{
	if (direction == BLDC_CLOCKWISE) {
			motor->step_size = fabsf(motor->step_size);
		}
		else if (direction == BLDC_ANTICLOCKWISE) {
			motor->step_size = -fabsf(motor->step_size);
		}
		motor->current_dir = direction;
	}
}

// motor speed: electrical frequency in Hz (mechanical rpm = elec_hz * 60 / pole_pairs)
void bldc_speed(BLDCMotor *motor, float elec_freq_hz)
{
   if (elec_freq_hz < 0.0f) elec_freq_hz = 0.0f;
   motor->elec_freq_hz = elec_freq_hz;

   float step = TWO_PI * elec_freq_hz / motor->update_freq_hz; // rad per tick
   motor->step_size = (motor->current_dir == BLDC_ANTICLOCKWISE) ? -step : step;
}

// motor amplitude (voltage): 0.0 - 1.0 of ARR peak. Keep low to avoid overcurrent/heating
void bldc_amplitude(BLDCMotor *motor, float pct)
{
   if (pct < amplitude_min)  pct = amplitude_min;
   if (pct > amplitude_max) pct = amplitude_max; // safety clamping of amplitude
   motor->amplitude_pct = pct;
   motor->amplitude     = motor->arr * pct;
}

// motor start
void bldc_start(BLDCMotor *motor)
{
   // enable half-bridges
   HAL_GPIO_WritePin(motor->en_port, motor->en_pins, GPIO_PIN_SET);

   // start PWM on all three phases
   HAL_TIM_PWM_Start(motor->pwm_timer, motor->channel_a);
   HAL_TIM_PWM_Start(motor->pwm_timer, motor->channel_b);
   HAL_TIM_PWM_Start(motor->pwm_timer, motor->channel_c);

   // start the sine update interrupt
   motor->running = 1;
   HAL_TIM_Base_Start_IT(motor->update_timer);
}

// motor stop
void bldc_stop(BLDCMotor *motor)
{
   motor->running = 0;
   HAL_TIM_Base_Stop_IT(motor->update_timer);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_a);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_b);
   HAL_TIM_PWM_Stop(motor->pwm_timer, motor->channel_c);
   HAL_GPIO_WritePin(motor->en_port, motor->en_pins, GPIO_PIN_RESET);
}

// sine update: call from HAL_TIM_PeriodElapsedCallback (TIM3)
void bldc_update(BLDCMotor *motor)
{
   if (!motor->running) return;

   //	advance electrical angle (step_size is signed for direction)
   motor->electrical_angle += motor->step_size;
   if (motor->electrical_angle >= TWO_PI)      motor->electrical_angle -= TWO_PI;
   else if (motor->electrical_angle < 0.0f)    motor->electrical_angle += TWO_PI;

   //	120-degree phase-shifted sine waves
   float a = motor->electrical_angle;
   uint32_t duty_A = (uint32_t)(motor->mid_duty + motor->amplitude * sinf(a));
   uint32_t duty_B = (uint32_t)(motor->mid_duty + motor->amplitude * sinf(a - PHASE_SHIFT));
   uint32_t duty_C = (uint32_t)(motor->mid_duty + motor->amplitude * sinf(a + PHASE_SHIFT));

   //	write compare registers
   __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_a, duty_A);
   __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_b, duty_B);
   __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_c, duty_C);
}


void spwm_update(BLDCMotor *motor, ParkClarke *pc, float Vbus) {

	// protect against div by 0
	if (Vbus < 1.0f) return;

    // Correct scaling using full 18V DC supply reference
    float Ua = pc->v_a / Vbus;
    float Ub = pc->v_b / Vbus;
    float Uc = pc->v_c / Vbus;

    // Shift [-0.5, +0.5] to [0.0, 1.0] for timer duty cycles
    float da = Ua + 0.5f;
    float db = Ub + 0.5f;
    float dc = Uc + 0.5f;

    // clamping
    if (da < 0.0f) da = 0.0f; else if (da > 1.0f) da = 1.0f;
    if (db < 0.0f) db = 0.0f; else if (db > 1.0f) db = 1.0f;
    if (dc < 0.0f) dc = 0.0f; else if (dc > 1.0f) dc = 1.0f;

    uint32_t dc_a = (uint32_t)(da * motor->arr);
    uint32_t dc_b = (uint32_t)(db * motor->arr);
    uint32_t dc_c = (uint32_t)(dc * motor->arr);

    // write to motor
    __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_a, dc_a);
    __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_b, dc_b);
    __HAL_TIM_SET_COMPARE(motor->pwm_timer, motor->channel_c, dc_c);

}
