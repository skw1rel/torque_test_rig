/*
 * StepDir_commands.c
 *
 *  Created on: 15 Dec 2026
 *      Author: kw1
 */

// commands for a step/dir driver functionality eg the DRV8849 Eval Board

/*
 * StepperCommands.c
 *
 *  Created on: 17 Aug 2026
 *      Author: kadewebb
 */

/* Includes */
#include "StepDir_commands.h"
#include "config.h"
#include "main.h"
#include <math.h>

#define arr_frequency_default 1000

extern TIM_HandleTypeDef htim20;

StepDir DRV8849;

/* Functions */

// Initialise motor (now includes nSLEEP / Enable pin on PB11)
void StepDir_init(StepDir *motor, TIM_HandleTypeDef *timer, uint32_t channel,
                  GPIO_TypeDef *dir_port, uint16_t dir_pin,
                  GPIO_TypeDef *en_port, uint16_t en_pin)
{
   motor->timer       = timer;
   motor->channel     = channel;
   motor->dir_port    = dir_port;
   motor->dir_pin     = dir_pin;
   motor->en_port     = en_port;
   motor->en_pin      = en_pin;
   motor->freq        = arr_frequency_default;
//   motor->current_dir = DIRECTION_UNKNOWN;

   HAL_TIM_PWM_Stop(motor->timer, motor->channel);
   HAL_GPIO_WritePin(motor->dir_port, motor->dir_pin, GPIO_PIN_RESET);

   // Wake up DRV8849 (nSLEEP = High / 3.3V on PB11)
   if (motor->en_port != NULL) {
       HAL_GPIO_WritePin(motor->en_port, motor->en_pin, GPIO_PIN_SET);
       HAL_Delay(2); // Wait >1ms for DRV8849 charge pump wake-up
   }
}

// Motor direction
// not used here

// Motor speed (frequency), ARR input
void StepDir_speed(StepDir *motor, uint32_t arr)
{
   if (arr < 2) arr = 2; // Protect DRV8849 1us minimum step pulse width

   motor->freq = arr;
   __HAL_TIM_SET_AUTORELOAD(motor->timer, arr);
   __HAL_TIM_SET_COMPARE(motor->timer, motor->channel, (arr + 1) / 2); // 50% duty cycle
}

// Motor speed in rad/s (converts rad/s -> ARR and sets direction)
//int StepDir_speed_rads(StepDir *motor, float omega_rad_s)
//{
//
//    // Set direction from sign of omega_rad_s
////    if (omega_rad_s > 0.0f) {
////        stepper_direction(motor, CLOCKWISE);
////    } else {
////        stepper_direction(motor, ANTICLOCKWISE);
////        omega_rad_s = -omega_rad_s;
////    }
//
//    // Calculate required step frequency (Hz) and ARR
//    // Adjust STEPPER_STEPS_PER_REV & STEPPER_TIMER_TICK_HZ in config.h
//    float step_freq_hz = (omega_rad_s / (2.0f * (float)M_PI)) * STEPPER_STEPS_PER_REV;
//    uint32_t arr = (uint32_t)(STEPPER_TIMER_TICK_HZ / step_freq_hz) - 1;
//
//    stepper_speed(motor, arr);
//    stepper_start(motor);
//
//    return no_fault;
//}

// Motor start
void StepDir_start(StepDir *motor)
{
   if (motor->en_port != NULL) {
       motor->en_port->BSRR = motor->en_pin; // Ensure nSLEEP/EN is High (3.3V)
   }
   HAL_TIM_PWM_Start(motor->timer, motor->channel);
}

// Motor stop (stops pulses; holds position while nSLEEP remains high)
void StepDir_stop(StepDir *motor)
{
   HAL_TIM_PWM_Stop(motor->timer, motor->channel);
}
