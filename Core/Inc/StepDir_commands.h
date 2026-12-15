/*
 * StepDir_commands.h
 *
 *  Created on: 15 Dec 2026
 *      Author: kw1
 */

#ifndef INC_STEPDIR_COMMANDS_H_
#define INC_STEPDIR_COMMANDS_H_

#include <stdint.h>
#include "tim.h"

typedef struct {
    TIM_HandleTypeDef *timer;
    uint32_t channel;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    GPIO_TypeDef *en_port;     // Added for PB11 (3.3V nSLEEP/EN)
    uint16_t en_pin;           // Added for PB11
    uint32_t freq;
//    StepperDirection current_dir;
} StepDir;

extern StepDir DRV8849;

void StepDir_init(StepDir *motor, TIM_HandleTypeDef *timer, uint32_t channel,
                  GPIO_TypeDef *dir_port, uint16_t dir_pin,
                  GPIO_TypeDef *en_port, uint16_t en_pin);
//int  StepDir_direction(StepperMotor *motor, StepperDirection direction);
void StepDir_speed(StepDir *motor, uint32_t arr);
//int  StepDir_speed_rads(StepDir *motor, float omega_rad_s);
void StepDir_start(StepDir *motor);
void StepDir_stop(StepDir *motor);



//void StepDir_init(&DRV8849, &htim20, TIM_CHANNEL_1,
//                  GPIOB, GPIO_PIN_1, GPIOB, GPIO_PIN_11);










#endif /* INC_STEPDIR_COMMANDS_H_ */
