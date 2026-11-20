/*
 * bldc_commands.h
 *
 *  Created on: 20 Oct 2026
 *      Author: kw1
 */

#ifndef INC_BLDC_COMMANDS_H_
#define INC_BLDC_COMMANDS_H_

#include "main.h"
#include <stdint.h>

typedef struct ParkClarke ParkClarke;

typedef enum {
    BLDC_DIRECTION_UNKNOWN = 0,
    BLDC_CLOCKWISE,
    BLDC_ANTICLOCKWISE
} BLDCDirection;

typedef struct {
    TIM_HandleTypeDef *pwm_timer;     // TIM1 (3 PWM channels, centre aligned)
    TIM_HandleTypeDef *update_timer;  // TIM3 (fires the sine update interrupt)
    uint32_t channel_a;
    uint32_t channel_b;
    uint32_t channel_c;
    GPIO_TypeDef *en_port;            // EV6540H enable pins (PA5, PA6, PA7)
    uint16_t en_pins;

    uint16_t Npp;
    float Lphase;
    float Rphase;
    float Imax;
    float Vnom;

    float arr;                        // PWM ARR value (8499)
    float mid_duty;                   // 50% duty baseline
    float amplitude_pct;              // 0.0 - 1.0 of ARR
    float amplitude;                  // amplitude in timer counts
    float electrical_angle;           // rad
    float step_size;                  // rad per update tick (signed by direction)
    float update_freq_hz;             // update interrupt rate
    float elec_freq_hz;               // commanded electrical frequency
    BLDCDirection current_dir;
    uint8_t running;
} BLDCMotor;


extern BLDCMotor maxon;
extern BLDCMotor nema17;

void bldc_init(BLDCMotor *motor, int num_pp, float L, float R, float V, float I, TIM_HandleTypeDef *pwm_timer, TIM_HandleTypeDef *update_timer,
        		uint32_t ch_a, uint32_t ch_b, uint32_t ch_c, GPIO_TypeDef *en_port, uint16_t en_pins);
void bldc_direction(BLDCMotor *motor, BLDCDirection direction);
void bldc_speed(BLDCMotor *motor, float elec_freq_hz);   // electrical Hz
void bldc_amplitude(BLDCMotor *motor, float pct);        // 0.0 - 1.0
void bldc_start(BLDCMotor *motor);
void bldc_stop(BLDCMotor *motor);
void bldc_update(BLDCMotor *motor);                      // call from TIM3 period callback
void spwm_update(BLDCMotor *motor, ParkClarke *pc, float Vbus);



#endif /* INC_BLDC_COMMANDS_H_ */
