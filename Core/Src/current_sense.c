/*
 * current_sense.c
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#include "current_sense.h"
#include "main.h"
#include "adc.h"
#include "tim.h"
#include "gpio.h"
#include <math.h>
#include "bldc_commands.h"
#include "config.h"

volatile uint16_t raw_a, raw_b;
volatile float    i_a, i_b, i_c;
volatile uint8_t  offset_done = 0;
static float      off_a = current_default_reading_a, off_b = current_default_reading_b;
static uint32_t   acc_a, acc_b, acc_n;

void current_sense_error_check()
{
	  uint32_t t0 = HAL_GetTick();
	  while (!offset_done && (HAL_GetTick() - t0) < 200U) { }
	  if (!offset_done) { bldc_stop(&maxon); Error_Handler(); }
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC2) return;

    raw_a = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
    raw_b = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);

    if (!offset_done) {
        acc_a += raw_a; acc_b += raw_b;
        if (++acc_n >= n_offset_samples) {
            off_a = (float)acc_a / (float)acc_n;
            off_b = (float)acc_b / (float)acc_n;
            offset_done = 1;
        }
    } else {
        i_a = ((float)raw_a - off_a) * amps_per_count(sense_ratio_a);
        i_b = ((float)raw_b - off_b) * amps_per_count(sense_ratio_b);
        i_c = -(i_a + i_b);
    }
}
