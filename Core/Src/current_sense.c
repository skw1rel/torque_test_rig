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

//volatile uint16_t raw_a, raw_b;
//volatile float    i_a, i_b, i_c;
//volatile uint8_t  offset_done = 0;
//static float      off_a = current_default_reading_a, off_b = current_default_reading_b;
//static uint32_t   acc_a, acc_b, acc_n;

CurrentSense cs;

// error check to add before the main loop to prevent faults
void current_sense_error_check(CurrentSense *cs)
{
	  uint32_t t0 = HAL_GetTick();
	  while (!cs->offset_done && (HAL_GetTick() - t0) < 200U) { }
	  if (!cs->offset_done) { bldc_stop(&maxon); Error_Handler(); }
}


//uint16_t HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc, CurrentSense *cs)
//{
//    if (hadc->Instance != ADC2) return;
//
//    cs->raw_a = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
//    cs->raw_b = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
//
//    if (!offset_done) {
//    	cs->acc_a += cs->raw_a; cs->acc_b += cs->raw_b;
//        if (++acc_n >= n_offset_samples) {
//        	cs->off_a = (float)cs->acc_a / (float)cs->acc_n;
//        	cs->off_b = (float)cs->acc_b / (float)cs->acc_n;
//        	cs->offset_done = 1;
//        }
//    } else {
//    	cs->i_a = ((float)cs->raw_a - cs->off_a) * amps_per_count(sense_ratio_a);
//    	cs->i_b = ((float)cs->raw_b - cs->off_b) * amps_per_count(sense_ratio_b);
//    	cs->i_c = -(cs->i_a + cs->i_b);
//    }
//
//    return (cs->raw_a);
//}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance != ADC2) return;

    // Read Phase A (Rank 1) and Phase B (Rank 2) from ADC2
    cs.raw_a = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
    cs.raw_b = (uint16_t)HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);

    if (!cs.offset_done) {
        cs.acc_a += cs.raw_a;
        cs.acc_b += cs.raw_b;
        if (++cs.acc_n >= n_offset_samples) {
            cs.off_a = (float)cs.acc_a / (float)cs.acc_n;
            cs.off_b = (float)cs.acc_b / (float)cs.acc_n;
            cs.offset_done = 1;
        }
    } else {
        cs.i_a = ((float)cs.raw_a - cs.off_a) * amps_per_count(sense_ratio_a);
        cs.i_b = ((float)cs.raw_b - cs.off_b) * amps_per_count(sense_ratio_b);
        cs.i_c = -(cs.i_a + cs.i_b);
    }
}
