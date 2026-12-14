/*
 * magtrol.c
 *
 *  Created on: 9 Dec 2026
 *      Author: kw1
 */
#include <stdint.h>
#include "magtrol.h"

volatile uint16_t adc3_raw;        // raw 12-bit ADC value (written by DMA)
volatile float torque_nm = 0.0f;  // watch this one
float torque_offset = 0.0f;       // software tare, N·m

float read_torque_nm(void)
{
    float vadc    = adc3_raw * VREF_ADC / 4095.0f;      // voltage at PA0
    float vsensor = (vadc - V_MID) / V_PER_VSENS;      // back to sensor volts
    return vsensor * NM_PER_VSENS;                     // N·m, signed
}

//MOVE TO USER CODE BEGIN 2 IN MAIN.C
//HAL_ADCEx_Calibration_Start(&hadc3, ADC_SINGLE_ENDED);
//HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc3_raw, 1);
//HAL_Delay(6000);   // sensor outputs zero for ~5.5 s after power-up
//
//float sum = 0.0f;
//for (int i = 0; i < 200; i++) { sum += read_torque_nm(); HAL_Delay(5); }
//torque_offset = sum / 200.0f;
//HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
//__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 2125); //4250 50%
// end of user code begin 2


//in the main loop, eg every 50 ms
//torque_nm = read_torque_nm() - torque_offset;
