/*
 * config.h
 *
 *  Created on: 20 Oct 2026
 *      Author: kw1
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

// BLDC movement
#define PHASE_SHIFT     (TWO_PI / 3.0f) // eg 120 degrees between phases on bldc, in radians
#define BLDC_ARR        8499.0f   // matches MX_TIM1_Init
#define BLDC_UPDATE_HZ  10000.0f  // TIM3: 170 MHz / 170 / 100 = 10 kHz
#define bldc_amp_default 0.05f
#define bldc_freq_default 10.0f   // ~ step_size 0.03 rad @ 10 kHz, was 47.7
#define amplitude_max 0.45f
#define amplitude_min 0.0f


#endif /* INC_CONFIG_H_ */
