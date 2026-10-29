/*
 * config.h
 *
 *  Created on: 20 Oct 2026
 *      Author: kw1
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

// Maxon ECX B789F0EC4747 parameters
#define maxon_inductance 0.00000978 // 0.00978 mH according to data sheet, hope this is right
#define maxon_npp 1 //
#define maxon_Vnominal 18 // 18V
#define maxon_Imax 6.28 // 6.28A

// FOC parameters
#define FF_Vd_maxon 0
#define FF_Vq_maxon 0

#define FF_Id_maxon 0
#define FF_Iq_maxon 0

// BLDC movement
#define PHASE_SHIFT     (TWO_PI / 3.0f) // eg 120 degrees between phases on bldc, in radians
#define BLDC_ARR        8499.0f   // matches MX_TIM1_Init
#define BLDC_UPDATE_HZ  10000.0f  // TIM3: 170 MHz / 170 / 100 = 10 kHz
#define bldc_amp_default 0.05f
#define bldc_freq_default 0.3f   // ~ step_size 0.03 rad @ 10 kHz, was 47.7, was last 10
#define amplitude_max 0.45f
#define amplitude_min 0.0f

// Current sense
#define vref_v            3.3f
#define r_eq_ohm          2495.0f   /* 4.99k || 4.99k */
#define sense_ratio_a     9200.0f   /* nominal, trim per channel */
#define sense_ratio_b     9200.0f
#define sign              (-1.0f)   /* flip if the polarity reads backwards */
#define n_offset_samples  512U      /* about 25.6 ms at 20 kHz */
#define amps_per_count(r) (sign * (vref_v / 4095.0f) / r_eq_ohm * (r))
#define current_default_reading_a 2048.0f
#define current_default_reading_b 2048.0f

// UART
#define UART_BUFFER_SIZE 50
#define uart_reading_sampling_period 50 // period in ms

#endif /* INC_CONFIG_H_ */
