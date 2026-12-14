/*
 * config.h
 *
 *  Created on: 20 Oct 2026
 *      Author: kw1
 */

#ifndef INC_CONFIG_H_
#define INC_CONFIG_H_

/* FOC parameters */

// FeedForwards
#define FF_vd 0.0f
#define FF_vq 0.0f

#define FF_id 0.0f
#define FF_iq 0.0f

// FOC PI constants
#define kp_current 3.0f // proportional feedback constant
#define ki_current 1600.0f // integral feedback constant
#define kd_current 0.0f // derivative feedback constant, keep at 0

#define dt_foc 0.00005f // 20khz, same as pwm frequency
#define iq_target 0.2f // target for testing purely current control (uncascaded), -0.03f attempt for bldc

/* cascaded loop parameters */

// Speed PID constants
#define kp_speed 0.04f // 0.05
#define ki_speed 1.3f // 1.2, 1.7 worked well //// 2.5
#define kd_speed 0.0f

// position PID constants
#define kp_position 50.0f
#define ki_position 0.0f
#define kd_position 0.0f

#define position_loop_max_speed  6.0f     // rad/s limit; keep well below the voltage-limited speed
#define position_deadband   0.003f // in position loop, range integral action stops working in

/* foc align parameters */
#define foc_align_ramp_max 100 // increments of 1 to reach this number, with 1 moving at interval of foc_align_ramp_rate ms
#define foc_align_ramp_rate 10 //ms
#define foc_align_settle_time 500 //ms


/* filters */
#define PLL_WN  314.0f
#define LP_alpha 0.2f

// BLDC movement, do not need to worry about these any more i dont believe
#define PHASE_SHIFT     (TWO_PI / 3.0f) // eg 120 degrees between phases on bldc, in radians
#define BLDC_ARR        8499.0f   // matches MX_TIM1_Init
#define BLDC_UPDATE_HZ  10000.0f  // TIM3: 170 MHz / 170 / 100 = 10 kHz
#define bldc_amp_default 0.05f
#define bldc_freq_default 0.5f   // ~ step_size 0.03 rad @ 10 kHz, was 47.7, was last 10
#define amplitude_max 0.45f
#define amplitude_min 0.0f

// Current sense
#define vref_v            3.3f
#define r_eq_ohm          2495.0f   /* 4.99k || 4.99k */
#define sense_ratio_a     9200.0f   /* nominal, trim per channel */
#define sense_ratio_b     9200.0f
#define sign              (-1.0f)   /* flip if the polarity reads backwards */ // +ve for bldc
#define n_offset_samples  512U      /* about 25.6 ms at 20 kHz */
#define amps_per_count(r) (sign * (vref_v / 4095.0f) / r_eq_ohm * (r))
#define current_default_reading_a 2048.0f
#define current_default_reading_b 2048.0f

// UART
#define UART_BUFFER_SIZE 50
#define uart_reading_sampling_period 50 // period in ms

// Brake parameters
#define tim8_arr 8499



/* DIFFERENT MOTOR PARAMETERS */

// Maxon ECX B789F0EC4747 parameters
#define maxon_inductance 0.00000489f // 0.00978 mH according to data sheet, hope this is right
#define maxon_npp 1 //
#define maxon_Vnominal 6.0f // 18V, Vbus
#define maxon_Imax 0.8f // 6.28A
#define maxon_phase_resistance 0.0665f // ohms

// nema 11 parameters

#define nema11_inductance 0.004f // H
#define nema11_npp 50 //
#define nema11_Vnominal 6.0f // Vbus
#define nema11_Imax 0.5f //
#define nema11_phase_resistance 5.6f // ohms

// nema 17 parameters
#define nema17_inductance 0.003f // H
#define nema17_npp 50 //
#define nema17_Vnominal 12.0f // Vbus
#define nema17_Imax 2.1f //was 0.8
#define nema17_phase_resistance 1.6f // ohms

#define Valign 1.0f // heavily subject to change, was 0.15 for bldc

#endif /* INC_CONFIG_H_ */
