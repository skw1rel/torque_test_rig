/*
 * magtrol.h
 *
 *  Created on: 9 Dec 2026
 *      Author: kw1
 */

#ifndef INC_MAGTROL_H_
#define INC_MAGTROL_H_

#define VREF_ADC     3.3f           // ADC reference (Nucleo 3V3 rail)
#define V_MID        1.65f          // pin voltage when sensor outputs 0 V
#define V_PER_VSENS  0.33f          // pin volts per sensor volt (3.3 V / 10 V)
#define NM_PER_VSENS 0.01f          // 0.05 N·m / 5 V

extern volatile float torque_nm;  // watch this one
extern volatile uint16_t adc3_raw;
extern float torque_offset;

float read_torque_nm(void);

#endif /* INC_MAGTROL_H_ */
