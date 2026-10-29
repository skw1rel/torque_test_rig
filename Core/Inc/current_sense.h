/*
 * current_sense.h
 *
 *  Created on: 21 Oct 2026
 *      Author: kw1
 */

#ifndef INC_CURRENT_SENSE_H_
#define INC_CURRENT_SENSE_H_
#include <math.h>
#include <stdint.h>
typedef struct {
    // Raw ADC readings
    volatile uint16_t raw_a;
    volatile uint16_t raw_b;

    // Physical Phase Currents (Amperes)
    volatile float i_a;
    volatile float i_b;
    volatile float i_c;

    // Zero-current calibration
    volatile uint8_t offset_done;
    float off_a; // offset current A
    float off_b; //offset current B

    // Internal calibration accumulators
    uint32_t acc_a;
    uint32_t acc_b;
    uint32_t acc_n;

} CurrentSense;

extern CurrentSense cs;

void current_sense_fault_check(CurrentSense *cs);

#endif /* INC_CURRENT_SENSE_H_ */
