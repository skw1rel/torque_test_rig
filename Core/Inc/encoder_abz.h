/*
 * encoder_abz.h
 *
 *  Created on: 23 Oct 2026
 *      Author: kw1
 */

#ifndef INC_ENCODER_ABZ_H_
#define INC_ENCODER_ABZ_H_

#include "stm32g4xx_hal.h"
#include <stdint.h>
#include "filters.h"
#include "config.h"

typedef struct {
    const char        *name;     // "encoder1" and "encoder2"
    TIM_HandleTypeDef *timer;
    int32_t             counter;
    float				angular_velocity;
    int8_t              direction; // 0 = CW, 1 = CCW
    uint32_t prev_counter; // used for speed reading
    float rad;
} EncoderABZ;

typedef struct {
    int32_t n;        // estimated position, whole counts
    float   f;        // estimated position, fractional counts (kept in 0..1)
    float   omega;    // estimated speed, counts/s
} SpeedPLL;

extern SpeedPLL pll;

extern EncoderABZ AM4096Q;


void encoder_init(EncoderABZ *enc, TIM_HandleTypeDef *timer, const char *name);
void encoder_start(EncoderABZ *enc);
void encoder_stop(EncoderABZ *enc);
void encoder_update(EncoderABZ *enc);
void HAL_PeriodElapsedCallback(TIM_HandleTypeDef *htim);
void encoder_speed(EncoderABZ *enc, float dt, LPF *lp);

void encoder_pll_init(EncoderABZ *enc, SpeedPLL *p);
void encoder_pll_update(EncoderABZ *enc, SpeedPLL *p, float dt, float wn);


#endif /* INC_ENCODER_ABZ_H_ */
