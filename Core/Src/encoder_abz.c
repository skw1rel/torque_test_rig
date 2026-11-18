/*
 * encoder_abz.c
 *
 *  Created on: 23 Oct 2026
 *      Author: kw1
 */
#include "encoder_abz.h"
#include "uart.h"
#include <math.h>

EncoderABZ AM4096Q;

SpeedPLL pll;

extern UART_HandleTypeDef huart2;

// initialise encoder
void encoder_init(EncoderABZ *enc, TIM_HandleTypeDef *timer, const char *name)
{
    enc->timer     = timer;
    enc->name      = name;
    enc->counter   = 0;
    enc->direction = 0;
    enc->prev_counter = 0;
    enc->angular_velocity = 0;
    HAL_TIM_Encoder_Stop(enc->timer, TIM_CHANNEL_ALL);
}

// start encoder timer
void encoder_start(EncoderABZ *enc)
{
    HAL_TIM_Encoder_Start(enc->timer, TIM_CHANNEL_ALL);
}
// encoder stop
void encoder_stop(EncoderABZ *enc)
{
    HAL_TIM_Encoder_Stop(enc->timer, TIM_CHANNEL_ALL);
}


// get encoder reading
void encoder_update(EncoderABZ *enc)
{
    if (enc == NULL) return;
    enc->counter   = (int32_t)__HAL_TIM_GET_COUNTER(enc->timer);
    enc->direction = __HAL_TIM_IS_TIM_COUNTING_DOWN(enc->timer);
    enc->rad = ((float)enc->counter * 6.283185f) / 4096.0f;
}

void encoder_speed(EncoderABZ *enc, float dt, LPF *lp){

	int32_t delta_count = enc->counter - enc->prev_counter;
    enc->prev_counter = enc->counter;

    if (delta_count > 32768) {
        delta_count -= 65536;
    } else if (delta_count < -32768) {
    	delta_count += 65536;
    }
    float unfiltered_speed_rad = (6.283185f * (float)delta_count / 4096.0f) / dt;
    //float unfiltered_speed_rpm = ((float)delta_counts / 4096.0f) / dt * 60.0f; use this if want rpm

    enc->angular_velocity = LPF_update(lp, unfiltered_speed_rad);

}


void encoder_pll_init(EncoderABZ *enc, SpeedPLL *p)
{
    p->n     = enc->counter;
    p->f     = 0.0f;
    p->omega = 0.0f;
    enc->angular_velocity = 0.0f;
}


void encoder_pll_update(EncoderABZ *enc, SpeedPLL *p, float dt, float wn)
{
    const float Kp = 1.4f * wn;      // 2 * 0.7 * wn
    const float Ki = wn * wn;

    // position error in counts (small, so float keeps full precision)
    float err = (float)(enc->counter - p->n) - p->f;

    p->omega += Ki * err * dt;                    // counts/s
    p->f     += (p->omega + Kp * err) * dt;       // advance the estimated position

    // move whole counts out of f so it stays small
    float whole = floorf(p->f);
    p->n += (int32_t)whole;
    p->f -= whole;

    // mechanical rad/s, the same units as before
    enc->angular_velocity = p->omega * (6.283185f / 4096.0f);
}
