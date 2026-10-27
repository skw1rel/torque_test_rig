/*
 * filters.c
 *
 *  Created on: 26 Oct 2026
 *      Author: kw1
 */

#include "PID_control.h"
#include "config.h"
#include "encoder_abz.h"
#include "filters.h"

KalmanFilter kf1;
LPF lp1;
LPF lp2;

//kalman filter functions
void Kalman_Init(KalmanFilter *kf, float q_omega, float q_alpha, float r_meas) {
    kf->omega = 0.0f;
    kf->alpha = 0.0f;
    kf->Q_omega = q_omega; // e.g. 0.01f
    kf->Q_alpha = q_alpha; // e.g. 1.0f (allows rapid speed changes)
    kf->R_meas  = r_meas;  // e.g. 10.0f (adjust based on encoder resolution jitter)

    kf->P[0][0] = 1.0f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f; kf->P[1][1] = 1.0f;
}

void Kalman_Update(KalmanFilter *kf, float z_speed, float dt) {
    if (dt <= 0.0f) return;

    // Prediction
    kf->omega += dt * kf->alpha;

    kf->P[0][0] += dt * (dt * kf->P[1][1] + kf->P[0][1] + kf->P[1][0]) + kf->Q_omega;
    kf->P[0][1] += dt * kf->P[1][1];
    kf->P[1][0] += dt * kf->P[1][1];
    kf->P[1][1] += kf->Q_alpha;

    // Residual
    float y = z_speed - kf->omega;
    float S = kf->P[0][0] + kf->R_meas;

    // Kalman Gain
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;

    // State Update
    kf->omega += K0 * y;
    kf->alpha += K1 * y; // Filtered derivative => acceleration

    // Covariance Update
    float P00 = kf->P[0][0];
    float P01 = kf->P[0][1];

    kf->P[0][0] -= K0 * P00;
    kf->P[0][1] -= K0 * P01;
    kf->P[1][0] -= K1 * P00;
    kf->P[1][1] -= K1 * P01;
}

void LPF_init(LPF *lp, float alpha)
{
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    lp->alpha = alpha;
    lp->y = 0.0f;
    lp->initialised = 0;
}

float LPF_update(LPF *lp, float x)
{
    if (!lp->initialised) {
        lp->y = x;
        lp->initialised = 1;
    } else {
        lp->y += lp->alpha * (x - lp->y);
    }
    return lp->y;
}
