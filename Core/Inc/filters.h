/*
 * filters.h
 *
 *  Created on: 26 Oct 2026
 *      Author: kw1
 */

#ifndef INC_FILTERS_H_
#define INC_FILTERS_H_

//kalman filter
typedef struct {
    float omega; // Filtered speed (deg/s or RPM)
    float alpha; // Filtered acceleration (d_speed/dt)
    float P[2][2];
    float Q_omega; // Process noise: speed model uncertainty
    float Q_alpha; // Process noise: acceleration model uncertainty
    float R_meas;  // Measurement noise variance (encoder speed quantization noise)
} KalmanFilter;

// low pass filter
typedef struct {
    float alpha;        // should be between 0 and 1, 0.1 was good on differentiated encoder reading
    float y;            // current filtered output
    int  initialised;  // first sample seeds the filter
} LPF;

extern LPF lp1;
extern LPF lp2;
extern KalmanFilter kf1;

void Kalman_Init(KalmanFilter *kf, float q_omega, float q_alpha, float r_meas);
void Kalman_Update(KalmanFilter *kf, float z_speed, float dt);
void LPF_init(LPF *lp, float alpha);
float LPF_update(LPF *lp, float x); // x is the data you want filtering


#endif /* INC_FILTERS_H_ */
