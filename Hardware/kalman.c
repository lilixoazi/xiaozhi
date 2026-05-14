/**
 * @file    kalman.c
 * @brief   1-D Kalman Filter Implementation for IMU Angle Estimation
 *
 * Mathematical model:
 *   State vector X = [angle, gyro_bias]'
 *
 *   Prediction step:
 *     angle_k|k-1 = angle_{k-1} + (gyro_rate - bias_{k-1}) * dt
 *     bias_k|k-1  = bias_{k-1}
 *
 *   Update step (with accelerometer angle measurement z):
 *     y = z - angle_k|k-1           (innovation)
 *     S = P_k|k-1 + R               (innovation covariance)
 *     K = P_k|k-1 / S               (Kalman gain)
 *     angle_k = angle_k|k-1 + K[0] * y
 *     bias_k  = bias_k|k-1  + K[1] * y
 *     P_k = (I - K*H) * P_k|k-1     (error covariance update)
 *
 * Tuning guide:
 *   Q_angle:  smaller = trust gyro more for angle  (0.001 default)
 *   Q_bias:   larger  = allow bias to change faster (0.003 default)
 *   R_measure: larger  = trust accelerometer less   (0.03 default)
 */

#include "kalman.h"
#include <string.h>

/* ========================== INIT ========================== */
void Kalman_Init(KalmanFilter *kf, float Q_angle, float Q_bias, float R_measure)
{
    memset(kf, 0, sizeof(KalmanFilter));
    kf->Q_angle   = Q_angle;
    kf->Q_bias    = Q_bias;
    kf->R_measure = R_measure;
    kf->angle     = 0.0f;
    kf->bias      = 0.0f;
    kf->rate      = 0.0f;
    /* P[0][0] = P[1][1] = 1; off-diagonals = 0 */
    kf->P00 = 1.0f;
    kf->P01 = 0.0f;
    kf->P10 = 0.0f;
    kf->P11 = 1.0f;
}

/* ========================== UPDATE ========================== */
float Kalman_Update(KalmanFilter *kf, float newAngle, float newRate, float dt)
{
    /* --- Prediction --- */
    /* Rate = gyro measurement minus estimated bias */
    kf->rate = newRate - kf->bias;

    /* Predict angle: angle += rate * dt */
    kf->angle += kf->rate * dt;

    /* Predict error covariance: P = A*P*A' + Q
     * A = [1, -dt; 0, 1]
     * P00 += dt * (dt*P11 - P01 - P10 + Q_angle)
     * P01 += -dt * P11
     * P10 += -dt * P11
     * P11 += Q_bias * dt
     */
    kf->P00 += dt * (dt * kf->P11 - kf->P01 - kf->P10 + kf->Q_angle);
    kf->P01 -= dt * kf->P11;
    kf->P10 -= dt * kf->P11;
    kf->P11 += kf->Q_bias * dt;

    /* --- Update --- */
    /* Innovation: y = z - H*x = newAngle - angle */
    float y = newAngle - kf->angle;

    /* Innovation covariance: S = H*P*H' + R = P00 + R */
    float S = kf->P00 + kf->R_measure;

    /* Kalman gain: K = P*H' / S
     * K0 = P00 / S
     * K1 = P10 / S
     */
    kf->K0 = kf->P00 / S;
    kf->K1 = kf->P10 / S;

    /* Update state: X = X + K*y */
    kf->angle += kf->K0 * y;
    kf->bias  += kf->K1 * y;

    /* Update error covariance: P = (I - K*H) * P
     * P00 -= K0 * P00
     * P01 -= K0 * P01
     * P10 -= K1 * P00
     * P11 -= K1 * P01
     */
    float P00_tmp = kf->P00;
    float P01_tmp = kf->P01;
    kf->P00 -= kf->K0 * P00_tmp;
    kf->P01 -= kf->K0 * P01_tmp;
    kf->P10 -= kf->K1 * P00_tmp;
    kf->P11 -= kf->K1 * P01_tmp;

    return kf->angle;
}
