/**
 * @file    kalman.h
 * @brief   1-D Kalman Filter for IMU Angle Estimation
 *
 * State vector: [angle, gyro_bias]^T
 * Predict:  angle_k = angle_{k-1} + (gyro_rate - bias) * dt
 *           bias_k  = bias_{k-1}
 * Measure:  accel_angle (derived from accelerometer via atan2)
 */

#ifndef __KALMAN_H
#define __KALMAN_H

/* ========================== KALMAN FILTER STRUCT ========================== */
typedef struct {
    /* Process noise */
    float Q_angle;          /* Gyro angle noise covariance           */
    float Q_bias;           /* Gyro bias drift noise covariance      */
    float R_measure;        /* Accelerometer measurement noise cov.  */

    /* State */
    float angle;            /* Filtered angle (deg)                  */
    float bias;             /* Estimated gyro bias (deg/s)           */
    float rate;             /* Unbiased angular rate (deg/s)         */

    /* Error covariance matrix P[2][2] */
    float P00, P01, P10, P11;

    /* Kalman gain (for debug) */
    float K0, K1;
} KalmanFilter;

/* ========================== API ========================== */

/**
 * @brief  Initialize Kalman filter
 * @param  Q_angle:   Process noise covariance for angle  (typical: 0.001)
 * @param  Q_bias:    Process noise covariance for bias   (typical: 0.003)
 * @param  R_measure: Measurement noise covariance        (typical: 0.03)
 */
void  Kalman_Init(KalmanFilter *kf, float Q_angle, float Q_bias, float R_measure);

/**
 * @brief  Update Kalman filter with new measurement
 * @param  newAngle:  Angle measured from accelerometer (deg)
 * @param  newRate:   Angular rate from gyroscope (deg/s)
 * @param  dt:        Time step (s)
 * @return Filtered angle (deg)
 */
float Kalman_Update(KalmanFilter *kf, float newAngle, float newRate, float dt);

#endif /* __KALMAN_H */
