#ifndef KALMAN_FILTER_H
#define KALMAN_FILTER_H

#include <stdint.h>

/**
 * @brief Structure to hold the state of a Kalman filter instance.
 */
typedef struct {
    /* State vector: [angle, gyro_bias] */
    float x[2];

    /* State covariance matrix P */
    float P[2][2];

    /* Process noise covariance Q */
    float Q_angle;
    float Q_gyro_bias;

    /* Measurement noise covariance R */
    float R;
} KalmanFilter;

/**
 * @brief Initializes a Kalman filter instance.
 * @param kf Pointer to the KalmanFilter instance.
 * @param q_angle Process noise variance for the angle.
 * @param q_gyro_bias Process noise variance for the gyroscope bias.
 * @param r_measurement Measurement noise variance.
 */
void kalman_init(KalmanFilter *kf, float q_angle, float q_gyro_bias, float r_measurement);

/**
 * @brief Prediction step of the Kalman filter.
 * @param kf Pointer to the KalmanFilter instance.
 * @param gyro_rate The angular rate from the gyroscope (rad/s).
 * @param dt The time step (s).
 * @return The predicted angle in radians.
 */
float kalman_predict(KalmanFilter *kf, float gyro_rate, float dt);

/**
 * @brief Update step of the Kalman filter.
 * @param kf Pointer to the KalmanFilter instance.
 * @param measurement The angle measurement from the accelerometer (rad).
 * @return The updated angle in radians.
 */
float kalman_update(KalmanFilter *kf, float measurement);

#endif // KALMAN_FILTER_H
