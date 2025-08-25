#include "kalman_filter.h"

void kalman_init(KalmanFilter *kf, float q_angle, float q_gyro_bias, float r_measurement)
{
    kf->Q_angle = q_angle;
    kf->Q_gyro_bias = q_gyro_bias;
    kf->R = r_measurement;

    // Initialize state vector [angle, gyro_bias]
    kf->x[0] = 0.0f;
    kf->x[1] = 0.0f;

    // Initialize state covariance matrix P
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 1.0f;
}

float kalman_predict(KalmanFilter *kf, float gyro_rate, float dt)
{
    // Predict state
    // x_k|k-1 = F * x_k-1|k-1
    // angle = angle + (gyro_rate - bias) * dt
    kf->x[0] += (gyro_rate - kf->x[1]) * dt;

    // Predict covariance
    // P_k|k-1 = F * P_k-1|k-1 * F^T + Q
    // F = [[1, -dt], [0, 1]]
    // P = F * P
    kf->P[0][0] -= kf->P[1][0] * dt;
    kf->P[0][1] -= kf->P[1][1] * dt;
    // P = P * F^T
    kf->P[0][0] -= kf->P[0][1] * dt;
    kf->P[1][0] -= kf->P[1][1] * dt;

    // Add process noise
    kf->P[0][0] += kf->Q_angle * dt;
    kf->P[1][1] += kf->Q_gyro_bias * dt;

    return kf->x[0];
}

float kalman_update(KalmanFilter *kf, float measurement)
{
    // Innovation or measurement residual
    // y = z - H * x_k|k-1
    // H = [1, 0]
    float y = measurement - kf->x[0];

    // Innovation covariance
    // S = H * P_k|k-1 * H^T + R
    float S = kf->P[0][0] + kf->R;

    // Kalman gain
    // K = P_k|k-1 * H^T * S^-1
    float K[2];
    K[0] = kf->P[0][0] / S;
    K[1] = kf->P[1][0] / S;

    // Update state estimate
    // x_k|k = x_k|k-1 + K * y
    kf->x[0] += K[0] * y;
    kf->x[1] += K[1] * y;

    // Update state covariance
    // P_k|k = (I - K * H) * P_k|k-1
    float P00_temp = kf->P[0][0];
    float P01_temp = kf->P[0][1];

    kf->P[0][0] -= K[0] * P00_temp;
    kf->P[0][1] -= K[0] * P01_temp;
    kf->P[1][0] -= K[1] * P00_temp;
    kf->P[1][1] -= K[1] * P01_temp;

    return kf->x[0];
}
