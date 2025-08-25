#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/printk.h>
#include <zephyr/logging/log.h>
#include <math.h>

#include "lsm6dsr_driver.h"
#include "kalman_filter.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

/* Get the I2C device spec for the LSM6DSR sensor from the device tree */
static const struct i2c_dt_spec lsm6dsr_dev = I2C_DT_SPEC_GET(DT_INST(0, st_lsm6dsr));

/* Define loop rate */
#define LOOP_RATE_HZ 100
#define LOOP_DELAY_MS (1000 / LOOP_RATE_HZ)

static void calculate_pitch_roll_from_accel(float ax, float ay, float az, float *pitch, float *roll)
{
    *roll = atan2f(ay, az);
    *pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
}

void main(void)
{
    LOG_INF("LSM6DSR Kalman Attitude Estimation");

    if (!device_is_ready(lsm6dsr_dev.bus)) {
        LOG_ERR("I2C device not found. Check overlay.");
        return;
    }

    /* Initialize the LSM6DSR sensor */
    if (lsm6dsr_init(&lsm6dsr_dev) != 0) {
        LOG_ERR("Failed to initialize LSM6DSR sensor.");
        return;
    }

    /* Initialize Kalman filters for pitch and roll */
    KalmanFilter kf_pitch, kf_roll;
    // These variance values are tunable and may need adjustment.
    // kalman_init(&kf, q_angle, q_gyro_bias, r_measurement)
    kalman_init(&kf_pitch, 0.001f, 0.003f, 0.03f);
    kalman_init(&kf_roll, 0.001f, 0.003f, 0.03f);
    LOG_INF("Kalman filters initialized.");

    struct lsm6dsr_data sensor_data;
    float dt = (float)LOOP_DELAY_MS / 1000.0f;

    while (1) {
        /* Read sensor data */
        if (lsm6dsr_read_data(&lsm6dsr_dev, &sensor_data) != 0) {
            LOG_WRN("Failed to read sensor data.");
            k_msleep(LOOP_DELAY_MS);
            continue;
        }

        /* Calculate pitch and roll from accelerometer */
        float pitch_accel, roll_accel;
        calculate_pitch_roll_from_accel(sensor_data.ax, sensor_data.ay, sensor_data.az, &pitch_accel, &roll_accel);

        /* Kalman filter: predict and update */
        // Gyro X axis for roll, Gyro Y axis for pitch
        float filtered_roll = kalman_predict(&kf_roll, sensor_data.gx, dt);
        filtered_roll = kalman_update(&kf_roll, roll_accel);

        float filtered_pitch = kalman_predict(&kf_pitch, sensor_data.gy, dt);
        filtered_pitch = kalman_update(&kf_pitch, pitch_accel);

        /* Convert radians to degrees for printing */
        float pitch_deg = filtered_pitch * 180.0f / PI;
        float roll_deg = filtered_roll * 180.0f / PI;

        LOG_INF("Pitch: %.2f deg, Roll: %.2f deg", (double)pitch_deg, (double)roll_deg);

        k_msleep(LOOP_DELAY_MS);
    }
}
