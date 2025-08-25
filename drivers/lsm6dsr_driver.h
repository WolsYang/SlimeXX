#ifndef LSM6DSR_DRIVER_H
#define LSM6DSR_DRIVER_H

#include <zephyr/device.h>
#include <zephyr/drivers/i2c.h>

/* LSM6DSR I2C Address */
#define LSM6DSR_I2C_ADDR            DT_REG_ADDR(DT_INST(0, st_lsm6dsr))

/* LSM6DSR WHO_AM_I Register Value */
#define LSM6DSR_WHO_AM_I_VALUE      0x6B

/* Register Map */
#define LSM6DSR_WHO_AM_I_REG        0x0F
#define LSM6DSR_CTRL1_XL            0x10
#define LSM6DSR_CTRL2_G             0x11
#define LSM6DSR_CTRL3_C             0x12
#define LSM6DSR_OUTX_L_G            0x22
#define LSM6DSR_OUTX_L_A            0x28

/* Sensitivity values (from datasheet, converted to base units) */
#define SENSITIVITY_ACCEL_4G        0.122f /* mg/LSB -> g/LSB */
#define SENSITIVITY_GYRO_2000DPS    70.0f  /* mdps/LSB -> dps/LSB */

/* Pi for calculations */
#define PI 3.14159265359f

/**
 * @brief Structure to hold sensor data.
 */
struct lsm6dsr_data {
    float ax, ay, az; /* m/s^2 */
    float gx, gy, gz; /* rad/s */
};

/**
 * @brief Initializes the LSM6DSR sensor.
 * @param i2c_dev Pointer to the I2C device spec.
 * @return 0 on success, negative error code on failure.
 */
int lsm6dsr_init(const struct i2c_dt_spec *i2c_dev);

/**
 * @brief Reads accelerometer and gyroscope data from the sensor.
 * @param i2c_dev Pointer to the I2C device spec.
 * @param data Pointer to the lsm6dsr_data struct to store the readings.
 * @return 0 on success, negative error code on failure.
 */
int lsm6dsr_read_data(const struct i2c_dt_spec *i2c_dev, struct lsm6dsr_data *data);


#endif // LSM6DSR_DRIVER_H
