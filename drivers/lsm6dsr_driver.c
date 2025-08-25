#include "lsm6dsr_driver.h"
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(lsm6dsr_driver, LOG_LEVEL_INF);

/*
 * NOTE: To use this driver, you need a device tree overlay for your board.
 * For example, in your_board.overlay:
 *
 * &i2c1 {
 *   lsm6dsr@6a {
 *     compatible = "st,lsm6dsr";
 *     reg = <0x6a>;
 *     label = "LSM6DSR";
 *   };
 * };
 *
 * The I2C address (0x6a or 0x6b) depends on the SA0 pin.
 */

static int lsm6dsr_read_raw(const struct i2c_dt_spec *i2c_dev, uint8_t reg_addr, uint8_t *buf, uint8_t len)
{
    return i2c_burst_read_dt(i2c_dev, reg_addr, buf, len);
}

static int lsm6dsr_write_reg(const struct i2c_dt_spec *i2c_dev, uint8_t reg_addr, uint8_t val)
{
    return i2c_reg_write_byte_dt(i2c_dev, reg_addr, val);
}

int lsm6dsr_init(const struct i2c_dt_spec *i2c_dev)
{
    uint8_t who_am_i = 0;

    if (!device_is_ready(i2c_dev->bus)) {
        LOG_ERR("I2C bus %s is not ready", i2c_dev->bus->name);
        return -ENODEV;
    }

    /* Check WHO_AM_I register */
    if (i2c_reg_read_byte_dt(i2c_dev, LSM6DSR_WHO_AM_I_REG, &who_am_i) < 0) {
        LOG_ERR("Failed to read WHO_AM_I register");
        return -EIO;
    }

    if (who_am_i != LSM6DSR_WHO_AM_I_VALUE) {
        LOG_ERR("WHO_AM_I value mismatch. Expected 0x%02X, got 0x%02X",
                LSM6DSR_WHO_AM_I_VALUE, who_am_i);
        return -EIO;
    }

    LOG_INF("LSM6DSR WHO_AM_I check OK.");

    /* Software reset */
    if (lsm6dsr_write_reg(i2c_dev, LSM6DSR_CTRL3_C, 0x01) < 0) {
        LOG_ERR("Failed to reset device");
        return -EIO;
    }
    k_msleep(100);

    /* Enable block data update and auto-increment */
    if (lsm6dsr_write_reg(i2c_dev, LSM6DSR_CTRL3_C, 0x44) < 0) {
        LOG_ERR("Failed to set BDU and IF_INC");
        return -EIO;
    }

    /* Configure Accelerometer: ODR 104Hz, FS +/-4g */
    if (lsm6dsr_write_reg(i2c_dev, LSM6DSR_CTRL1_XL, 0x48) < 0) {
        LOG_ERR("Failed to configure accelerometer");
        return -EIO;
    }

    /* Configure Gyroscope: ODR 104Hz, FS +/-2000dps */
    if (lsm6dsr_write_reg(i2c_dev, LSM6DSR_CTRL2_G, 0x4C) < 0) {
        LOG_ERR("Failed to configure gyroscope");
        return -EIO;
    }

    LOG_INF("LSM6DSR initialized successfully.");
    return 0;
}

int lsm6dsr_read_data(const struct i2c_dt_spec *i2c_dev, struct lsm6dsr_data *data)
{
    uint8_t buf[12];
    int16_t raw_ax, raw_ay, raw_az;
    int16_t raw_gx, raw_gy, raw_gz;

    /* Read both accelerometer and gyroscope data in a single burst read.
     * Starts from OUTX_L_G (0x22) up to OUTZ_H_A (0x2D). Total 12 bytes.
     */
    if (lsm6dsr_read_raw(i2c_dev, LSM6DSR_OUTX_L_G, buf, 12) < 0) {
        LOG_ERR("Failed to read sensor data");
        return -EIO;
    }

    raw_gx = (int16_t)((buf[1] << 8) | buf[0]);
    raw_gy = (int16_t)((buf[3] << 8) | buf[2]);
    raw_gz = (int16_t)((buf[5] << 8) | buf[4]);

    raw_ax = (int16_t)((buf[7] << 8) | buf[6]);
    raw_ay = (int16_t)((buf[9] << 8) | buf[8]);
    raw_az = (int16_t)((buf[11] << 8) | buf[10]);

    /* Convert raw data to physical units */
    /* Accelerometer: from mg to m/s^2 */
    const float g_to_ms2 = 9.80665f;
    data->ax = (float)raw_ax * SENSITIVITY_ACCEL_4G / 1000.0f * g_to_ms2;
    data->ay = (float)raw_ay * SENSITIVITY_ACCEL_4G / 1000.0f * g_to_ms2;
    data->az = (float)raw_az * SENSITIVITY_ACCEL_4G / 1000.0f * g_to_ms2;

    /* Gyroscope: from mdps to rad/s */
    const float dps_to_rads = PI / 180.0f;
    data->gx = (float)raw_gx * SENSITIVITY_GYRO_2000DPS / 1000.0f * dps_to_rads;
    data->gy = (float)raw_gy * SENSITIVITY_GYRO_2000DPS / 1000.0f * dps_to_rads;
    data->gz = (float)raw_gz * SENSITIVITY_GYRO_2000DPS / 1000.0f * dps_to_rads;

    return 0;
}
