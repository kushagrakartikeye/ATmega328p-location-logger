#include "mpu6050.h"
#include "i2c.h"
#include <util/delay.h>

#define MPU6050_ADDR        0x68U
#define MPU6050_REG_SMPLRT  0x19U
#define MPU6050_REG_CONFIG  0x1AU
#define MPU6050_REG_GYRO_C  0x1BU
#define MPU6050_REG_ACCEL_C 0x1CU
#define MPU6050_REG_PWR1    0x6BU
#define MPU6050_REG_WHO_AM_I 0x75U

#define GRAVITY_MPS2        9.80665f
#define ACCEL_LSB_PER_G     16384.0f    /* +/- 2g */
#define GYRO_LSB_PER_DPS    131.0f      /* +/- 250 dps */
#define DEG_TO_RAD          0.0174532925f

static float gyro_z_bias_dps = 0.0f;
static float accel_x_bias_g = 0.0f;
static float accel_y_bias_g = 0.0f;

bool mpu6050_init(void) {
    uint8_t who = 0;
    if (!i2c_read_regs(MPU6050_ADDR, MPU6050_REG_WHO_AM_I, &who, 1)) {
        return false;
    }
    if (who != 0x68U && who != 0x72U) {
        return false;
    }

    /* Wake up, use PLL with X gyro reference */
    if (!i2c_write_reg(MPU6050_ADDR, MPU6050_REG_PWR1, 0x01U)) return false;
    _delay_ms(10);
    /* Sample rate divider = 9 -> 1 kHz / (1 + 9) = 100 Hz */
    if (!i2c_write_reg(MPU6050_ADDR, MPU6050_REG_SMPLRT, 0x09U)) return false;
    /* DLPF = 3 (~44 Hz bandwidth) */
    if (!i2c_write_reg(MPU6050_ADDR, MPU6050_REG_CONFIG, 0x03U)) return false;
    /* +/- 250 dps */
    if (!i2c_write_reg(MPU6050_ADDR, MPU6050_REG_GYRO_C, 0x00U)) return false;
    /* +/- 2g */
    if (!i2c_write_reg(MPU6050_ADDR, MPU6050_REG_ACCEL_C, 0x00U)) return false;

    return true;
}

bool mpu6050_calibrate_stationary(uint16_t samples) {
    if (samples == 0) return false;
    float sum_ax = 0.0f, sum_ay = 0.0f, sum_gz = 0.0f;
    uint16_t ok = 0;
    uint8_t raw[14];

    for (uint16_t i = 0; i < samples; i++) {
        if (i2c_read_regs(MPU6050_ADDR, 0x3BU, raw, 14)) {
            int16_t ax = (int16_t)((raw[0] << 8) | raw[1]);
            int16_t ay = (int16_t)((raw[2] << 8) | raw[3]);
            int16_t gz = (int16_t)((raw[12] << 8) | raw[13]);

            sum_ax += ((float)ax / ACCEL_LSB_PER_G);
            sum_ay += ((float)ay / ACCEL_LSB_PER_G);
            sum_gz += ((float)gz / GYRO_LSB_PER_DPS);
            ok++;
        }
        _delay_ms(10);
    }

    if (ok < (samples / 2U)) {
        return false;
    }

    accel_x_bias_g = sum_ax / (float)ok;
    accel_y_bias_g = sum_ay / (float)ok;
    gyro_z_bias_dps = sum_gz / (float)ok;
    return true;
}

bool mpu6050_read_scaled(mpu6050_sample_t *out) {
    uint8_t raw[14];
    if (!i2c_read_regs(MPU6050_ADDR, 0x3BU, raw, 14)) {
        return false;
    }

    int16_t ax_raw = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t ay_raw = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t az_raw = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t gz_raw = (int16_t)((raw[12] << 8) | raw[13]);

    float ax_g = ((float)ax_raw / ACCEL_LSB_PER_G) - accel_x_bias_g;
    float ay_g = ((float)ay_raw / ACCEL_LSB_PER_G) - accel_y_bias_g;
    float az_g = ((float)az_raw / ACCEL_LSB_PER_G);
    float gz_dps = ((float)gz_raw / GYRO_LSB_PER_DPS) - gyro_z_bias_dps;

    out->ax_mps2 = ax_g * GRAVITY_MPS2;
    out->ay_mps2 = ay_g * GRAVITY_MPS2;
    out->az_mps2 = az_g * GRAVITY_MPS2;
    out->gz_radps = gz_dps * DEG_TO_RAD;
    return true;
}
