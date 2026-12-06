#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float ax_mps2;
    float ay_mps2;
    float az_mps2;
    float gz_radps;
} mpu6050_sample_t;

bool mpu6050_init(void);
bool mpu6050_calibrate_stationary(uint16_t samples);
bool mpu6050_read_scaled(mpu6050_sample_t *out);

#endif /* MPU6050_H */
