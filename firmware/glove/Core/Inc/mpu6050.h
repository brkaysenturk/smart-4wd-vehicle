#ifndef SMART_4WD_MPU6050_H
#define SMART_4WD_MPU6050_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_I2C_ADDR        (0x68U << 1)
#define MPU6050_REG_PWR_MGMT_1  0x6BU
#define MPU6050_REG_SMPLRT_DIV  0x19U
#define MPU6050_REG_CONFIG      0x1AU
#define MPU6050_REG_GYRO_CFG    0x1BU
#define MPU6050_REG_ACCEL_CFG   0x1CU
#define MPU6050_REG_ACCEL_XOUT_H 0x3BU
#define MPU6050_REG_WHO_AM_I    0x75U

typedef struct
{
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
} MPU6050_RawScaled_t;

bool MPU6050_Init(void *hi2c);
bool MPU6050_ReadScaled(void *hi2c, MPU6050_RawScaled_t *out_data);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_MPU6050_H */
