#ifndef SMART_4WD_MPU6050_ESP32_H
#define SMART_4WD_MPU6050_ESP32_H

#include <stdbool.h>
#include <stdint.h>

#define MPU6050_I2C_ADDR_7BIT   0x68U
#define MPU6050_REG_SMPLRT_DIV  0x19U
#define MPU6050_REG_CONFIG      0x1AU
#define MPU6050_REG_GYRO_CFG    0x1BU
#define MPU6050_REG_ACCEL_CFG   0x1CU
#define MPU6050_REG_ACCEL_XOUT  0x3BU
#define MPU6050_REG_PWR_MGMT_1  0x6BU
#define MPU6050_REG_WHO_AM_I    0x75U

struct MPU6050_Scaled {
    float ax_g;
    float ay_g;
    float az_g;
    float gx_dps;
    float gy_dps;
    float gz_dps;
};

bool mpu6050_init(void);
bool mpu6050_read_scaled(MPU6050_Scaled *out_data);

#endif /* SMART_4WD_MPU6050_ESP32_H */
