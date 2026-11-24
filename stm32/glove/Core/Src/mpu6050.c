#include "mpu6050.h"

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

#define ACCEL_SENSITIVITY_2G    16384.0f
#define GYRO_SENSITIVITY_250DPS 131.0f

static bool mpu_write_reg(void *hi2c, uint8_t reg, uint8_t val)
{
#ifdef STM32F103xB
    uint8_t buf[2] = {reg, val};
    return HAL_I2C_Master_Transmit((I2C_HandleTypeDef *)hi2c, MPU6050_I2C_ADDR, buf, 2U, 20U) == HAL_OK;
#else
    (void)hi2c;
    (void)reg;
    (void)val;
    return true;
#endif
}

bool MPU6050_Init(void *hi2c)
{
#ifdef STM32F103xB
    uint8_t who = 0U;
    if (HAL_I2C_Mem_Read((I2C_HandleTypeDef *)hi2c, MPU6050_I2C_ADDR,
                         MPU6050_REG_WHO_AM_I, 1U, &who, 1U, 20U) != HAL_OK)
    {
        return false;
    }
    if (who != 0x68U && who != 0x70U)
    {
        return false;
    }

    /* Uyandir ve saat kaynagini X-gyro PLL yap */
    if (!mpu_write_reg(hi2c, MPU6050_REG_PWR_MGMT_1, 0x01U)) { return false; }
    /* 100 Hz ornekleme orani (1 kHz / (1 + 9)) */
    if (!mpu_write_reg(hi2c, MPU6050_REG_SMPLRT_DIV, 0x09U)) { return false; }
    /* DLPF ~44 Hz titresim suzgeci */
    if (!mpu_write_reg(hi2c, MPU6050_REG_CONFIG, 0x03U)) { return false; }
    /* Jiroskop +/- 250 deg/s */
    if (!mpu_write_reg(hi2c, MPU6050_REG_GYRO_CFG, 0x00U)) { return false; }
    /* Ivmeolcer +/- 2g */
    if (!mpu_write_reg(hi2c, MPU6050_REG_ACCEL_CFG, 0x00U)) { return false; }
    return true;
#else
    (void)hi2c;
    (void)mpu_write_reg;
    return true;
#endif
}

bool MPU6050_ReadScaled(void *hi2c, MPU6050_RawScaled_t *out_data)
{
#ifdef STM32F103xB
    uint8_t raw[14];
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;

    if (out_data == 0)
    {
        return false;
    }

    if (HAL_I2C_Mem_Read((I2C_HandleTypeDef *)hi2c, MPU6050_I2C_ADDR,
                         MPU6050_REG_ACCEL_XOUT_H, 1U, raw, 14U, 20U) != HAL_OK)
    {
        return false;
    }

    ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
    gx = (int16_t)(((uint16_t)raw[8] << 8) | raw[9]);
    gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
    gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

    out_data->ax_g = (float)ax / ACCEL_SENSITIVITY_2G;
    out_data->ay_g = (float)ay / ACCEL_SENSITIVITY_2G;
    out_data->az_g = (float)az / ACCEL_SENSITIVITY_2G;
    out_data->gx_dps = (float)gx / GYRO_SENSITIVITY_250DPS;
    out_data->gy_dps = (float)gy / GYRO_SENSITIVITY_250DPS;
    out_data->gz_dps = (float)gz / GYRO_SENSITIVITY_250DPS;
    return true;
#else
    (void)hi2c;
    if (out_data != 0)
    {
        out_data->ax_g = 0.0f;
        out_data->ay_g = 0.0f;
        out_data->az_g = 1.0f;
        out_data->gx_dps = 0.0f;
        out_data->gy_dps = 0.0f;
        out_data->gz_dps = 0.0f;
    }
    return true;
#endif
}
