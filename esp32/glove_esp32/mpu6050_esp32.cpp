#include "mpu6050_esp32.h"

#include <Wire.h>

static constexpr float ACCEL_SENSITIVITY_2G    = 16384.0f;
static constexpr float GYRO_SENSITIVITY_250DPS = 131.0f;

static bool mpu_write_reg(uint8_t reg, uint8_t val)
{
    Wire.beginTransmission(MPU6050_I2C_ADDR_7BIT);
    Wire.write(reg);
    Wire.write(val);
    return (Wire.endTransmission() == 0U);
}

static bool mpu_read_bytes(uint8_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(MPU6050_I2C_ADDR_7BIT);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0U)
    {
        return false;
    }
    uint8_t got = Wire.requestFrom((uint8_t)MPU6050_I2C_ADDR_7BIT, (uint8_t)len);
    if (got != len)
    {
        return false;
    }
    for (uint8_t i = 0U; i < len; ++i)
    {
        buf[i] = (uint8_t)Wire.read();
    }
    return true;
}

bool mpu6050_init(void)
{
    uint8_t who = 0U;
    if (!mpu_read_bytes(MPU6050_REG_WHO_AM_I, &who, 1U))
    {
        return false;
    }
    if (who != 0x68U && who != 0x70U)
    {
        return false;
    }

    if (!mpu_write_reg(MPU6050_REG_PWR_MGMT_1, 0x01U)) { return false; } /* X-Gyro PLL saat */
    if (!mpu_write_reg(MPU6050_REG_SMPLRT_DIV, 0x09U)) { return false; } /* 100 Hz */
    if (!mpu_write_reg(MPU6050_REG_CONFIG,     0x03U)) { return false; } /* DLPF ~44 Hz */
    if (!mpu_write_reg(MPU6050_REG_GYRO_CFG,   0x00U)) { return false; } /* +/- 250 deg/s */
    if (!mpu_write_reg(MPU6050_REG_ACCEL_CFG,  0x00U)) { return false; } /* +/- 2g */
    return true;
}

bool mpu6050_read_scaled(MPU6050_Scaled *out_data)
{
    uint8_t raw[14];
    if (out_data == nullptr)
    {
        return false;
    }
    if (!mpu_read_bytes(MPU6050_REG_ACCEL_XOUT, raw, 14U))
    {
        return false;
    }

    int16_t ax = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    int16_t ay = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    int16_t az = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);
    int16_t gx = (int16_t)(((uint16_t)raw[8] << 8) | raw[9]);
    int16_t gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
    int16_t gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

    out_data->ax_g = (float)ax / ACCEL_SENSITIVITY_2G;
    out_data->ay_g = (float)ay / ACCEL_SENSITIVITY_2G;
    out_data->az_g = (float)az / ACCEL_SENSITIVITY_2G;
    out_data->gx_dps = (float)gx / GYRO_SENSITIVITY_250DPS;
    out_data->gy_dps = (float)gy / GYRO_SENSITIVITY_250DPS;
    out_data->gz_dps = (float)gz / GYRO_SENSITIVITY_250DPS;
    return true;
}
