#include "kalman_imu.h"
#include "config.h"

#include <math.h>

#define RAD_TO_DEG_F 57.2957795f

void KalmanIMU_Init(KalmanIMU_t *kf, float q_angle, float q_bias, float r_measure)
{
    if (kf == 0)
    {
        return;
    }
    kf->q_angle = q_angle;
    kf->q_bias = q_bias;
    kf->r_measure = r_measure;
    KalmanIMU_Reset(kf, 0.0f);
    kf->initialized = false;
}

void KalmanIMU_Reset(KalmanIMU_t *kf, float initial_angle_deg)
{
    if (kf == 0)
    {
        return;
    }
    kf->angle_deg = initial_angle_deg;
    kf->bias_dps = 0.0f;
    kf->rate_dps = 0.0f;
    kf->P[0][0] = 1.0f;
    kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f;
    kf->P[1][1] = 0.5f;
    kf->initialized = true;
}

float KalmanIMU_UpdateAdaptive(KalmanIMU_t *kf, float accel_angle_deg, float gyro_rate_dps,
                               float accel_mag_g, float dt_s)
{
    float rate;
    float p00_temp;
    float p01_temp;
    float y_innov;
    float r_eff;
    float S;
    float K0;
    float K1;
    float p_sym;

    if (kf == 0)
    {
        return accel_angle_deg;
    }

    if (!kf->initialized)
    {
        KalmanIMU_Reset(kf, accel_angle_deg);
        return kf->angle_deg;
    }

    if (dt_s <= 0.0f)
    {
        dt_s = 0.01f;
    }

    /* 1. Adim: Durum ve kovaryans tahmini (Predict) */
    rate = gyro_rate_dps - kf->bias_dps;
    kf->rate_dps = rate;
    kf->angle_deg += dt_s * rate;

    kf->P[0][0] += dt_s * (dt_s * kf->P[1][1] - kf->P[0][1] - kf->P[1][0] + kf->q_angle);
    kf->P[0][1] -= dt_s * kf->P[1][1];
    kf->P[1][0] -= dt_s * kf->P[1][1];
    kf->P[1][1] += kf->q_bias * dt_s;

    /* 2. Adim: Dogrusal el ivmesi reddi (Adaptive R) + Kalman guncellemesi */
    r_eff = kf->r_measure;
    if (fabsf(accel_mag_g - 1.0f) > KF_IMU_ACCEL_GATE_G)
    {
        r_eff *= KF_IMU_ACCEL_R_MULT;
    }

    S = kf->P[0][0] + r_eff;
    if (S < 1e-6f)
    {
        S = 1e-6f;
    }
    K0 = kf->P[0][0] / S;
    K1 = kf->P[1][0] / S;

    y_innov = accel_angle_deg - kf->angle_deg;
    kf->angle_deg += K0 * y_innov;
    kf->bias_dps += K1 * y_innov;

    p00_temp = kf->P[0][0];
    p01_temp = kf->P[0][1];

    kf->P[0][0] -= K0 * p00_temp;
    kf->P[0][1] -= K0 * p01_temp;
    kf->P[1][0] -= K1 * p00_temp;
    kf->P[1][1] -= K1 * p01_temp;

    p_sym = 0.5f * (kf->P[0][1] + kf->P[1][0]);
    kf->P[0][1] = p_sym;
    kf->P[1][0] = p_sym;

    return kf->angle_deg;
}

float KalmanIMU_Update(KalmanIMU_t *kf, float accel_angle_deg, float gyro_rate_dps, float dt_s)
{
    return KalmanIMU_UpdateAdaptive(kf, accel_angle_deg, gyro_rate_dps, 1.0f, dt_s);
}

void KalmanIMU_ComputeAccelAngles(float ax_g, float ay_g, float az_g,
                                  float *out_pitch_deg, float *out_roll_deg)
{
    float pitch_denom;
    float roll_denom;

    pitch_denom = sqrtf(ay_g * ay_g + az_g * az_g);
    if (pitch_denom < 1e-4f)
    {
        pitch_denom = 1e-4f;
    }

    roll_denom = sqrtf(ax_g * ax_g + az_g * az_g);
    if (roll_denom < 1e-4f)
    {
        roll_denom = 1e-4f;
    }

    if (out_pitch_deg != 0)
    {
        *out_pitch_deg = atan2f(-ax_g, pitch_denom) * RAD_TO_DEG_F;
    }
    if (out_roll_deg != 0)
    {
        *out_roll_deg = atan2f(ay_g, roll_denom) * RAD_TO_DEG_F;
    }
}

void GloveCalib_Init(GloveCalib_t *cal)
{
    if (cal == 0)
    {
        return;
    }
    cal->sum_gx_dps = 0.0f;
    cal->sum_gy_dps = 0.0f;
    cal->sum_pitch_deg = 0.0f;
    cal->sum_roll_deg = 0.0f;
    cal->sample_count = 0U;
    cal->rejected_count = 0U;
    cal->gyro_bias_x_dps = 0.0f;
    cal->gyro_bias_y_dps = 0.0f;
    cal->tare_pitch_deg = 0.0f;
    cal->tare_roll_deg = 0.0f;
    cal->completed = false;
}

void GloveCalib_AddSample(GloveCalib_t *cal, float ax_g, float ay_g, float az_g,
                          float gx_dps, float gy_dps)
{
    float pitch_deg = 0.0f;
    float roll_deg = 0.0f;
    float accel_mag;

    if (cal == 0 || cal->completed)
    {
        return;
    }

    accel_mag = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    if (fabsf(gx_dps) > GLOVE_CALIB_MAX_GYRO_DPS ||
        fabsf(gy_dps) > GLOVE_CALIB_MAX_GYRO_DPS ||
        fabsf(accel_mag - 1.0f) > 0.25f)
    {
        cal->rejected_count += 1U;
        return;
    }

    KalmanIMU_ComputeAccelAngles(ax_g, ay_g, az_g, &pitch_deg, &roll_deg);
    cal->sum_gx_dps += gx_dps;
    cal->sum_gy_dps += gy_dps;
    cal->sum_pitch_deg += pitch_deg;
    cal->sum_roll_deg += roll_deg;
    cal->sample_count += 1U;
}

bool GloveCalib_Finalize(GloveCalib_t *cal)
{
    float inv_n;

    if (cal == 0 || cal->sample_count < GLOVE_CALIB_MIN_SAMPLES)
    {
        return false;
    }

    inv_n = 1.0f / (float)cal->sample_count;
    cal->gyro_bias_x_dps = cal->sum_gx_dps * inv_n;
    cal->gyro_bias_y_dps = cal->sum_gy_dps * inv_n;
    cal->tare_pitch_deg = cal->sum_pitch_deg * inv_n;
    cal->tare_roll_deg = cal->sum_roll_deg * inv_n;
    cal->completed = true;
    return true;
}
