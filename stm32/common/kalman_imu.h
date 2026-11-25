#ifndef SMART_4WD_KALMAN_IMU_H
#define SMART_4WD_KALMAN_IMU_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Eldiven tarafi tek eksenli 2-durumlu [angle, bias] Kalman filtresi.
 * FPU olmayan STM32F103C8T6 icin tamamen tek duyarlikli float ile calisir.
 */
typedef struct
{
    float angle_deg;    /* Kestirilen aci (derece) */
    float bias_dps;     /* Kestirilen jiroskop sapmasi (derece/saniye) */
    float rate_dps;     /* Sapmadan arindirilmis acisal hiz (derece/saniye) */
    float q_angle;      /* Surec gurultusu - aci */
    float q_bias;       /* Surec gurultusu - gyro bias */
    float r_measure;    /* Ivmeolcer olcum gurultusu varyansi */
    float P[2][2];      /* 2x2 hata kovaryans matrisi */
    bool initialized;   /* Ilk aci ile baslatildi mi */
} KalmanIMU_t;

/**
 * Acilis sirasinda ~1 saniye boyunca gyro bias ve elin rahat durus acisini (Tare)
 * toplayan otomatik kalibrasyon yapisi.
 */
typedef struct
{
    float sum_gx_dps;
    float sum_gy_dps;
    float sum_pitch_deg;
    float sum_roll_deg;
    uint32_t sample_count;
    uint32_t rejected_count;
    float gyro_bias_x_dps;
    float gyro_bias_y_dps;
    float tare_pitch_deg;
    float tare_roll_deg;
    bool completed;
} GloveCalib_t;

void KalmanIMU_Init(KalmanIMU_t *kf, float q_angle, float q_bias, float r_measure);
void KalmanIMU_Reset(KalmanIMU_t *kf, float initial_angle_deg);
float KalmanIMU_UpdateAdaptive(KalmanIMU_t *kf, float accel_angle_deg, float gyro_rate_dps,
                               float accel_mag_g, float dt_s);
float KalmanIMU_Update(KalmanIMU_t *kf, float accel_angle_deg, float gyro_rate_dps, float dt_s);

void KalmanIMU_ComputeAccelAngles(float ax_g, float ay_g, float az_g,
                                  float *out_pitch_deg, float *out_roll_deg);

void GloveCalib_Init(GloveCalib_t *cal);
void GloveCalib_AddSample(GloveCalib_t *cal, float ax_g, float ay_g, float az_g,
                          float gx_dps, float gy_dps);
bool GloveCalib_Finalize(GloveCalib_t *cal);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_KALMAN_IMU_H */
