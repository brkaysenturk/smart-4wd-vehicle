#ifndef SMART_4WD_ULTRASONIC_FILTER_H
#define SMART_4WD_ULTRASONIC_FILTER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define US_MEDIAN_MAX_WINDOW 5U

/**
 * Anlik 0 cm veya spike hatalarini ayiklayan 5 orneklemli medyan filtresi.
 */
typedef struct
{
    float buffer[US_MEDIAN_MAX_WINDOW];
    uint8_t count;
    uint8_t write_idx;
    uint8_t out_of_range_count;
    float last_valid_cm;
} Median5Filter_t;

/**
 * Arac tarafi 1D mesafe ve yaklasma hizi Kalman filtresi.
 * Durum vektoru: x = [d_cm, d_dot_cms]^T
 */
typedef struct
{
    float d_cm;         /* Kestirilen gurultusuz on mesafe (cm) */
    float d_dot_cms;    /* Kestirilen mesafe degisim hizi (cm/s; negatif = yaklasiyor) */
    float q_pos;        /* Konum surec gurultusu */
    float q_vel;        /* Hiz surec gurultusu */
    float r_meas;       /* Olcum gurultusu varyansi */
    float P[2][2];      /* Hata kovaryans matrisi */
    bool initialized;
} UltrasonicKalman_t;

/**
 * Medyan + Kalman pipeline ciktisi.
 */
typedef struct
{
    float raw_cm;
    float median_cm;
    float filtered_cm;
    float approach_speed_cms; /* Pozitif deger engele yaklasma hizini gosterir (cm/s) */
    bool measurement_valid;
} UltrasonicState_t;

void Median5_Init(Median5Filter_t *mf, float initial_cm);
float Median5_Push(Median5Filter_t *mf, float raw_cm, float min_valid_cm, float max_valid_cm,
                   bool *out_valid);

void UltrasonicKalman_Init(UltrasonicKalman_t *ukf, float q_pos, float q_vel, float r_meas);
void UltrasonicKalman_Reset(UltrasonicKalman_t *ukf, float initial_d_cm);
void UltrasonicKalman_Update(UltrasonicKalman_t *ukf, float z_cm, float dt_s,
                             float *out_d_cm, float *out_approach_cms);

void UltrasonicPipeline_Init(Median5Filter_t *mf, UltrasonicKalman_t *ukf, float initial_cm);
void UltrasonicPipeline_Invalidate(Median5Filter_t *mf, UltrasonicKalman_t *ukf);
void UltrasonicPipeline_Step(Median5Filter_t *mf, UltrasonicKalman_t *ukf,
                             float raw_cm, float dt_s, UltrasonicState_t *out_state);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_ULTRASONIC_FILTER_H */
