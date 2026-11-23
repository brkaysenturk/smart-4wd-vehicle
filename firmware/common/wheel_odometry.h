#ifndef SMART_4WD_WHEEL_ODOMETRY_H
#define SMART_4WD_WHEEL_ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 2x LM393 (FC-03) 20-yarikli optik enkoder odometri ve hiz esitleme durumu.
 * Tek kanalli optik sensorlerde yon, aktif motor surus yonunden (+1 / -1) belirlenir.
 */
typedef struct
{
    int32_t ticks_left;             /* Toplam isaretli sol enkoder sayaci */
    int32_t ticks_right;            /* Toplam isaretli sag enkoder sayaci */
    int32_t prev_ticks_left;
    int32_t prev_ticks_right;
    uint32_t last_pulse_us_left;    /* Glitch reddi icin son sol darbe zamani (us) */
    uint32_t last_pulse_us_right;   /* Glitch reddi icin son sag darbe zamani (us) */
    float vel_left_cms;             /* EMA filtreli sol tekerlek hizi (cm/s) */
    float vel_right_cms;            /* EMA filtreli sag tekerlek hizi (cm/s) */
    float vehicle_speed_cms;        /* Ortalama arac cizgisel hizi (cm/s) */
    float total_distance_cm;        /* Kat edilen net dogrusal mesafe (cm) */
    float traveled_abs_cm;          /* Kat edilen mutlak toplam yol (cm) */
    bool active;                    /* En az bir enkoder darbesi alindi mi */
} WheelOdometry_t;

void WheelOdometry_Init(WheelOdometry_t *odom);
void WheelOdometry_ResetDistance(WheelOdometry_t *odom);

/**
 * PB10 (Sol) ve PB11 (Sag) EXTI kesmesinden cagrilir.
 * ENC_MIN_PULSE_INTERVAL_US altindaki optik titresim darbelerini eler.
 */
bool WheelOdometry_OnPulseISR(WheelOdometry_t *odom, bool is_right_wheel,
                              int8_t motor_dir_sign, uint32_t now_us);

/**
 * 100 Hz (10 ms) kontrol dongusunde hiz ve mesafe kestirimini gunceller.
 */
void WheelOdometry_Update(WheelOdometry_t *odom, float dt_s);

/**
 * Duz ileri/geri suruste sol ve sag TT motor hiz farkini azaltmak icin
 * oransal PWM dengeleme duzeltmesi (trim) hesaplar.
 * Pozitif donus: sol motoru hizlandir / sag motoru yavaslat.
 */
float WheelOdometry_ComputeSyncTrim(const WheelOdometry_t *odom,
                                    float throttle_norm, float steer_norm);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_WHEEL_ODOMETRY_H */
