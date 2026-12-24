#ifndef SMART_4WD_WHEEL_ODOMETRY_H
#define SMART_4WD_WHEEL_ODOMETRY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 2x LM393 (FC-03) 20-yarikli optik enkoder odometri ve PI hiz esitleme durumu.
 * Tek kanalli optik sensorlerde yon, aktif motor surus yonunden (+1 / -1) belirlenir.
 */
typedef struct
{
    volatile int32_t ticks_left;             /* Toplam isaretli sol enkoder sayaci (ISR) */
    volatile int32_t ticks_right;            /* Toplam isaretli sag enkoder sayaci (ISR) */
    volatile uint32_t last_pulse_us_left;    /* Son sol darbe zamani (32-bit us, ISR) */
    volatile uint32_t last_pulse_us_right;   /* Son sag darbe zamani (32-bit us, ISR) */
    volatile uint32_t last_period_us_left;   /* Son iki sol darbe arasi sure (us, ISR) */
    volatile uint32_t last_period_us_right;  /* Son iki sag darbe arasi sure (us, ISR) */
    volatile int8_t last_dir_left;           /* Son sol darbe yonu (+1 / -1, ISR) */
    volatile int8_t last_dir_right;          /* Son sag darbe yonu (+1 / -1, ISR) */
    volatile bool has_pulse_left;            /* Sol enkoderden en az bir darbe geldi mi */
    volatile bool has_pulse_right;           /* Sag enkoderden en az bir darbe geldi mi */
    volatile bool active;                    /* En az bir enkoder darbesi alindi mi */

    int32_t prev_ticks_left;
    int32_t prev_ticks_right;
    float time_since_pulse_s_left;           /* Sol darbesiz gecen sure (s) */
    float time_since_pulse_s_right;          /* Sag darbesiz gecen sure (s) */
    float dist_left_cm;                      /* Sol tekerlek kumulatif yol (cm) */
    float dist_right_cm;                     /* Sag tekerlek kumulatif yol (cm) */
    float heading_deg;                       /* Saat yonu (+) integral donus acisi (derece) */
    float vel_left_cms;                      /* Hibrit M/T + EMA sol tekerlek hizi (cm/s) */
    float vel_right_cms;                     /* Hibrit M/T + EMA sag tekerlek hizi (cm/s) */
    float vehicle_speed_cms;                 /* Ortalama arac cizgisel hizi (cm/s) */
    float total_distance_cm;                 /* Kat edilen net dogrusal mesafe (cm) */
    float traveled_abs_cm;                   /* Kat edilen mutlak toplam yol (cm) */
    bool motor_gate_enabled;                 /* Motor dururken titresim kilidi aktif mi */
    bool motor_active_left;                  /* Sol motor aktif suruluyor mu */
    bool motor_active_right;                 /* Sag motor aktif suruluyor mu */
    float motor_idle_s_left;                 /* Sol motorun durgun gecirdigi sure (s) */
    float motor_idle_s_right;                /* Sag motorun durgun gecirdigi sure (s) */
} WheelOdometry_t;

void WheelOdometry_Init(WheelOdometry_t *odom);
void WheelOdometry_ResetDistance(WheelOdometry_t *odom);
void WheelOdometry_SetMotorActive(WheelOdometry_t *odom, bool left_active, bool right_active);
bool WheelOdometry_IsChannelGated(const WheelOdometry_t *odom, bool is_right_wheel);

/**
 * GPIO 36 (Sol) ve GPIO 39 (Sag) EXTI kesmesinden cagrilir.
 * ENC_MIN_PULSE_INTERVAL_US altindaki optik titresim darbelerini eler.
 * now_us parametresi gercek 32-bit monoton mikrosaniye sayaci olmalidir.
 */
bool WheelOdometry_OnPulseISR(WheelOdometry_t *odom, bool is_right_wheel,
                              int8_t motor_dir_sign, uint32_t now_us);

/**
 * 100 Hz (10 ms) kontrol dongusunde hibrit M/T (1/T) hiz, yol ve yon acisini gunceller.
 */
void WheelOdometry_Update(WheelOdometry_t *odom, float dt_s);

/**
 * Her iki enkoder kanalinin da aktif ve saglikli olup olmadigini denetler.
 */
bool WheelOdometry_IsDualHealthy(const WheelOdometry_t *odom);

/**
 * Duz ileri/geri suruste hiz farki + kumulatif mesafe farki (PI) ile PWM trimi hesaplar.
 * Pozitif donus: sol motoru hizlandir / sag motoru yavaslat.
 */
float WheelOdometry_ComputeSyncTrimPI(const WheelOdometry_t *odom,
                                      float throttle_norm, float steer_norm,
                                      float rel_diff_cm);

/**
 * Geriye donuk uyumlu oransal trim sarmalayicisi.
 */
float WheelOdometry_ComputeSyncTrim(const WheelOdometry_t *odom,
                                    float throttle_norm, float steer_norm);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_WHEEL_ODOMETRY_H */
