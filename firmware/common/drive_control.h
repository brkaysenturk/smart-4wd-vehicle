#ifndef SMART_4WD_DRIVE_CONTROL_H
#define SMART_4WD_DRIVE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "rf_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Arac sistem durumlari (State Machine).
 */
typedef enum
{
    SYS_BOOT_SELFTEST = 0,
    SYS_WAIT_SIGNAL,
    SYS_RUNNING,
    SYS_FAILSAFE
} SystemState_t;

/**
 * Mod 3 (Otonom Dur-Bak-Don) alt durumlari.
 */
typedef enum
{
    AUTO_DRIVE_FORWARD = 0,
    AUTO_BRAKE_WAIT,
    AUTO_LOOK_RIGHT,
    AUTO_LOOK_LEFT,
    AUTO_DECIDE_AND_TURN,
    AUTO_REVERSE_ESCAPE,
    AUTO_SERVO_RECENTER
} AutoSubState_t;

/**
 * Mod 4 (Otomatik Paralel Park) alt durumlari.
 */
typedef enum
{
    PARK_TURN_SENSOR_SIDE = 0,
    PARK_PASS_FIRST_OBSTACLE,
    PARK_MEASURE_GAP,
    PARK_STOP_BEFORE_MANEUVER,
    PARK_PHASE_T1_BACK_RIGHT,
    PARK_PHASE_T2_BACK_STRAIGHT,
    PARK_PHASE_T3_BACK_LEFT,
    PARK_PHASE_T4_ALIGN_FWD,
    PARK_DONE
} ParkSubState_t;

/**
 * Park sensoru LED renk seviyesi.
 */
typedef enum
{
    PARK_LED_OFF = 0,
    PARK_LED_GREEN,
    PARK_LED_YELLOW,
    PARK_LED_RED
} ParkLedColor_t;

/**
 * Debounce destekli eldiven buton yoneticisi.
 * Kurallar:
 *   Buton 1 (Mod): Sadece modlar arasi gecis (1 -> 2 -> 3 -> 4 -> 1).
 *   Buton 2 (Hiz +): Sadece Mod 1'de sabit hizi +%10 artirir; diger modlarda islevsiz.
 *   Buton 3 (Hiz -): Sadece Mod 1'de sabit hizi -%10 azaltir; diger modlarda islevsiz.
 */
typedef struct
{
    bool raw_state[3];
    bool stable_state[3];
    uint32_t last_change_ms[3];
    DriveMode_t current_mode;
    uint8_t cruise_speed_pct;
} GloveButtonManager_t;

/**
 * Arac kontrol cikisi (motor PWM, servo, LED ve buzzer komutlari).
 */
typedef struct
{
    SystemState_t sys_state;
    DriveMode_t active_mode;
    int16_t pwm_left;               /* -MAX_PWM .. +MAX_PWM */
    int16_t pwm_right;              /* -MAX_PWM .. +MAX_PWM */
    uint8_t servo_angle_deg;        /* 0, 90 veya 180 derece */
    ParkLedColor_t park_led_color;  /* Yesil / Sari / Kirmizi / Kapali */
    bool brake_led_on;              /* Arka 2x Kirmizi Fren LED */
    bool reverse_led_on;            /* Arka 1x Beyaz Geri Vites LED */
    bool buzzer_on;                 /* Aktif Buzzer anlik cikis durumu */
    bool adas_active;               /* Kapali cevrim PD ADAS freni devrede mi */
    bool adas_forward_blocked;      /* Kritik mesafe altinda ileri yon kilitli mi */
    int8_t speed_display_pct;       /* OLED kokpit hiz yuzdesi (-100 .. +100) */
} VehicleCommandOutput_t;

/**
 * Arac durum makinesi ve rampa durum yapisi.
 */
typedef struct
{
    SystemState_t sys_state;
    DriveMode_t active_mode;
    uint32_t boot_start_ms;
    uint32_t last_rx_ms;
    uint16_t last_rx_seq;
    bool has_ever_connected;
    bool rx_seen_first_packet;

    /* Rampa sinirlayici (slew-rate limiter) mevcut PWM durumlari */
    float current_pwm_left;
    float current_pwm_right;
    float prev_target_speed_norm;
    uint32_t brake_hold_until_ms;

    /* Mod 3 Otonom Dur-Bak-Don durum degiskenleri */
    AutoSubState_t auto_state;
    uint32_t auto_state_start_ms;
    float auto_dist_right_cm;
    float auto_dist_left_cm;
    bool auto_turn_right;

    /* Mod 4 Otomatik Paralel Park durum degiskenleri */
    ParkSubState_t park_state;
    uint32_t park_state_start_ms;
    uint32_t park_gap_start_ms;
    bool park_gap_timing;

    /* Buzzer periyodik zamanlayici */
    uint32_t last_beep_toggle_ms;
    bool buzzer_phase;
} VehicleFSM_t;

float DriveControl_ApplyDeadzoneAndExpo(float angle_deg, float deadzone_deg,
                                        float max_deg, float expo);
float DriveControl_MapNormToPwm(float norm_cmd, uint16_t min_pwm, uint16_t max_pwm);
float DriveControl_SlewLimit(float current_val, float target_val,
                             float max_rate_per_sec, float dt_s);
float DriveControl_ComputeAdasThrottleScale(float dist_cm, float approach_speed_cms,
                                            bool *out_adas_active,
                                            bool *out_forward_blocked);

void GloveButtonManager_Init(GloveButtonManager_t *mgr);
void GloveButtonManager_Update(GloveButtonManager_t *mgr, uint32_t now_ms,
                               bool btn_mode_pressed,
                               bool btn_speed_up_pressed,
                               bool btn_speed_down_pressed);

void VehicleFSM_Init(VehicleFSM_t *fsm, uint32_t now_ms);
void VehicleFSM_OnRfPacket(VehicleFSM_t *fsm, const RfControlPacket_t *pkt, uint32_t now_ms);
void VehicleFSM_Update(VehicleFSM_t *fsm, uint32_t now_ms, float dt_s,
                       float dist_cm, float approach_speed_cms,
                       bool sensors_ok, VehicleCommandOutput_t *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_DRIVE_CONTROL_H */
