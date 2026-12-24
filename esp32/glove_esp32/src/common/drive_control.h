#ifndef SMART_4WD_DRIVE_CONTROL_H
#define SMART_4WD_DRIVE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#include "espnow_protocol.h"
#include "wheel_odometry.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Arac sistem durumlari (Durum Makinesi).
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
 * Mod 4 (Cift Sensor + LM393 Enkoderli Otomatik Paralel Park) alt durumlari.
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
 * Debounce destekli eldiven buton yoneticisi (4 modda akilli buton gorevleri):
 *   - Buton 1 (Mod): 1 -> 2 -> 3 -> 4 -> 1 (Mod 3/4 giriste guvenli duraklatilmis baslar)
 *   - Mod 1: Buton 2 = Hiz +10%, Buton 3 = Hiz -10%
 *   - Mod 2: Buton 2 = Azami hiz tavani +10%, Buton 3 = -10% (40..100%)
 *   - Mod 3: Buton 2 = Baslat/Duraklat, Buton 3 = Otonom hiz kademesi (50->65->40->50%)
 *   - Mod 4: Buton 2 = Sag/Sol park yonu, Buton 3 = Parki Baslat/Durdur (Sifirla)
 */
typedef struct
{
    bool raw_state[3];
    bool stable_state[3];
    uint32_t last_change_ms[3];
    DriveMode_t current_mode;
    uint8_t cruise_speed_pct;
    uint8_t joystick_max_speed_pct;
    uint8_t auto_speed_pct;
    bool auto_running;
    bool park_left;
    bool park_running;
} GloveButtonManager_t;

/**
 * Arac kontrol cikisi (motor PWM, cift servo, LED, buzzer ve ADAS/odometri durumu).
 */
typedef struct
{
    SystemState_t sys_state;
    DriveMode_t active_mode;
    int16_t pwm_left;               /* -MAX_PWM .. +MAX_PWM */
    int16_t pwm_right;              /* -MAX_PWM .. +MAX_PWM */
    uint8_t front_servo_angle_deg;  /* On SG90: 0, 90 veya 180 derece */
    uint8_t rear_servo_angle_deg;   /* Arka SG90: 0, 90 veya 180 derece */
    ParkLedColor_t park_led_color;  /* Yesil / Sari / Kirmizi / Kapali */
    bool brake_led_on;              /* Arka 2x Kirmizi Fren LED */
    bool reverse_led_on;            /* Arka 1x Beyaz Geri Vites LED */
    bool buzzer_on;                 /* Aktif Buzzer anlik cikis durumu */
    bool adas_active;               /* Kapali cevrim PD ADAS freni devrede mi (on veya arka) */
    bool adas_forward_blocked;      /* On kritik mesafe altinda ileri yon kilitli mi */
    bool adas_reverse_blocked;      /* Arka kritik mesafe altinda geri yon kilitli mi */
    bool emergency_brake;           /* TB6612FNG aktif kisa devre freni (short-brake) */
    bool armed;                     /* Sifir gaz / notr pozisyon guvenlik kilidi acik mi */
    int8_t speed_display_pct;       /* OLED kokpit hiz yuzdesi (-100 .. +100) */
    float actual_speed_cms;         /* LM393 optik enkoder cizgisel hizi (cm/s) */
    bool auto_paused;               /* Mod 3 duraklatma bekleme durumu */
    bool park_paused;               /* Mod 4 baslatma bekleme durumu */
    bool park_left_side;            /* Mod 4 secili park yonu (false=sag, true=sol) */
    bool park_completed;            /* Mod 4 park tamamlandi mi */
    uint8_t target_speed_pct;       /* OLED satir 7: Mod 1 hedef / Mod 2 tavan / Mod 3 otonom hiz (%) */
} VehicleCommandOutput_t;

/**
 * Arac durum makinesi ve rampa durum yapisi (tamamen reentrant, global durum yok).
 */
typedef struct
{
    SystemState_t sys_state;
    DriveMode_t active_mode;
    EspNowControlPacket_t last_pkt;
    uint32_t boot_start_ms;
    uint32_t last_rx_ms;
    uint16_t last_rx_seq;
    uint32_t rx_packet_count;
    uint32_t rx_dropped_packets;
    bool has_ever_connected;
    bool rx_seen_first_packet;
    bool armed;

    /* Rampa sinirlayici mevcut PWM durumlari */
    float current_pwm_left;
    float current_pwm_right;
    float prev_target_speed_norm;
    uint32_t brake_hold_until_ms;

    /* ADAS histerezis kilit durumlari */
    bool front_adas_latched_block;
    bool rear_adas_latched_block;

    /* Duz gidis PI senkronizasyon referansi */
    bool straight_sync_active;
    float straight_ref_diff_cm;

    /* Mod 3 Otonom Dur-Bak-Don durum degiskenleri */
    AutoSubState_t auto_state;
    uint32_t auto_state_start_ms;
    float auto_dist_right_cm;
    float auto_dist_left_cm;
    float auto_turn_start_heading_deg;
    bool auto_turn_right;
    bool auto_turn_180;

    /* Mod 4 Otomatik Paralel Park durum degiskenleri (Enkoder + Arka HC-SR04 korumali) */
    ParkSubState_t park_state;
    uint32_t park_state_start_ms;
    uint32_t park_gap_start_ms;
    float park_gap_start_dist_cm;
    float park_turn_start_heading_deg;
    bool park_gap_timing;
    bool park_saw_first_wall;
    bool park_rear_needs_settle;
    bool park_left_side;

    /* Buzzer periyodik zamanlayici */
    uint32_t last_beep_toggle_ms;
    bool buzzer_phase;
} VehicleFSM_t;

float DriveControl_ApplyDeadzoneAndExpo(float angle_deg, float deadzone_deg,
                                        float max_deg, float expo);
float DriveControl_MapNormToPwm(float norm_cmd, uint16_t min_pwm, uint16_t max_pwm);
float DriveControl_SlewLimit(float current_val, float target_val,
                             float max_rate_per_sec, float dt_s);
float DriveControl_ComputeAdasThrottleScaleHyst(float dist_cm, float approach_speed_cms,
                                                bool prev_blocked,
                                                bool *out_adas_active,
                                                bool *out_dir_blocked);
float DriveControl_ComputeAdasThrottleScale(float dist_cm, float approach_speed_cms,
                                            bool *out_adas_active,
                                            bool *out_dir_blocked);

void GloveButtonManager_Init(GloveButtonManager_t *mgr);
void GloveButtonManager_Update(GloveButtonManager_t *mgr, uint32_t now_ms,
                               bool btn_mode_pressed,
                               bool btn_speed_up_pressed,
                               bool btn_speed_down_pressed);
uint8_t GloveButtonManager_GetActiveSpeedPct(const GloveButtonManager_t *mgr);
uint8_t GloveButtonManager_GetPacketFlags(const GloveButtonManager_t *mgr);

void VehicleFSM_Init(VehicleFSM_t *fsm, uint32_t now_ms);
void VehicleFSM_OnEspNowPacket(VehicleFSM_t *fsm, const EspNowControlPacket_t *pkt, uint32_t now_ms);
void VehicleFSM_Update(VehicleFSM_t *fsm, uint32_t now_ms, float dt_s,
                       float front_dist_cm, float front_approach_cms,
                       float rear_dist_cm, float rear_approach_cms,
                       const WheelOdometry_t *odom,
                       bool sensors_ok, VehicleCommandOutput_t *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_DRIVE_CONTROL_H */
