/**
 * ============================================================================
 * MASAUSTU (BENCH) DONANIM BILESEN DOGRULAMA PROGRAMI
 * ============================================================================
 * Arac veya eldiven sasisini toplamadan once her bir bilesenin (Cift HC-SR04,
 * Cift SG90 Servo, 2x LM393 Enkoder, LED'ler, Buzzer, Motorlar ve RF)
 * sagligini adim adim dogrulamak icin kullanilir.
 */

#include "config.h"
#include "kalman_imu.h"
#include "ultrasonic_filter.h"
#include "wheel_odometry.h"
#include "drive_control.h"
#include "rf_protocol.h"

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

typedef enum
{
    BENCH_LED_BUZZER = 0,
    BENCH_DUAL_SERVO_SWEEP,
    BENCH_DUAL_ULTRASONIC_READ,
    BENCH_MOTOR_AND_ENCODER,
    BENCH_RF_LINK_PING
} BenchStage_t;

static BenchStage_t g_stage = BENCH_LED_BUZZER;
static uint32_t g_stage_tick_ms = 0U;

void BenchTest_Init(uint32_t now_ms)
{
    g_stage = BENCH_LED_BUZZER;
    g_stage_tick_ms = now_ms;
}

BenchStage_t BenchTest_Step(uint32_t now_ms, float front_raw_cm, float rear_raw_cm,
                            const WheelOdometry_t *odom,
                            VehicleCommandOutput_t *out_preview)
{
    uint32_t elapsed = now_ms - g_stage_tick_ms;

    if (out_preview != 0)
    {
        out_preview->sys_state = SYS_BOOT_SELFTEST;
        out_preview->active_mode = MODE_1_CRUISE;
        out_preview->pwm_left = 0;
        out_preview->pwm_right = 0;
        out_preview->front_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_preview->rear_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_preview->park_led_color = PARK_LED_OFF;
        out_preview->brake_led_on = false;
        out_preview->reverse_led_on = false;
        out_preview->buzzer_on = false;
        out_preview->adas_active = false;
        out_preview->adas_forward_blocked = false;
        out_preview->adas_reverse_blocked = false;
        out_preview->emergency_brake = false;
        out_preview->armed = false;
        out_preview->speed_display_pct = 0;
        out_preview->actual_speed_cms = (odom != 0) ? odom->vehicle_speed_cms : 0.0f;
    }

    switch (g_stage)
    {
        case BENCH_LED_BUZZER:
            if (out_preview != 0)
            {
                out_preview->park_led_color = PARK_LED_YELLOW;
                out_preview->brake_led_on = true;
                out_preview->reverse_led_on = true;
                out_preview->buzzer_on = (elapsed < 150U);
            }
            if (elapsed >= 1000U)
            {
                g_stage = BENCH_DUAL_SERVO_SWEEP;
                g_stage_tick_ms = now_ms;
            }
            break;

        case BENCH_DUAL_SERVO_SWEEP:
            if (out_preview != 0)
            {
                /* Sirali tarama: once On SG90, sonra Arka SG90 */
                if (elapsed < 400U) { out_preview->front_servo_angle_deg = SERVO_ANGLE_RIGHT_DEG; }
                else if (elapsed < 800U) { out_preview->front_servo_angle_deg = SERVO_ANGLE_LEFT_DEG; }
                else if (elapsed < 1200U) { out_preview->rear_servo_angle_deg = SERVO_ANGLE_RIGHT_DEG; }
                else if (elapsed < 1600U) { out_preview->rear_servo_angle_deg = SERVO_ANGLE_LEFT_DEG; }
            }
            if (elapsed >= 1800U)
            {
                g_stage = BENCH_DUAL_ULTRASONIC_READ;
                g_stage_tick_ms = now_ms;
            }
            break;

        case BENCH_DUAL_ULTRASONIC_READ:
            if (out_preview != 0)
            {
                float min_cm = (front_raw_cm < rear_raw_cm) ? front_raw_cm : rear_raw_cm;
                if (min_cm < PARK_LED_YELLOW_CM) { out_preview->park_led_color = PARK_LED_RED; }
                else if (min_cm <= PARK_LED_GREEN_CM) { out_preview->park_led_color = PARK_LED_YELLOW; }
                else { out_preview->park_led_color = PARK_LED_GREEN; }
            }
            if (elapsed >= 1500U)
            {
                g_stage = BENCH_MOTOR_AND_ENCODER;
                g_stage_tick_ms = now_ms;
            }
            break;

        case BENCH_MOTOR_AND_ENCODER:
            if (out_preview != 0)
            {
                int16_t pwm = (elapsed < 700U) ? (int16_t)MIN_PWM : (int16_t)(-(int16_t)MIN_PWM);
                out_preview->pwm_left = pwm;
                out_preview->pwm_right = pwm;
                out_preview->reverse_led_on = (pwm < 0);
            }
            if (elapsed >= 1400U)
            {
                g_stage = BENCH_RF_LINK_PING;
                g_stage_tick_ms = now_ms;
            }
            break;

        case BENCH_RF_LINK_PING:
        default:
            if (elapsed >= 1000U)
            {
                g_stage = BENCH_LED_BUZZER;
                g_stage_tick_ms = now_ms;
            }
            break;
    }

    return g_stage;
}
