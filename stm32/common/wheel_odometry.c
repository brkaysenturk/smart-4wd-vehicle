#include "wheel_odometry.h"
#include "config.h"

#include <math.h>

static float clampf_odom(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

void WheelOdometry_Init(WheelOdometry_t *odom)
{
    if (odom == 0)
    {
        return;
    }
    odom->ticks_left = 0;
    odom->ticks_right = 0;
    odom->prev_ticks_left = 0;
    odom->prev_ticks_right = 0;
    odom->last_pulse_us_left = 0U;
    odom->last_pulse_us_right = 0U;
    odom->vel_left_cms = 0.0f;
    odom->vel_right_cms = 0.0f;
    odom->vehicle_speed_cms = 0.0f;
    odom->total_distance_cm = 0.0f;
    odom->traveled_abs_cm = 0.0f;
    odom->active = false;
}

void WheelOdometry_ResetDistance(WheelOdometry_t *odom)
{
    if (odom == 0)
    {
        return;
    }
    odom->total_distance_cm = 0.0f;
    odom->traveled_abs_cm = 0.0f;
}

bool WheelOdometry_OnPulseISR(WheelOdometry_t *odom, bool is_right_wheel,
                              int8_t motor_dir_sign, uint32_t now_us)
{
    int32_t step;
    uint32_t dt_us;

    if (odom == 0)
    {
        return false;
    }

    step = (motor_dir_sign < 0) ? -1 : 1;

    if (!is_right_wheel)
    {
        if (odom->last_pulse_us_left != 0U)
        {
            dt_us = (uint32_t)(now_us - odom->last_pulse_us_left);
            if (dt_us < ENC_MIN_PULSE_INTERVAL_US)
            {
                return false;
            }
        }
        odom->last_pulse_us_left = now_us;
        odom->ticks_left += step;
    }
    else
    {
        if (odom->last_pulse_us_right != 0U)
        {
            dt_us = (uint32_t)(now_us - odom->last_pulse_us_right);
            if (dt_us < ENC_MIN_PULSE_INTERVAL_US)
            {
                return false;
            }
        }
        odom->last_pulse_us_right = now_us;
        odom->ticks_right += step;
    }

    odom->active = true;
    return true;
}

void WheelOdometry_Update(WheelOdometry_t *odom, float dt_s)
{
    int32_t cur_l;
    int32_t cur_r;
    int32_t d_l;
    int32_t d_r;
    float cm_per_tick;
    float dist_l_cm;
    float dist_r_cm;
    float inst_v_l;
    float inst_v_r;
    float avg_d_cm;

    if (odom == 0)
    {
        return;
    }
    if (dt_s <= 0.0f)
    {
        dt_s = 0.01f;
    }

    cur_l = odom->ticks_left;
    cur_r = odom->ticks_right;
    d_l = cur_l - odom->prev_ticks_left;
    d_r = cur_r - odom->prev_ticks_right;
    odom->prev_ticks_left = cur_l;
    odom->prev_ticks_right = cur_r;

    cm_per_tick = WHEEL_CIRCUMFERENCE_CM / (float)ENC_SLOTS_PER_REV;
    dist_l_cm = (float)d_l * cm_per_tick;
    dist_r_cm = (float)d_r * cm_per_tick;

    inst_v_l = dist_l_cm / dt_s;
    inst_v_r = dist_r_cm / dt_s;

    odom->vel_left_cms = (1.0f - ENC_VEL_EMA_ALPHA) * odom->vel_left_cms
                         + ENC_VEL_EMA_ALPHA * inst_v_l;
    odom->vel_right_cms = (1.0f - ENC_VEL_EMA_ALPHA) * odom->vel_right_cms
                          + ENC_VEL_EMA_ALPHA * inst_v_r;
    odom->vehicle_speed_cms = 0.5f * (odom->vel_left_cms + odom->vel_right_cms);

    avg_d_cm = 0.5f * (dist_l_cm + dist_r_cm);
    odom->total_distance_cm += avg_d_cm;
    odom->traveled_abs_cm += fabsf(avg_d_cm);
}

float WheelOdometry_ComputeSyncTrim(const WheelOdometry_t *odom,
                                    float throttle_norm, float steer_norm)
{
    float diff_cms;
    float trim_pwm;

    if (odom == 0 || !odom->active)
    {
        return 0.0f;
    }

    /* Yalnizca belirgin duz ileri/geri suruste (donus komutu yokken) aktif olur */
    if (fabsf(throttle_norm) < 0.15f || fabsf(steer_norm) > 0.05f)
    {
        return 0.0f;
    }

    /* Sag tekerlek soldan hizliysa (diff > 0), sola +trim / saga -trim uygulanir */
    diff_cms = odom->vel_right_cms - odom->vel_left_cms;
    trim_pwm = diff_cms * ENC_SYNC_KP;
    return clampf_odom(trim_pwm, -ENC_SYNC_MAX_PWM_TRIM, ENC_SYNC_MAX_PWM_TRIM);
}
