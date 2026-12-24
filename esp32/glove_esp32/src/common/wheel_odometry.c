#include "wheel_odometry.h"
#include "config.h"

#include <math.h>

#define RAD_TO_DEG_ODOM_F 57.2957795f

static float clampf_odom(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static float update_wheel_velocity_mt(float prev_vel, int32_t d_ticks, float dist_cm,
                                      uint32_t period_us, int8_t dir_sign,
                                      float cm_per_tick, float dt_s,
                                      float *io_time_since_pulse_s)
{
    float timeout_s = (float)ENC_PULSE_TIMEOUT_US * 1.0e-6f;
    float vel = prev_vel;

    if (d_ticks >= 2 || d_ticks <= -2)
    {
        float inst_v = dist_cm / dt_s;
        *io_time_since_pulse_s = 0.0f;
        vel = (1.0f - ENC_VEL_EMA_ALPHA) * prev_vel + ENC_VEL_EMA_ALPHA * inst_v;
    }
    else if (d_ticks == 1 || d_ticks == -1)
    {
        float inst_v;
        *io_time_since_pulse_s = 0.0f;
        if (period_us > 0U)
        {
            float sign_f = (dir_sign < 0) ? -1.0f : 1.0f;
            inst_v = sign_f * ((cm_per_tick * 1.0e6f) / (float)period_us);
        }
        else
        {
            inst_v = dist_cm / dt_s;
        }
        vel = (1.0f - ENC_VEL_EMA_ALPHA) * prev_vel + ENC_VEL_EMA_ALPHA * inst_v;
    }
    else
    {
        *io_time_since_pulse_s += dt_s;
        if (*io_time_since_pulse_s >= timeout_s)
        {
            vel = 0.0f;
        }
        else if (*io_time_since_pulse_s > 0.005f)
        {
            float max_possible_v = cm_per_tick / (*io_time_since_pulse_s);
            if (fabsf(vel) > max_possible_v)
            {
                vel = (vel >= 0.0f) ? max_possible_v : -max_possible_v;
            }
        }
    }

    return vel;
}

void WheelOdometry_Init(WheelOdometry_t *odom)
{
    if (odom == 0)
    {
        return;
    }
    odom->ticks_left = 0;
    odom->ticks_right = 0;
    odom->last_pulse_us_left = 0U;
    odom->last_pulse_us_right = 0U;
    odom->last_period_us_left = 0U;
    odom->last_period_us_right = 0U;
    odom->last_dir_left = 1;
    odom->last_dir_right = 1;
    odom->has_pulse_left = false;
    odom->has_pulse_right = false;
    odom->active = false;

    odom->prev_ticks_left = 0;
    odom->prev_ticks_right = 0;
    odom->time_since_pulse_s_left = 0.0f;
    odom->time_since_pulse_s_right = 0.0f;
    odom->dist_left_cm = 0.0f;
    odom->dist_right_cm = 0.0f;
    odom->heading_deg = 0.0f;
    odom->vel_left_cms = 0.0f;
    odom->vel_right_cms = 0.0f;
    odom->vehicle_speed_cms = 0.0f;
    odom->total_distance_cm = 0.0f;
    odom->traveled_abs_cm = 0.0f;
    odom->motor_gate_enabled = false;
    odom->motor_active_left = false;
    odom->motor_active_right = false;
    odom->motor_idle_s_left = (float)ENC_IDLE_GATE_HOLD_MS * 0.001f + 1.0f;
    odom->motor_idle_s_right = (float)ENC_IDLE_GATE_HOLD_MS * 0.001f + 1.0f;
}

void WheelOdometry_ResetDistance(WheelOdometry_t *odom)
{
    if (odom == 0)
    {
        return;
    }
    odom->dist_left_cm = 0.0f;
    odom->dist_right_cm = 0.0f;
    odom->heading_deg = 0.0f;
    odom->total_distance_cm = 0.0f;
    odom->traveled_abs_cm = 0.0f;
}

void WheelOdometry_SetMotorActive(WheelOdometry_t *odom, bool left_active, bool right_active)
{
    if (odom == 0)
    {
        return;
    }
    odom->motor_gate_enabled = true;
    odom->motor_active_left = left_active;
    odom->motor_active_right = right_active;
    if (left_active)
    {
        odom->motor_idle_s_left = 0.0f;
    }
    if (right_active)
    {
        odom->motor_idle_s_right = 0.0f;
    }
}

bool WheelOdometry_IsChannelGated(const WheelOdometry_t *odom, bool is_right_wheel)
{
    float hold_s;

    if (odom == 0 || !odom->motor_gate_enabled)
    {
        return false;
    }
    hold_s = (float)ENC_IDLE_GATE_HOLD_MS * 0.001f;
    if (!is_right_wheel)
    {
        return (!odom->motor_active_left && odom->motor_idle_s_left >= hold_s);
    }
    return (!odom->motor_active_right && odom->motor_idle_s_right >= hold_s);
}

bool WheelOdometry_OnPulseISR(WheelOdometry_t *odom, bool is_right_wheel,
                              int8_t motor_dir_sign, uint32_t now_us)
{
    int8_t step;
    uint32_t dt_us;

    if (odom == 0)
    {
        return false;
    }
    if (WheelOdometry_IsChannelGated(odom, is_right_wheel))
    {
        return false;
    }

    step = (motor_dir_sign < 0) ? -1 : 1;

    if (!is_right_wheel)
    {
        if (odom->has_pulse_left)
        {
            dt_us = (uint32_t)(now_us - odom->last_pulse_us_left);
            if (dt_us < ENC_MIN_PULSE_INTERVAL_US)
            {
                return false;
            }
            odom->last_period_us_left = dt_us;
        }
        odom->last_pulse_us_left = now_us;
        odom->last_dir_left = step;
        odom->has_pulse_left = true;
        odom->ticks_left += (int32_t)step;
    }
    else
    {
        if (odom->has_pulse_right)
        {
            dt_us = (uint32_t)(now_us - odom->last_pulse_us_right);
            if (dt_us < ENC_MIN_PULSE_INTERVAL_US)
            {
                return false;
            }
            odom->last_period_us_right = dt_us;
        }
        odom->last_pulse_us_right = now_us;
        odom->last_dir_right = step;
        odom->has_pulse_right = true;
        odom->ticks_right += (int32_t)step;
    }

    odom->active = true;
    return true;
}

void WheelOdometry_Update(WheelOdometry_t *odom, float dt_s)
{
    int32_t cur_l;
    int32_t cur_r;
    uint32_t period_l;
    uint32_t period_r;
    int8_t dir_l;
    int8_t dir_r;
    int32_t d_l;
    int32_t d_r;
    float cm_per_tick;
    float dist_l_cm;
    float dist_r_cm;
    float avg_d_cm;

    if (odom == 0)
    {
        return;
    }
    if (dt_s <= 0.0f)
    {
        dt_s = 0.01f;
    }

    if (odom->motor_gate_enabled)
    {
        if (odom->motor_active_left)
        {
            odom->motor_idle_s_left = 0.0f;
        }
        else if (odom->motor_idle_s_left < 10.0f)
        {
            odom->motor_idle_s_left += dt_s;
        }

        if (odom->motor_active_right)
        {
            odom->motor_idle_s_right = 0.0f;
        }
        else if (odom->motor_idle_s_right < 10.0f)
        {
            odom->motor_idle_s_right += dt_s;
        }
    }

    /* ISR degiskenlerinin anlik goruntusunu (snapshot) al */
    cur_l = odom->ticks_left;
    cur_r = odom->ticks_right;
    period_l = odom->last_period_us_left;
    period_r = odom->last_period_us_right;
    dir_l = odom->last_dir_left;
    dir_r = odom->last_dir_right;

    d_l = cur_l - odom->prev_ticks_left;
    d_r = cur_r - odom->prev_ticks_right;
    odom->prev_ticks_left = cur_l;
    odom->prev_ticks_right = cur_r;

    cm_per_tick = WHEEL_CIRCUMFERENCE_CM / (float)ENC_SLOTS_PER_REV;
    dist_l_cm = (float)d_l * cm_per_tick;
    dist_r_cm = (float)d_r * cm_per_tick;

    odom->vel_left_cms = update_wheel_velocity_mt(
        odom->vel_left_cms, d_l, dist_l_cm, period_l, dir_l,
        cm_per_tick, dt_s, &odom->time_since_pulse_s_left);
    odom->vel_right_cms = update_wheel_velocity_mt(
        odom->vel_right_cms, d_r, dist_r_cm, period_r, dir_r,
        cm_per_tick, dt_s, &odom->time_since_pulse_s_right);
    odom->vehicle_speed_cms = 0.5f * (odom->vel_left_cms + odom->vel_right_cms);

    odom->dist_left_cm += dist_l_cm;
    odom->dist_right_cm += dist_r_cm;
    avg_d_cm = 0.5f * (dist_l_cm + dist_r_cm);
    odom->total_distance_cm += avg_d_cm;
    odom->traveled_abs_cm += fabsf(avg_d_cm);

    if (WHEEL_TRACK_WIDTH_CM > 1.0f)
    {
        odom->heading_deg += ((dist_l_cm - dist_r_cm) / WHEEL_TRACK_WIDTH_CM) * RAD_TO_DEG_ODOM_F;
    }
}

bool WheelOdometry_IsDualHealthy(const WheelOdometry_t *odom)
{
    if (odom == 0 || !odom->active)
    {
        return false;
    }
    if (!odom->has_pulse_left || !odom->has_pulse_right)
    {
        return false;
    }
    if ((odom->time_since_pulse_s_left < 0.25f && odom->time_since_pulse_s_right > 0.45f) ||
        (odom->time_since_pulse_s_right < 0.25f && odom->time_since_pulse_s_left > 0.45f))
    {
        return false;
    }
    return true;
}

float WheelOdometry_ComputeSyncTrimPI(const WheelOdometry_t *odom,
                                      float throttle_norm, float steer_norm,
                                      float rel_diff_cm)
{
    float diff_cms;
    float trim_pwm;

    if (!WheelOdometry_IsDualHealthy(odom))
    {
        return 0.0f;
    }

    /* Yalnizca belirgin duz ileri/geri suruste (donus komutu yokken) aktif olur */
    if (fabsf(throttle_norm) < 0.15f || fabsf(steer_norm) > 0.05f)
    {
        return 0.0f;
    }

    /* Sag tekerlek soldan hizli/ilerideyse (diff > 0), sola +trim / saga -trim uygulanir */
    diff_cms = odom->vel_right_cms - odom->vel_left_cms;
    trim_pwm = diff_cms * ENC_SYNC_KP + rel_diff_cm * ENC_SYNC_KI;
    return clampf_odom(trim_pwm, -ENC_SYNC_MAX_PWM_TRIM, ENC_SYNC_MAX_PWM_TRIM);
}

float WheelOdometry_ComputeSyncTrim(const WheelOdometry_t *odom,
                                    float throttle_norm, float steer_norm)
{
    return WheelOdometry_ComputeSyncTrimPI(odom, throttle_norm, steer_norm, 0.0f);
}
