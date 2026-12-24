#include "drive_control.h"
#include "config.h"

#include <math.h>
#include <string.h>

static float clampf_local(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

static void mix_differential_desat(float throttle_norm, float steer_eff,
                                   float *out_l, float *out_r)
{
    float raw_l = throttle_norm + steer_eff;
    float raw_r = throttle_norm - steer_eff;
    float max_mag = fmaxf(fabsf(raw_l), fabsf(raw_r));
    if (max_mag > 1.0f)
    {
        raw_l /= max_mag;
        raw_r /= max_mag;
    }
    *out_l = raw_l;
    *out_r = raw_r;
}

float DriveControl_ApplyDeadzoneAndExpo(float angle_deg, float deadzone_deg,
                                        float max_deg, float expo)
{
    float abs_angle = fabsf(angle_deg);
    float sign = (angle_deg >= 0.0f) ? 1.0f : -1.0f;
    float span;
    float x;
    float shaped;

    if (abs_angle <= deadzone_deg)
    {
        return 0.0f;
    }

    span = max_deg - deadzone_deg;
    if (span < 1.0f)
    {
        span = 1.0f;
    }

    x = (abs_angle - deadzone_deg) / span;
    x = clampf_local(x, 0.0f, 1.0f);
    expo = clampf_local(expo, 0.0f, 1.0f);

    shaped = (1.0f - expo) * x + expo * (x * x * x);
    return sign * shaped;
}

float DriveControl_MapNormToPwm(float norm_cmd, uint16_t min_pwm, uint16_t max_pwm)
{
    float abs_cmd;
    float sign;
    float mag;

    norm_cmd = clampf_local(norm_cmd, -1.0f, 1.0f);
    abs_cmd = fabsf(norm_cmd);
    if (abs_cmd < 0.01f)
    {
        return 0.0f;
    }

    sign = (norm_cmd >= 0.0f) ? 1.0f : -1.0f;
    if (abs_cmd < 0.08f)
    {
        /* Sifir gecisinde +/- 320 PWM sicramasini onleyen yumusak gecis bolgesi */
        mag = ((abs_cmd - 0.01f) / 0.07f) * (float)min_pwm;
    }
    else
    {
        mag = (float)min_pwm + ((abs_cmd - 0.08f) / 0.92f) * (float)(max_pwm - min_pwm);
    }
    return sign * mag;
}

float DriveControl_SlewLimit(float current_val, float target_val,
                             float max_rate_per_sec, float dt_s)
{
    float max_step;
    float delta;

    if (dt_s <= 0.0f)
    {
        dt_s = 0.01f;
    }

    max_step = max_rate_per_sec * dt_s;
    delta = target_val - current_val;
    if (delta > max_step)
    {
        return current_val + max_step;
    }
    if (delta < -max_step)
    {
        return current_val - max_step;
    }
    return target_val;
}

float DriveControl_ComputeAdasThrottleScaleHyst(float dist_cm, float approach_speed_cms,
                                                bool prev_blocked,
                                                bool *out_adas_active,
                                                bool *out_dir_blocked)
{
    float block_thresh = prev_blocked
                             ? (ADAS_CRITICAL_DIST_CM + ADAS_HYSTERESIS_CM)
                             : ADAS_CRITICAL_DIST_CM;
    float v_pos;
    float eff_dist;
    float span_cm;
    float brake_demand;
    float scale;

    if (dist_cm <= block_thresh)
    {
        if (out_adas_active != 0) { *out_adas_active = true; }
        if (out_dir_blocked != 0) { *out_dir_blocked = true; }
        return 0.0f;
    }

    if (out_dir_blocked != 0)
    {
        *out_dir_blocked = false;
    }

    v_pos = (approach_speed_cms > 0.0f) ? approach_speed_cms : 0.0f;
    eff_dist = dist_cm - 0.5f * ADAS_KD * v_pos;

    if (eff_dist >= ADAS_ENGAGE_DIST_CM)
    {
        if (out_adas_active != 0) { *out_adas_active = false; }
        return 1.0f;
    }

    span_cm = ADAS_ENGAGE_DIST_CM - ADAS_REF_DIST_CM;
    if (span_cm < 1.0f)
    {
        span_cm = 1.0f;
    }

    brake_demand = clampf_local(
        ADAS_KP * ((ADAS_ENGAGE_DIST_CM - eff_dist) / span_cm), 0.0f, 1.0f);
    scale = clampf_local(1.0f - brake_demand, 0.0f, 1.0f);

    if (out_adas_active != 0)
    {
        *out_adas_active = (brake_demand > 0.05f);
    }
    return scale;
}

float DriveControl_ComputeAdasThrottleScale(float dist_cm, float approach_speed_cms,
                                            bool *out_adas_active,
                                            bool *out_dir_blocked)
{
    return DriveControl_ComputeAdasThrottleScaleHyst(
        dist_cm, approach_speed_cms, false, out_adas_active, out_dir_blocked);
}

void GloveButtonManager_Init(GloveButtonManager_t *mgr)
{
    uint8_t i;
    if (mgr == 0)
    {
        return;
    }
    for (i = 0U; i < 3U; ++i)
    {
        mgr->raw_state[i] = false;
        mgr->stable_state[i] = false;
        mgr->last_change_ms[i] = 0U;
    }
    mgr->current_mode = MODE_1_CRUISE;
    mgr->cruise_speed_pct = 0U;
    mgr->joystick_max_speed_pct = JOYSTICK_MAX_CAP_PCT;
    mgr->auto_speed_pct = AUTO_SPEED_MID_PCT;
    mgr->auto_running = false;
    mgr->park_left = false;
    mgr->park_running = false;
}

uint8_t GloveButtonManager_GetActiveSpeedPct(const GloveButtonManager_t *mgr)
{
    if (mgr == 0)
    {
        return 0U;
    }
    if (mgr->current_mode == MODE_1_CRUISE)
    {
        return mgr->cruise_speed_pct;
    }
    if (mgr->current_mode == MODE_2_JOYSTICK)
    {
        return mgr->joystick_max_speed_pct;
    }
    if (mgr->current_mode == MODE_3_AUTONOMOUS)
    {
        return mgr->auto_speed_pct;
    }
    return 0U;
}

uint8_t GloveButtonManager_GetPacketFlags(const GloveButtonManager_t *mgr)
{
    uint8_t flags = ESPNOW_FLAG_CALIBRATED;
    if (mgr == 0)
    {
        return flags;
    }
    if (mgr->auto_running)
    {
        flags |= ESPNOW_FLAG_AUTO_RUNNING;
    }
    if (mgr->park_left)
    {
        flags |= ESPNOW_FLAG_PARK_LEFT;
    }
    if (mgr->park_running)
    {
        flags |= ESPNOW_FLAG_PARK_RUNNING;
    }
    return flags;
}

void GloveButtonManager_Update(GloveButtonManager_t *mgr, uint32_t now_ms,
                               bool btn_mode_pressed,
                               bool btn_speed_up_pressed,
                               bool btn_speed_down_pressed)
{
    bool inputs[3];
    uint8_t i;

    if (mgr == 0)
    {
        return;
    }

    inputs[0] = btn_mode_pressed;
    inputs[1] = btn_speed_up_pressed;
    inputs[2] = btn_speed_down_pressed;

    for (i = 0U; i < 3U; ++i)
    {
        if (inputs[i] != mgr->raw_state[i])
        {
            mgr->raw_state[i] = inputs[i];
            mgr->last_change_ms[i] = now_ms;
        }
        else if ((uint32_t)(now_ms - mgr->last_change_ms[i]) >= BTN_DEBOUNCE_MS)
        {
            bool prev_stable = mgr->stable_state[i];
            mgr->stable_state[i] = mgr->raw_state[i];

            if (!prev_stable && mgr->stable_state[i])
            {
                if (i == 0U)
                {
                    uint8_t next_mode = (uint8_t)mgr->current_mode + 1U;
                    if (next_mode > (uint8_t)MODE_4_PARALLEL_PARK)
                    {
                        next_mode = (uint8_t)MODE_1_CRUISE;
                    }
                    mgr->current_mode = (DriveMode_t)next_mode;
                    mgr->auto_running = false;
                    mgr->park_running = false;
                    if (mgr->current_mode == MODE_1_CRUISE)
                    {
                        mgr->cruise_speed_pct = 0U;
                    }
                }
                else if (i == 1U)
                {
                    if (mgr->current_mode == MODE_1_CRUISE)
                    {
                        uint16_t next_spd = (uint16_t)mgr->cruise_speed_pct + CRUISE_SPEED_STEP_PCT;
                        if (next_spd > CRUISE_MAX_SPEED_PCT)
                        {
                            next_spd = CRUISE_MAX_SPEED_PCT;
                        }
                        mgr->cruise_speed_pct = (uint8_t)next_spd;
                    }
                    else if (mgr->current_mode == MODE_2_JOYSTICK)
                    {
                        uint16_t next_cap = (uint16_t)mgr->joystick_max_speed_pct
                                            + JOYSTICK_CAP_STEP_PCT;
                        if (next_cap > JOYSTICK_MAX_CAP_PCT)
                        {
                            next_cap = JOYSTICK_MAX_CAP_PCT;
                        }
                        mgr->joystick_max_speed_pct = (uint8_t)next_cap;
                    }
                    else if (mgr->current_mode == MODE_3_AUTONOMOUS)
                    {
                        mgr->auto_running = !mgr->auto_running;
                    }
                    else if (mgr->current_mode == MODE_4_PARALLEL_PARK)
                    {
                        if (!mgr->park_running)
                        {
                            mgr->park_left = !mgr->park_left;
                        }
                    }
                }
                else if (i == 2U)
                {
                    if (mgr->current_mode == MODE_1_CRUISE)
                    {
                        if (mgr->cruise_speed_pct >= CRUISE_SPEED_STEP_PCT)
                        {
                            mgr->cruise_speed_pct -= CRUISE_SPEED_STEP_PCT;
                        }
                        else
                        {
                            mgr->cruise_speed_pct = 0U;
                        }
                    }
                    else if (mgr->current_mode == MODE_2_JOYSTICK)
                    {
                        if (mgr->joystick_max_speed_pct
                            >= (uint8_t)(JOYSTICK_MIN_CAP_PCT + JOYSTICK_CAP_STEP_PCT))
                        {
                            mgr->joystick_max_speed_pct -= JOYSTICK_CAP_STEP_PCT;
                        }
                        else
                        {
                            mgr->joystick_max_speed_pct = JOYSTICK_MIN_CAP_PCT;
                        }
                    }
                    else if (mgr->current_mode == MODE_3_AUTONOMOUS)
                    {
                        if (mgr->auto_speed_pct == AUTO_SPEED_MID_PCT)
                        {
                            mgr->auto_speed_pct = AUTO_SPEED_HIGH_PCT;
                        }
                        else if (mgr->auto_speed_pct == AUTO_SPEED_HIGH_PCT)
                        {
                            mgr->auto_speed_pct = AUTO_SPEED_LOW_PCT;
                        }
                        else
                        {
                            mgr->auto_speed_pct = AUTO_SPEED_MID_PCT;
                        }
                    }
                    else if (mgr->current_mode == MODE_4_PARALLEL_PARK)
                    {
                        mgr->park_running = !mgr->park_running;
                    }
                }
            }
        }
    }
}

static void reset_mode3_state(VehicleFSM_t *fsm, uint32_t now_ms)
{
    fsm->auto_state = AUTO_DRIVE_FORWARD;
    fsm->auto_state_start_ms = now_ms;
    fsm->auto_dist_right_cm = 0.0f;
    fsm->auto_dist_left_cm = 0.0f;
    fsm->auto_turn_start_heading_deg = 0.0f;
    fsm->auto_turn_right = true;
    fsm->auto_turn_180 = false;
}

static void reset_mode4_state(VehicleFSM_t *fsm, uint32_t now_ms)
{
    fsm->park_state = PARK_TURN_SENSOR_SIDE;
    fsm->park_state_start_ms = now_ms;
    fsm->park_gap_start_ms = now_ms;
    fsm->park_gap_start_dist_cm = 0.0f;
    fsm->park_turn_start_heading_deg = 0.0f;
    fsm->park_gap_timing = false;
    fsm->park_saw_first_wall = false;
    fsm->park_rear_needs_settle = false;
    fsm->park_left_side = false;
}

void VehicleFSM_Init(VehicleFSM_t *fsm, uint32_t now_ms)
{
    if (fsm == 0)
    {
        return;
    }
    memset(&fsm->last_pkt, 0, sizeof(fsm->last_pkt));
    fsm->sys_state = SYS_BOOT_SELFTEST;
    fsm->active_mode = MODE_1_CRUISE;
    fsm->boot_start_ms = now_ms;
    fsm->last_rx_ms = 0U;
    fsm->last_rx_seq = 0U;
    fsm->rx_packet_count = 0U;
    fsm->rx_dropped_packets = 0U;
    fsm->has_ever_connected = false;
    fsm->rx_seen_first_packet = false;
    fsm->armed = false;
    fsm->current_pwm_left = 0.0f;
    fsm->current_pwm_right = 0.0f;
    fsm->prev_target_speed_norm = 0.0f;
    fsm->brake_hold_until_ms = 0U;
    fsm->front_adas_latched_block = false;
    fsm->rear_adas_latched_block = false;
    fsm->straight_sync_active = false;
    fsm->straight_ref_diff_cm = 0.0f;
    fsm->last_beep_toggle_ms = now_ms;
    fsm->buzzer_phase = false;
    reset_mode3_state(fsm, now_ms);
    reset_mode4_state(fsm, now_ms);
}

void VehicleFSM_OnEspNowPacket(VehicleFSM_t *fsm, const EspNowControlPacket_t *pkt, uint32_t now_ms)
{
    DriveMode_t incoming_mode;

    if (fsm == 0 || pkt == 0)
    {
        return;
    }
    if (!EspNowProtocol_Validate(pkt))
    {
        return;
    }
    if ((pkt->flags & ESPNOW_FLAG_CALIBRATED) == 0U)
    {
        return;
    }

    if (fsm->rx_seen_first_packet)
    {
        uint16_t delta = (uint16_t)(pkt->seq_num - fsm->last_rx_seq);
        if (delta > 1U && delta < 1000U)
        {
            fsm->rx_dropped_packets += (uint32_t)(delta - 1U);
        }
    }

    fsm->last_pkt = *pkt;
    fsm->last_rx_ms = now_ms;
    fsm->last_rx_seq = pkt->seq_num;
    fsm->rx_packet_count += 1U;
    fsm->rx_seen_first_packet = true;

    incoming_mode = (DriveMode_t)pkt->mode;

    if (!fsm->has_ever_connected)
    {
        fsm->has_ever_connected = true;
        fsm->active_mode = incoming_mode;
        reset_mode3_state(fsm, now_ms);
        reset_mode4_state(fsm, now_ms);
    }
    else if (incoming_mode != fsm->active_mode)
    {
        fsm->active_mode = incoming_mode;
        fsm->front_adas_latched_block = false;
        fsm->rear_adas_latched_block = false;
        fsm->straight_sync_active = false;
        if (incoming_mode == MODE_3_AUTONOMOUS)
        {
            reset_mode3_state(fsm, now_ms);
        }
        else if (incoming_mode == MODE_4_PARALLEL_PARK)
        {
            reset_mode4_state(fsm, now_ms);
        }
    }

    if (fsm->sys_state == SYS_WAIT_SIGNAL || fsm->sys_state == SYS_FAILSAFE)
    {
        fsm->sys_state = SYS_RUNNING;
    }
}

static bool is_packet_neutral_for_arming(const EspNowControlPacket_t *pkt)
{
    float pitch_deg = (float)pkt->pitch_deg_x10 * 0.1f;
    float roll_deg = (float)pkt->roll_deg_x10 * 0.1f;
    bool imu_neutral = (fabsf(pitch_deg) <= DEADZONE_PITCH_DEG) &&
                       (fabsf(roll_deg) <= DEADZONE_ROLL_DEG);

    if (pkt->mode == (uint8_t)MODE_1_CRUISE)
    {
        return (pkt->cruise_speed_pct == 0U);
    }
    if (pkt->mode == (uint8_t)MODE_2_JOYSTICK)
    {
        return imu_neutral;
    }
    if (pkt->mode == (uint8_t)MODE_3_AUTONOMOUS)
    {
        return imu_neutral && ((pkt->flags & ESPNOW_FLAG_AUTO_RUNNING) == 0U);
    }
    if (pkt->mode == (uint8_t)MODE_4_PARALLEL_PARK)
    {
        return imu_neutral && ((pkt->flags & ESPNOW_FLAG_PARK_RUNNING) == 0U);
    }
    return imu_neutral && (pkt->cruise_speed_pct == 0U);
}

static ParkLedColor_t compute_park_led_color(float dist_cm)
{
    if (dist_cm > PARK_LED_GREEN_CM)
    {
        return PARK_LED_GREEN;
    }
    if (dist_cm >= PARK_LED_YELLOW_CM)
    {
        return PARK_LED_YELLOW;
    }
    return PARK_LED_RED;
}

static bool update_periodic_buzzer(VehicleFSM_t *fsm, uint32_t now_ms, uint32_t half_period_ms,
                                   bool active)
{
    if (!active)
    {
        fsm->buzzer_phase = false;
        fsm->last_beep_toggle_ms = now_ms;
        return false;
    }
    if (half_period_ms < 40U)
    {
        half_period_ms = 40U;
    }
    if ((uint32_t)(now_ms - fsm->last_beep_toggle_ms) >= half_period_ms)
    {
        fsm->buzzer_phase = !fsm->buzzer_phase;
        fsm->last_beep_toggle_ms = now_ms;
    }
    return fsm->buzzer_phase;
}

static uint32_t compute_park_beep_half_ms(float dist_cm)
{
    float ratio = (dist_cm - ADAS_CRITICAL_DIST_CM)
                  / (PARK_LED_GREEN_CM - ADAS_CRITICAL_DIST_CM);
    ratio = clampf_local(ratio, 0.0f, 1.0f);
    return (uint32_t)(PARK_BEEP_MIN_MS
                      + ratio * (float)(PARK_BEEP_MAX_MS - PARK_BEEP_MIN_MS)) / 2U;
}

void VehicleFSM_Update(VehicleFSM_t *fsm, uint32_t now_ms, float dt_s,
                       float front_dist_cm, float front_approach_cms,
                       float rear_dist_cm, float rear_approach_cms,
                       const WheelOdometry_t *odom,
                       bool sensors_ok, VehicleCommandOutput_t *out_cmd)
{
    float target_norm_l = 0.0f;
    float target_norm_r = 0.0f;
    float target_pwm_l = 0.0f;
    float target_pwm_r = 0.0f;
    float throttle_norm = 0.0f;
    float steer_norm = 0.0f;
    bool adas_front_active = false;
    bool adas_rear_active = false;
    bool adas_fwd_blocked = false;
    bool adas_rev_blocked = false;
    bool is_reversing = false;
    bool is_braking = false;
    bool emergency_brake = false;
    uint8_t front_servo_deg = SERVO_ANGLE_CENTER_DEG;
    uint8_t rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
    uint8_t target_speed_pct = 0U;
    ParkLedColor_t park_led = PARK_LED_OFF;
    bool brake_led = false;
    bool reverse_led = false;
    bool buzzer = false;
    float odom_speed_cms = (odom != 0) ? odom->vehicle_speed_cms : 0.0f;
    float odom_abs_cm = (odom != 0) ? odom->traveled_abs_cm : 0.0f;
    float odom_heading_deg = (odom != 0) ? odom->heading_deg : 0.0f;
    bool odom_active = (odom != 0 && odom->active);
    bool odom_dual_healthy = WheelOdometry_IsDualHealthy(odom);

    if (fsm == 0 || out_cmd == 0)
    {
        return;
    }
    memset(out_cmd, 0, sizeof(*out_cmd));

    (void)sensors_ok;

    /* 1. BOOT SELF-TEST SEKANS YONETIMI (SIRALI YUMUSAK CIFT SERVO -> AKIM KORUMASI) */
    if (fsm->sys_state == SYS_BOOT_SELFTEST)
    {
        uint32_t elapsed = now_ms - fsm->boot_start_ms;
        uint32_t step = elapsed / SELFTEST_STEP_MS;

        if (step == 0U)
        {
            front_servo_deg = SERVO_ANGLE_RIGHT_DEG;
            park_led = PARK_LED_GREEN;
        }
        else if (step == 1U || step == 2U)
        {
            /* 10 -> 170 derece yumusak gecis 2 adim (~2.1 sn) surer */
            front_servo_deg = SERVO_ANGLE_LEFT_DEG;
            park_led = PARK_LED_YELLOW;
        }
        else if (step == 3U)
        {
            front_servo_deg = SERVO_ANGLE_CENTER_DEG;
            park_led = PARK_LED_RED;
        }
        else if (step == 4U)
        {
            rear_servo_deg = SERVO_ANGLE_RIGHT_DEG;
            brake_led = true;
        }
        else if (step == 5U || step == 6U)
        {
            /* 10 -> 170 derece yumusak gecis 2 adim (~2.1 sn) surer */
            rear_servo_deg = SERVO_ANGLE_LEFT_DEG;
            reverse_led = true;
        }
        else if (step == 7U)
        {
            rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
            buzzer = (elapsed < (7U * SELFTEST_STEP_MS + 200U));
        }
        else
        {
            fsm->sys_state = fsm->rx_seen_first_packet ? SYS_RUNNING : SYS_WAIT_SIGNAL;
        }

        out_cmd->sys_state = fsm->sys_state;
        out_cmd->active_mode = fsm->active_mode;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->front_servo_angle_deg = front_servo_deg;
        out_cmd->rear_servo_angle_deg = rear_servo_deg;
        out_cmd->park_led_color = park_led;
        out_cmd->brake_led_on = brake_led;
        out_cmd->reverse_led_on = reverse_led;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->adas_reverse_blocked = false;
        out_cmd->emergency_brake = false;
        out_cmd->armed = fsm->armed;
        out_cmd->speed_display_pct = 0;
        out_cmd->actual_speed_cms = odom_speed_cms;
        return;
    }

    /* 2. BAGLANTI BEKLEME VE 500 MS FAILSAFE DENETIMI */
    if (!fsm->rx_seen_first_packet)
    {
        fsm->sys_state = SYS_WAIT_SIGNAL;
    }
    else if ((uint32_t)(now_ms - fsm->last_rx_ms) > FAILSAFE_TIMEOUT_MS)
    {
        fsm->sys_state = SYS_FAILSAFE;
        fsm->armed = false;
        fsm->straight_sync_active = false;
    }
    else
    {
        fsm->sys_state = SYS_RUNNING;
    }

    if (fsm->sys_state == SYS_WAIT_SIGNAL)
    {
        fsm->current_pwm_left = 0.0f;
        fsm->current_pwm_right = 0.0f;
        fsm->armed = false;
        out_cmd->sys_state = SYS_WAIT_SIGNAL;
        out_cmd->active_mode = MODE_1_CRUISE;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->front_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->rear_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->park_led_color = PARK_LED_OFF;
        out_cmd->brake_led_on = true;
        out_cmd->reverse_led_on = false;
        out_cmd->buzzer_on = false;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->adas_reverse_blocked = false;
        out_cmd->emergency_brake = true;
        out_cmd->armed = false;
        out_cmd->speed_display_pct = 0;
        out_cmd->actual_speed_cms = odom_speed_cms;
        return;
    }

    if (fsm->sys_state == SYS_FAILSAFE)
    {
        fsm->current_pwm_left = 0.0f;
        fsm->current_pwm_right = 0.0f;
        buzzer = update_periodic_buzzer(fsm, now_ms, FAILSAFE_BEEP_PERIOD_MS / 2U, true);

        out_cmd->sys_state = SYS_FAILSAFE;
        out_cmd->active_mode = fsm->active_mode;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->front_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->rear_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->park_led_color = PARK_LED_RED;
        out_cmd->brake_led_on = true;
        out_cmd->reverse_led_on = false;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->adas_reverse_blocked = false;
        out_cmd->emergency_brake = true;
        out_cmd->armed = false;
        out_cmd->speed_display_pct = 0;
        out_cmd->actual_speed_cms = odom_speed_cms;
        return;
    }

    /* 2b. GUVENLI RE-ARMING: FAILSAFE/ACILIS SONRASI NOTR/SIFIR HIZ ONAYI */
    if (!fsm->armed)
    {
        if (is_packet_neutral_for_arming(&fsm->last_pkt))
        {
            fsm->armed = true;
        }
        else
        {
            fsm->current_pwm_left = 0.0f;
            fsm->current_pwm_right = 0.0f;
            out_cmd->sys_state = SYS_RUNNING;
            out_cmd->active_mode = fsm->active_mode;
            out_cmd->pwm_left = 0;
            out_cmd->pwm_right = 0;
            out_cmd->front_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
            out_cmd->rear_servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
            out_cmd->park_led_color = PARK_LED_YELLOW;
            out_cmd->brake_led_on = true;
            out_cmd->reverse_led_on = false;
            out_cmd->buzzer_on = false;
            out_cmd->adas_active = false;
            out_cmd->adas_forward_blocked = false;
            out_cmd->adas_reverse_blocked = false;
            out_cmd->emergency_brake = true;
            out_cmd->armed = false;
            out_cmd->speed_display_pct = 0;
            out_cmd->actual_speed_cms = odom_speed_cms;
            return;
        }
    }

    /* 3. CALISMA MODLARI (MOD 1..4) */
    if (fsm->active_mode == MODE_1_CRUISE)
    {
        float roll_deg = (float)fsm->last_pkt.roll_deg_x10 * 0.1f;
        float base_speed = (float)fsm->last_pkt.cruise_speed_pct / 100.0f;
        float adas_scale = DriveControl_ComputeAdasThrottleScaleHyst(
            front_dist_cm, front_approach_cms, fsm->front_adas_latched_block,
            &adas_front_active, &adas_fwd_blocked);
        target_speed_pct = (fsm->last_pkt.cruise_speed_pct <= CRUISE_MAX_SPEED_PCT)
                               ? fsm->last_pkt.cruise_speed_pct
                               : CRUISE_MAX_SPEED_PCT;
        fsm->front_adas_latched_block = adas_fwd_blocked;
        fsm->rear_adas_latched_block = false;

        front_servo_deg = SERVO_ANGLE_CENTER_DEG;
        rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
        if (fsm->last_pkt.cruise_speed_pct == 0U)
        {
            /* %0 hiz seciliyken arac tam durusta kalir, yerinde donmez */
            steer_norm = 0.0f;
            throttle_norm = 0.0f;
            is_braking = true;
        }
        else
        {
            steer_norm = DriveControl_ApplyDeadzoneAndExpo(roll_deg, DEADZONE_ROLL_DEG,
                                                           MAX_TILT_DEG, EXPO_FACTOR);
            throttle_norm = adas_fwd_blocked ? 0.0f : (base_speed * adas_scale);
        }

        mix_differential_desat(throttle_norm, steer_norm * 0.70f, &target_norm_l, &target_norm_r);
    }
    else if (fsm->active_mode == MODE_2_JOYSTICK)
    {
        float pitch_deg = (float)fsm->last_pkt.pitch_deg_x10 * 0.1f;
        float roll_deg = (float)fsm->last_pkt.roll_deg_x10 * 0.1f;
        float cap_scale = 1.0f;
        float raw_throttle;
        float front_scale;
        float rear_scale;

        if (fsm->last_pkt.cruise_speed_pct >= JOYSTICK_MIN_CAP_PCT &&
            fsm->last_pkt.cruise_speed_pct <= JOYSTICK_MAX_CAP_PCT)
        {
            cap_scale = (float)fsm->last_pkt.cruise_speed_pct / 100.0f;
            target_speed_pct = fsm->last_pkt.cruise_speed_pct;
        }
        else
        {
            target_speed_pct = JOYSTICK_MAX_CAP_PCT;
        }

        raw_throttle = DriveControl_ApplyDeadzoneAndExpo(
            pitch_deg, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) * cap_scale;
        steer_norm = DriveControl_ApplyDeadzoneAndExpo(
            roll_deg, DEADZONE_ROLL_DEG, MAX_TILT_DEG, EXPO_FACTOR) * cap_scale;
        front_servo_deg = SERVO_ANGLE_CENTER_DEG;
        rear_servo_deg = SERVO_ANGLE_CENTER_DEG;

        front_scale = DriveControl_ComputeAdasThrottleScaleHyst(
            front_dist_cm, front_approach_cms, fsm->front_adas_latched_block,
            &adas_front_active, &adas_fwd_blocked);
        rear_scale = DriveControl_ComputeAdasThrottleScaleHyst(
            rear_dist_cm, rear_approach_cms, fsm->rear_adas_latched_block,
            &adas_rear_active, &adas_rev_blocked);
        fsm->front_adas_latched_block = adas_fwd_blocked;
        fsm->rear_adas_latched_block = adas_rev_blocked;

        if (raw_throttle > 0.0f)
        {
            throttle_norm = adas_fwd_blocked ? 0.0f : (raw_throttle * front_scale);
        }
        else if (raw_throttle < 0.0f)
        {
            throttle_norm = adas_rev_blocked ? 0.0f : (raw_throttle * rear_scale);
        }
        else
        {
            throttle_norm = 0.0f;
        }

        mix_differential_desat(throttle_norm, steer_norm * 0.85f, &target_norm_l, &target_norm_r);
    }
    else if (fsm->active_mode == MODE_3_AUTONOMOUS)
    {
        bool auto_run = (fsm->last_pkt.flags & ESPNOW_FLAG_AUTO_RUNNING) != 0U;
        uint32_t elapsed = now_ms - fsm->auto_state_start_ms;
        float auto_spd = (float)AUTO_CRUISE_SPEED_PCT / 100.0f;
        float turn_spd = (float)AUTO_TURN_SPEED_PCT / 100.0f;

        if (fsm->last_pkt.cruise_speed_pct >= AUTO_SPEED_LOW_PCT &&
            fsm->last_pkt.cruise_speed_pct <= 100U)
        {
            auto_spd = (float)fsm->last_pkt.cruise_speed_pct / 100.0f;
            target_speed_pct = fsm->last_pkt.cruise_speed_pct;
        }
        else
        {
            target_speed_pct = AUTO_CRUISE_SPEED_PCT;
        }

        rear_servo_deg = SERVO_ANGLE_CENTER_DEG;

        if (!auto_run)
        {
            front_servo_deg = SERVO_ANGLE_CENTER_DEG;
            is_braking = true;
            throttle_norm = 0.0f;
            target_norm_l = 0.0f;
            target_norm_r = 0.0f;
            reset_mode3_state(fsm, now_ms);
            out_cmd->auto_paused = true;
        }
        else switch (fsm->auto_state)
        {
            case AUTO_DRIVE_FORWARD:
            {
                float auto_scale = DriveControl_ComputeAdasThrottleScaleHyst(
                    front_dist_cm, front_approach_cms, fsm->front_adas_latched_block,
                    &adas_front_active, &adas_fwd_blocked);
                fsm->front_adas_latched_block = adas_fwd_blocked;
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (front_dist_cm <= AUTO_OBSTACLE_STOP_CM || adas_fwd_blocked)
                {
                    fsm->auto_state = AUTO_BRAKE_WAIT;
                    fsm->auto_state_start_ms = now_ms;
                    throttle_norm = 0.0f;
                    is_braking = true;
                }
                else
                {
                    throttle_norm = auto_spd * auto_scale;
                    target_norm_l = throttle_norm;
                    target_norm_r = throttle_norm;
                }
                break;
            }

            case AUTO_BRAKE_WAIT:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                is_braking = true;
                if (elapsed >= AUTO_BRAKE_WAIT_MS)
                {
                    fsm->auto_state = AUTO_LOOK_RIGHT;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_LOOK_RIGHT:
                front_servo_deg = SERVO_ANGLE_RIGHT_DEG;
                is_braking = true;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->auto_dist_right_cm = front_dist_cm;
                    fsm->auto_state = AUTO_LOOK_LEFT;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_LOOK_LEFT:
                front_servo_deg = SERVO_ANGLE_LEFT_DEG;
                is_braking = true;
                if (elapsed >= AUTO_SERVO_SWEEP180_MS)
                {
                    fsm->auto_dist_left_cm = front_dist_cm;
                    if (fsm->auto_dist_right_cm < AUTO_OBSTACLE_STOP_CM &&
                        fsm->auto_dist_left_cm < AUTO_OBSTACLE_STOP_CM)
                    {
                        fsm->auto_turn_180 = true;
                        fsm->auto_state = AUTO_REVERSE_ESCAPE;
                    }
                    else
                    {
                        fsm->auto_turn_180 = false;
                        fsm->auto_turn_right = (fsm->auto_dist_right_cm >= fsm->auto_dist_left_cm);
                        fsm->auto_turn_start_heading_deg = odom_heading_deg;
                        fsm->auto_state = AUTO_DECIDE_AND_TURN;
                    }
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_REVERSE_ESCAPE:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (rear_dist_cm <= ADAS_CRITICAL_DIST_CM)
                {
                    adas_rev_blocked = true;
                    is_braking = true;
                    fsm->auto_turn_right = (fsm->auto_dist_right_cm >= fsm->auto_dist_left_cm);
                    fsm->auto_turn_start_heading_deg = odom_heading_deg;
                    fsm->auto_state = AUTO_DECIDE_AND_TURN;
                    fsm->auto_state_start_ms = now_ms;
                }
                else
                {
                    throttle_norm = -0.45f;
                    target_norm_l = -0.45f;
                    target_norm_r = -0.45f;
                    if (elapsed >= AUTO_REVERSE_ESCAPE_MS)
                    {
                        fsm->auto_turn_right = (fsm->auto_dist_right_cm >= fsm->auto_dist_left_cm);
                        fsm->auto_turn_start_heading_deg = odom_heading_deg;
                        fsm->auto_state = AUTO_DECIDE_AND_TURN;
                        fsm->auto_state_start_ms = now_ms;
                    }
                }
                break;

            case AUTO_DECIDE_AND_TURN:
            {
                float target_deg = fsm->auto_turn_180
                                       ? (2.0f * AUTO_TURN_TARGET_DEG)
                                       : AUTO_TURN_TARGET_DEG;
                uint32_t dur_ms = fsm->auto_turn_180
                                      ? (2U * AUTO_TURN_DURATION_MS)
                                      : AUTO_TURN_DURATION_MS;
                bool turn_done;

                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (fsm->auto_turn_right)
                {
                    target_norm_l = turn_spd;
                    target_norm_r = -turn_spd;
                }
                else
                {
                    target_norm_l = -turn_spd;
                    target_norm_r = turn_spd;
                }

                if (odom_dual_healthy)
                {
                    float turned = fabsf(odom_heading_deg - fsm->auto_turn_start_heading_deg);
                    turn_done = (turned >= target_deg) || (elapsed >= (2U * dur_ms));
                }
                else
                {
                    turn_done = (elapsed >= dur_ms);
                }

                if (turn_done)
                {
                    fsm->auto_state = AUTO_SERVO_RECENTER;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;
            }

            case AUTO_SERVO_RECENTER:
            default:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                is_braking = true;
                if (elapsed >= AUTO_SERVO_RECENTER_MS)
                {
                    fsm->auto_state = AUTO_DRIVE_FORWARD;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;
        }
    }
    else if (fsm->active_mode == MODE_4_PARALLEL_PARK)
    {
        bool park_run = (fsm->last_pkt.flags & ESPNOW_FLAG_PARK_RUNNING) != 0U;
        bool req_left = (fsm->last_pkt.flags & ESPNOW_FLAG_PARK_LEFT) != 0U;
        uint32_t elapsed = now_ms - fsm->park_state_start_ms;
        float search_spd = (float)PARK_SEARCH_SPEED_PCT / 100.0f;
        float man_spd = (float)PARK_MANEUVER_SPEED_PCT / 100.0f;
        uint8_t side_servo_deg;

        if (!park_run)
        {
            reset_mode4_state(fsm, now_ms);
            fsm->park_left_side = req_left;
            side_servo_deg = fsm->park_left_side ? SERVO_ANGLE_LEFT_DEG : SERVO_ANGLE_RIGHT_DEG;
            front_servo_deg = side_servo_deg; /* Secili park yonunu servo ile gorsel goster */
            rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
            is_braking = true;
            throttle_norm = 0.0f;
            target_norm_l = 0.0f;
            target_norm_r = 0.0f;
            out_cmd->park_paused = true;
            out_cmd->park_left_side = fsm->park_left_side;
        }
        else
        {
            side_servo_deg = fsm->park_left_side ? SERVO_ANGLE_LEFT_DEG : SERVO_ANGLE_RIGHT_DEG;
            out_cmd->park_left_side = fsm->park_left_side;
            switch (fsm->park_state)
            {
            case PARK_TURN_SENSOR_SIDE:
                fsm->park_left_side = req_left;
                side_servo_deg = fsm->park_left_side ? SERVO_ANGLE_LEFT_DEG : SERVO_ANGLE_RIGHT_DEG;
                out_cmd->park_left_side = fsm->park_left_side;
                front_servo_deg = side_servo_deg;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->park_saw_first_wall = false;
                    fsm->park_state = PARK_PASS_FIRST_OBSTACLE;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PASS_FIRST_OBSTACLE:
                front_servo_deg = side_servo_deg;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = search_spd;
                target_norm_l = search_spd;
                target_norm_r = search_spd;
                if (front_dist_cm <= PARK_SIDE_WALL_MAX_CM)
                {
                    fsm->park_saw_first_wall = true;
                }
                if (fsm->park_saw_first_wall &&
                    front_dist_cm > PARK_GAP_MIN_DEPTH_CM &&
                    elapsed >= 250U)
                {
                    fsm->park_state = PARK_MEASURE_GAP;
                    fsm->park_state_start_ms = now_ms;
                    fsm->park_gap_start_ms = now_ms;
                    fsm->park_gap_start_dist_cm = odom_abs_cm;
                    fsm->park_gap_timing = true;
                }
                break;

            case PARK_MEASURE_GAP:
                front_servo_deg = side_servo_deg;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = search_spd;
                target_norm_l = search_spd;
                target_norm_r = search_spd;
                if (front_dist_cm >= PARK_GAP_MIN_DEPTH_CM)
                {
                    bool gap_ok = odom_active
                                      ? ((odom_abs_cm - fsm->park_gap_start_dist_cm) >= PARK_MIN_GAP_CM)
                                      : ((uint32_t)(now_ms - fsm->park_gap_start_ms) >= PARK_MIN_GAP_TIME_MS);
                    if (gap_ok)
                    {
                        fsm->park_state = PARK_STOP_BEFORE_MANEUVER;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                else if (front_dist_cm < (PARK_GAP_MIN_DEPTH_CM - PARK_GAP_HYSTERESIS_CM))
                {
                    fsm->park_gap_start_ms = now_ms;
                    fsm->park_gap_start_dist_cm = odom_abs_cm;
                }
                break;

            case PARK_STOP_BEFORE_MANEUVER:
                front_servo_deg = side_servo_deg;
                rear_servo_deg = side_servo_deg; /* T1 oncesi arka servoyu dururken cevir */
                is_braking = true;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->park_turn_start_heading_deg = odom_heading_deg;
                    fsm->park_rear_needs_settle = false;
                    fsm->park_state = PARK_PHASE_T1_BACK_RIGHT;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PHASE_T1_BACK_RIGHT:
                front_servo_deg = side_servo_deg;
                rear_servo_deg = side_servo_deg;
                if (rear_dist_cm <= ADAS_CRITICAL_DIST_CM)
                {
                    adas_rev_blocked = true;
                    is_braking = true;
                    fsm->park_rear_needs_settle = true;
                    fsm->park_state = PARK_PHASE_T3_BACK_LEFT;
                    fsm->park_state_start_ms = now_ms;
                }
                else
                {
                    bool t1_done;
                    throttle_norm = -man_spd;
                    if (fsm->park_left_side)
                    {
                        target_norm_l = -0.06f;
                        target_norm_r = -man_spd;
                    }
                    else
                    {
                        target_norm_l = -man_spd;
                        target_norm_r = -0.06f;
                    }
                    if (odom_dual_healthy)
                    {
                        float d_h = fabsf(odom_heading_deg - fsm->park_turn_start_heading_deg);
                        t1_done = (d_h >= PARK_TURN_TARGET_DEG) || (elapsed >= (2U * PARK_T1_BACK_RIGHT_MS));
                    }
                    else
                    {
                        t1_done = (elapsed >= PARK_T1_BACK_RIGHT_MS);
                    }
                    if (t1_done)
                    {
                        fsm->park_state = PARK_PHASE_T2_BACK_STRAIGHT;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                break;

            case PARK_PHASE_T2_BACK_STRAIGHT:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (rear_dist_cm <= ADAS_CRITICAL_DIST_CM && elapsed >= 180U)
                {
                    adas_rev_blocked = true;
                    is_braking = true;
                    fsm->park_state = PARK_PHASE_T3_BACK_LEFT;
                    fsm->park_state_start_ms = now_ms;
                }
                else
                {
                    throttle_norm = -man_spd;
                    target_norm_l = -man_spd;
                    target_norm_r = -man_spd;
                    if (elapsed >= PARK_T2_BACK_STRAIGHT_MS)
                    {
                        fsm->park_state = PARK_PHASE_T3_BACK_LEFT;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                break;

            case PARK_PHASE_T3_BACK_LEFT:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (fsm->park_rear_needs_settle)
                {
                    is_braking = true;
                    if (elapsed >= AUTO_SERVO_SETTLE_MS)
                    {
                        fsm->park_rear_needs_settle = false;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                else if (rear_dist_cm <= ADAS_CRITICAL_DIST_CM)
                {
                    adas_rev_blocked = true;
                    is_braking = true;
                    fsm->park_state = PARK_PHASE_T4_ALIGN_FWD;
                    fsm->park_state_start_ms = now_ms;
                }
                else
                {
                    bool t3_done;
                    throttle_norm = -man_spd;
                    if (fsm->park_left_side)
                    {
                        target_norm_l = -man_spd;
                        target_norm_r = -0.06f;
                    }
                    else
                    {
                        target_norm_l = -0.06f;
                        target_norm_r = -man_spd;
                    }
                    if (odom_dual_healthy && elapsed >= 200U)
                    {
                        float rem_h = fabsf(odom_heading_deg - fsm->park_turn_start_heading_deg);
                        t3_done = (rem_h <= 5.0f) || (elapsed >= (2U * PARK_T3_BACK_LEFT_MS));
                    }
                    else
                    {
                        t3_done = (elapsed >= PARK_T3_BACK_LEFT_MS);
                    }
                    if (t3_done)
                    {
                        fsm->park_state = PARK_PHASE_T4_ALIGN_FWD;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                break;

            case PARK_PHASE_T4_ALIGN_FWD:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (front_dist_cm <= ADAS_CRITICAL_DIST_CM)
                {
                    adas_fwd_blocked = true;
                    is_braking = true;
                    fsm->park_state = PARK_DONE;
                    fsm->park_state_start_ms = now_ms;
                    out_cmd->park_completed = true;
                }
                else
                {
                    throttle_norm = search_spd * 0.85f;
                    target_norm_l = throttle_norm;
                    target_norm_r = throttle_norm;
                    if (elapsed >= PARK_T4_FORWARD_ALIGN_MS)
                    {
                        fsm->park_state = PARK_DONE;
                        fsm->park_state_start_ms = now_ms;
                        out_cmd->park_completed = true;
                    }
                }
                break;

            case PARK_DONE:
            default:
                front_servo_deg = SERVO_ANGLE_CENTER_DEG;
                rear_servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = 0.0f;
                is_braking = true;
                out_cmd->park_completed = true;
                break;
            }
        }
    }

    /* 4. PWM HARITALAMA, DUZ GIDIS PI SENKRONIZASYONU VE ACIL FREN RAMPA BYPASS */
    target_pwm_l = DriveControl_MapNormToPwm(target_norm_l, MIN_PWM, MAX_PWM);
    target_pwm_r = DriveControl_MapNormToPwm(target_norm_r, MIN_PWM, MAX_PWM);

    {
        bool is_straight_cmd = (fabsf(target_norm_l - target_norm_r) < 0.02f) &&
                               (fabsf(throttle_norm) >= 0.15f) &&
                               (fabsf(steer_norm) <= 0.05f);
        if (is_straight_cmd && odom_dual_healthy)
        {
            float cur_diff_cm = odom->dist_right_cm - odom->dist_left_cm;
            float rel_diff_cm;
            float sync_trim;
            if (!fsm->straight_sync_active)
            {
                fsm->straight_sync_active = true;
                fsm->straight_ref_diff_cm = cur_diff_cm;
            }
            rel_diff_cm = cur_diff_cm - fsm->straight_ref_diff_cm;
            sync_trim = WheelOdometry_ComputeSyncTrimPI(
                odom, throttle_norm, steer_norm, rel_diff_cm);
            target_pwm_l = clampf_local(target_pwm_l + sync_trim, -(float)MAX_PWM, (float)MAX_PWM);
            target_pwm_r = clampf_local(target_pwm_r - sync_trim, -(float)MAX_PWM, (float)MAX_PWM);
        }
        else
        {
            fsm->straight_sync_active = false;
        }
    }

    emergency_brake =
        (is_braking && fabsf(target_pwm_l) < 1.0f && fabsf(target_pwm_r) < 1.0f) ||
        (adas_fwd_blocked && fabsf(target_pwm_l) < 1.0f && fabsf(target_pwm_r) < 1.0f &&
         (fsm->current_pwm_left > 1.0f || fsm->current_pwm_right > 1.0f)) ||
        (adas_rev_blocked && fabsf(target_pwm_l) < 1.0f && fabsf(target_pwm_r) < 1.0f &&
         (fsm->current_pwm_left < -1.0f || fsm->current_pwm_right < -1.0f));

    if (emergency_brake)
    {
        fsm->current_pwm_left = 0.0f;
        fsm->current_pwm_right = 0.0f;
    }
    else
    {
        fsm->current_pwm_left = DriveControl_SlewLimit(
            fsm->current_pwm_left, target_pwm_l, PWM_SLEW_RATE_PER_SEC, dt_s);
        fsm->current_pwm_right = DriveControl_SlewLimit(
            fsm->current_pwm_right, target_pwm_r, PWM_SLEW_RATE_PER_SEC, dt_s);
    }

    /* 5. CIFT YONLU AYDINLATMA VE GERCEK ON/ARKA PARK SENSORU BUZZER */
    is_reversing = ((target_norm_l < -0.02f && target_norm_r < -0.02f) ||
                    (fsm->current_pwm_left < -10.0f && fsm->current_pwm_right < -10.0f));

    if (!is_reversing)
    {
        if (adas_front_active || adas_fwd_blocked || adas_rev_blocked || is_braking)
        {
            brake_led = true;
        }
        else if (fabsf(throttle_norm) < 0.02f && fabsf(steer_norm) < 0.02f &&
                 (fabsf(fsm->current_pwm_left) > 15.0f || fabsf(fsm->current_pwm_right) > 15.0f))
        {
            brake_led = true;
            fsm->brake_hold_until_ms = now_ms + BRAKE_LIGHT_HOLD_MS;
        }
        else if (throttle_norm < fsm->prev_target_speed_norm - 0.08f)
        {
            brake_led = true;
            fsm->brake_hold_until_ms = now_ms + BRAKE_LIGHT_HOLD_MS;
        }
        else if ((int32_t)(fsm->brake_hold_until_ms - now_ms) > 0)
        {
            brake_led = true;
        }
        else if (fabsf(target_norm_l) < 0.02f && fabsf(target_norm_r) < 0.02f &&
                 fsm->active_mode == MODE_1_CRUISE && fsm->last_pkt.cruise_speed_pct == 0U)
        {
            brake_led = true;
        }
    }
    else if (adas_rear_active || adas_rev_blocked)
    {
        brake_led = true;
    }

    fsm->prev_target_speed_norm = throttle_norm;

    if (is_reversing || adas_rev_blocked)
    {
        reverse_led = is_reversing;
        park_led = compute_park_led_color(rear_dist_cm);
        if (rear_dist_cm < PARK_LED_GREEN_CM)
        {
            buzzer = update_periodic_buzzer(fsm, now_ms, compute_park_beep_half_ms(rear_dist_cm), true);
        }
        else
        {
            buzzer = update_periodic_buzzer(fsm, now_ms, REVERSE_BEEP_PERIOD_MS / 2U, true);
        }
    }
    else
    {
        reverse_led = false;
        if (front_servo_deg == SERVO_ANGLE_CENTER_DEG)
        {
            park_led = compute_park_led_color(front_dist_cm);
            if (front_dist_cm < PARK_LED_GREEN_CM)
            {
                buzzer = update_periodic_buzzer(
                    fsm, now_ms, compute_park_beep_half_ms(front_dist_cm), true);
            }
            else
            {
                buzzer = update_periodic_buzzer(fsm, now_ms, 200U, false);
            }
        }
        else
        {
            park_led = PARK_LED_GREEN;
            buzzer = update_periodic_buzzer(fsm, now_ms, 200U, false);
        }
    }

    /* 6. CIKTI YAPISINI DOLDUR */
    {
        float avg_pwm = 0.5f * (fsm->current_pwm_left + fsm->current_pwm_right);
        float pct = (avg_pwm / (float)MAX_PWM) * 100.0f;
        pct = clampf_local(pct, -100.0f, 100.0f);

        out_cmd->sys_state = fsm->sys_state;
        out_cmd->active_mode = fsm->active_mode;
        out_cmd->pwm_left = (int16_t)fsm->current_pwm_left;
        out_cmd->pwm_right = (int16_t)fsm->current_pwm_right;
        out_cmd->front_servo_angle_deg = front_servo_deg;
        out_cmd->rear_servo_angle_deg = rear_servo_deg;
        out_cmd->park_led_color = park_led;
        out_cmd->brake_led_on = brake_led;
        out_cmd->reverse_led_on = reverse_led;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = (adas_front_active || adas_rear_active);
        out_cmd->adas_forward_blocked = adas_fwd_blocked;
        out_cmd->adas_reverse_blocked = adas_rev_blocked;
        out_cmd->emergency_brake = emergency_brake;
        out_cmd->armed = fsm->armed;
        out_cmd->speed_display_pct = (int8_t)(pct + (pct >= 0.0f ? 0.5f : -0.5f));
        out_cmd->actual_speed_cms = odom_speed_cms;
        out_cmd->target_speed_pct = target_speed_pct;
    }
}
