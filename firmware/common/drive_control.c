#include "drive_control.h"
#include "config.h"

#include <math.h>

static float clampf_local(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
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

    /* Kubik expo egrisi: f(x) = (1 - expo) * x + expo * x^3 */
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
    mag = (float)min_pwm + abs_cmd * (float)(max_pwm - min_pwm);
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

float DriveControl_ComputeAdasThrottleScale(float dist_cm, float approach_speed_cms,
                                            bool *out_adas_active,
                                            bool *out_forward_blocked)
{
    float err_cm;
    float brake_demand;
    float scale;

    if (dist_cm <= ADAS_CRITICAL_DIST_CM)
    {
        if (out_adas_active != 0) { *out_adas_active = true; }
        if (out_forward_blocked != 0) { *out_forward_blocked = true; }
        return 0.0f;
    }

    if (out_forward_blocked != 0)
    {
        *out_forward_blocked = false;
    }

    if (dist_cm >= ADAS_ENGAGE_DIST_CM)
    {
        if (out_adas_active != 0) { *out_adas_active = false; }
        return 1.0f;
    }

    /* Kapali cevrim PD ADAS frenleme:
       e(t) = dist_cm - ADAS_REF_DIST_CM, de/dt = -approach_speed_cms
       Dinamik guvenlik tamponu yaklasma hizina gore erken frenleme saglar. */
    err_cm = dist_cm - ADAS_REF_DIST_CM;
    if (err_cm < 0.0f)
    {
        err_cm = 0.0f;
    }

    {
        float span_cm = ADAS_ENGAGE_DIST_CM - ADAS_REF_DIST_CM;
        float pos_ratio = 1.0f - (err_cm / (span_cm > 1.0f ? span_cm : 1.0f));
        float u_pd = ADAS_KP * pos_ratio + (ADAS_KD * approach_speed_cms) / 50.0f;
        brake_demand = clampf_local(u_pd / ADAS_KP, 0.0f, 1.0f);
    }

    scale = 1.0f - brake_demand;
    scale = clampf_local(scale, 0.0f, 1.0f);

    if (out_adas_active != 0)
    {
        *out_adas_active = (brake_demand > 0.05f);
    }
    return scale;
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

            /* Yükselen kenar (butona yeni basildi) */
            if (!prev_stable && mgr->stable_state[i])
            {
                if (i == 0U)
                {
                    /* Buton 1 (Mod): Sadece 1 -> 2 -> 3 -> 4 -> 1 gecisi yapar */
                    uint8_t next_mode = (uint8_t)mgr->current_mode + 1U;
                    if (next_mode > (uint8_t)MODE_4_PARALLEL_PARK)
                    {
                        next_mode = (uint8_t)MODE_1_CRUISE;
                    }
                    mgr->current_mode = (DriveMode_t)next_mode;
                    if (mgr->current_mode == MODE_1_CRUISE)
                    {
                        /* Mod 1'e geciste guvenlik icin hiz %0'dan baslar */
                        mgr->cruise_speed_pct = 0U;
                    }
                }
                else if (i == 1U)
                {
                    /* Buton 2 (Hiz +): Yalnizca Mod 1'de calisir */
                    if (mgr->current_mode == MODE_1_CRUISE)
                    {
                        uint16_t next_spd = (uint16_t)mgr->cruise_speed_pct + CRUISE_SPEED_STEP_PCT;
                        if (next_spd > CRUISE_MAX_SPEED_PCT)
                        {
                            next_spd = CRUISE_MAX_SPEED_PCT;
                        }
                        mgr->cruise_speed_pct = (uint8_t)next_spd;
                    }
                }
                else if (i == 2U)
                {
                    /* Buton 3 (Hiz -): Yalnizca Mod 1'de calisir */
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
    fsm->auto_turn_right = true;
}

static void reset_mode4_state(VehicleFSM_t *fsm, uint32_t now_ms)
{
    fsm->park_state = PARK_TURN_SENSOR_SIDE;
    fsm->park_state_start_ms = now_ms;
    fsm->park_gap_start_ms = now_ms;
    fsm->park_gap_timing = false;
}

void VehicleFSM_Init(VehicleFSM_t *fsm, uint32_t now_ms)
{
    if (fsm == 0)
    {
        return;
    }
    fsm->sys_state = SYS_BOOT_SELFTEST;
    fsm->active_mode = MODE_1_CRUISE;
    fsm->boot_start_ms = now_ms;
    fsm->last_rx_ms = 0U;
    fsm->last_rx_seq = 0U;
    fsm->has_ever_connected = false;
    fsm->rx_seen_first_packet = false;
    fsm->current_pwm_left = 0.0f;
    fsm->current_pwm_right = 0.0f;
    fsm->prev_target_speed_norm = 0.0f;
    fsm->brake_hold_until_ms = 0U;
    fsm->last_beep_toggle_ms = now_ms;
    fsm->buzzer_phase = false;
    reset_mode3_state(fsm, now_ms);
    reset_mode4_state(fsm, now_ms);
}

/* Aktif RF paketinden gelen en son degerleri saklamak icin dahili paket tamponu */
static RfControlPacket_t g_last_pkt_copy;

void VehicleFSM_OnRfPacket(VehicleFSM_t *fsm, const RfControlPacket_t *pkt, uint32_t now_ms)
{
    DriveMode_t incoming_mode;

    if (fsm == 0 || pkt == 0)
    {
        return;
    }
    if (!RfProtocol_Validate(pkt))
    {
        return;
    }

    g_last_pkt_copy = *pkt;
    fsm->last_rx_ms = now_ms;
    fsm->last_rx_seq = pkt->seq_num;
    fsm->rx_seen_first_packet = true;

    incoming_mode = (DriveMode_t)pkt->mode;

    if (!fsm->has_ever_connected)
    {
        fsm->has_ever_connected = true;
        /* Baglanti ilk kuruldugunda guvenlik icin Mod 1 ve %0 hiz beklenir */
        fsm->active_mode = incoming_mode;
        reset_mode3_state(fsm, now_ms);
        reset_mode4_state(fsm, now_ms);
    }
    else if (incoming_mode != fsm->active_mode)
    {
        fsm->active_mode = incoming_mode;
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

void VehicleFSM_Update(VehicleFSM_t *fsm, uint32_t now_ms, float dt_s,
                       float dist_cm, float approach_speed_cms,
                       bool sensors_ok, VehicleCommandOutput_t *out_cmd)
{
    float target_norm_l = 0.0f;
    float target_norm_r = 0.0f;
    float target_pwm_l = 0.0f;
    float target_pwm_r = 0.0f;
    float throttle_norm = 0.0f;
    float steer_norm = 0.0f;
    bool adas_active = false;
    bool adas_blocked = false;
    bool is_reversing = false;
    bool is_braking = false;
    uint8_t servo_deg = SERVO_ANGLE_CENTER_DEG;
    ParkLedColor_t park_led = PARK_LED_OFF;
    bool brake_led = false;
    bool reverse_led = false;
    bool buzzer = false;

    if (fsm == 0 || out_cmd == 0)
    {
        return;
    }

    (void)sensors_ok;

    /* 1. BOOT SELF-TEST SEKANS YONETIMI (BLOKLAMASIZ) */
    if (fsm->sys_state == SYS_BOOT_SELFTEST)
    {
        uint32_t elapsed = now_ms - fsm->boot_start_ms;
        uint32_t step = elapsed / SELFTEST_STEP_MS;

        /* 0: 0 deg + Yesil LED, 1: 180 deg + Sari LED, 2: 90 deg + Kirmizi LED,
           3: Fren LED, 4: Geri Vites LED + Buzzer onay sesi */
        if (step == 0U)
        {
            servo_deg = SERVO_ANGLE_RIGHT_DEG;
            park_led = PARK_LED_GREEN;
        }
        else if (step == 1U)
        {
            servo_deg = SERVO_ANGLE_LEFT_DEG;
            park_led = PARK_LED_YELLOW;
        }
        else if (step == 2U)
        {
            servo_deg = SERVO_ANGLE_CENTER_DEG;
            park_led = PARK_LED_RED;
        }
        else if (step == 3U)
        {
            servo_deg = SERVO_ANGLE_CENTER_DEG;
            brake_led = true;
        }
        else if (step == 4U)
        {
            servo_deg = SERVO_ANGLE_CENTER_DEG;
            reverse_led = true;
            buzzer = true;
        }
        else
        {
            fsm->sys_state = fsm->rx_seen_first_packet ? SYS_RUNNING : SYS_WAIT_SIGNAL;
        }

        out_cmd->sys_state = fsm->sys_state;
        out_cmd->active_mode = fsm->active_mode;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->servo_angle_deg = servo_deg;
        out_cmd->park_led_color = park_led;
        out_cmd->brake_led_on = brake_led;
        out_cmd->reverse_led_on = reverse_led;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->speed_display_pct = 0;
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
    }
    else
    {
        fsm->sys_state = SYS_RUNNING;
    }

    if (fsm->sys_state == SYS_WAIT_SIGNAL)
    {
        fsm->current_pwm_left = 0.0f;
        fsm->current_pwm_right = 0.0f;
        out_cmd->sys_state = SYS_WAIT_SIGNAL;
        out_cmd->active_mode = MODE_1_CRUISE;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->park_led_color = PARK_LED_OFF;
        out_cmd->brake_led_on = true;
        out_cmd->reverse_led_on = false;
        out_cmd->buzzer_on = false;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->speed_display_pct = 0;
        return;
    }

    if (fsm->sys_state == SYS_FAILSAFE)
    {
        /* Failsafe: motorlari aninda durdur, arka fren LED'i yak, buzzer uyari ver */
        fsm->current_pwm_left = 0.0f;
        fsm->current_pwm_right = 0.0f;
        buzzer = update_periodic_buzzer(fsm, now_ms, FAILSAFE_BEEP_PERIOD_MS / 2U, true);

        out_cmd->sys_state = SYS_FAILSAFE;
        out_cmd->active_mode = fsm->active_mode;
        out_cmd->pwm_left = 0;
        out_cmd->pwm_right = 0;
        out_cmd->servo_angle_deg = SERVO_ANGLE_CENTER_DEG;
        out_cmd->park_led_color = PARK_LED_RED;
        out_cmd->brake_led_on = true;
        out_cmd->reverse_led_on = false;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = false;
        out_cmd->adas_forward_blocked = false;
        out_cmd->speed_display_pct = 0;
        return;
    }

    /* 3. CALISMA MODLARI (MOD 1..4) */
    if (fsm->active_mode == MODE_1_CRUISE)
    {
        float roll_deg = (float)g_last_pkt_copy.roll_deg_x10 * 0.1f;
        float base_speed = (float)g_last_pkt_copy.cruise_speed_pct / 100.0f;
        float adas_scale = DriveControl_ComputeAdasThrottleScale(
            dist_cm, approach_speed_cms, &adas_active, &adas_blocked);

        servo_deg = SERVO_ANGLE_CENTER_DEG;
        steer_norm = DriveControl_ApplyDeadzoneAndExpo(roll_deg, DEADZONE_ROLL_DEG,
                                                       MAX_TILT_DEG, EXPO_FACTOR);
        throttle_norm = base_speed * adas_scale;
        if (adas_blocked && throttle_norm > 0.0f)
        {
            throttle_norm = 0.0f;
        }

        target_norm_l = clampf_local(throttle_norm + steer_norm * 0.70f, -1.0f, 1.0f);
        target_norm_r = clampf_local(throttle_norm - steer_norm * 0.70f, -1.0f, 1.0f);
    }
    else if (fsm->active_mode == MODE_2_JOYSTICK)
    {
        float pitch_deg = (float)g_last_pkt_copy.pitch_deg_x10 * 0.1f;
        float roll_deg = (float)g_last_pkt_copy.roll_deg_x10 * 0.1f;
        float raw_throttle = DriveControl_ApplyDeadzoneAndExpo(
            pitch_deg, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR);
        steer_norm = DriveControl_ApplyDeadzoneAndExpo(
            roll_deg, DEADZONE_ROLL_DEG, MAX_TILT_DEG, EXPO_FACTOR);

        servo_deg = SERVO_ANGLE_CENTER_DEG;

        if (raw_throttle > 0.0f)
        {
            float adas_scale = DriveControl_ComputeAdasThrottleScale(
                dist_cm, approach_speed_cms, &adas_active, &adas_blocked);
            throttle_norm = adas_blocked ? 0.0f : (raw_throttle * adas_scale);
        }
        else
        {
            /* Kritik mesafe altinda da geri gitmeye veya yerinde donmeye izin verilir */
            float adas_scale = DriveControl_ComputeAdasThrottleScale(
                dist_cm, approach_speed_cms, &adas_active, &adas_blocked);
            (void)adas_scale;
            throttle_norm = raw_throttle;
        }

        target_norm_l = clampf_local(throttle_norm + steer_norm * 0.85f, -1.0f, 1.0f);
        target_norm_r = clampf_local(throttle_norm - steer_norm * 0.85f, -1.0f, 1.0f);
    }
    else if (fsm->active_mode == MODE_3_AUTONOMOUS)
    {
        uint32_t elapsed = now_ms - fsm->auto_state_start_ms;
        float auto_spd = (float)AUTO_CRUISE_SPEED_PCT / 100.0f;
        float turn_spd = (float)AUTO_TURN_SPEED_PCT / 100.0f;

        switch (fsm->auto_state)
        {
            case AUTO_DRIVE_FORWARD:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (dist_cm <= AUTO_OBSTACLE_STOP_CM)
                {
                    fsm->auto_state = AUTO_BRAKE_WAIT;
                    fsm->auto_state_start_ms = now_ms;
                    throttle_norm = 0.0f;
                    is_braking = true;
                }
                else
                {
                    throttle_norm = auto_spd;
                    target_norm_l = auto_spd;
                    target_norm_r = auto_spd;
                }
                break;

            case AUTO_BRAKE_WAIT:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                is_braking = true;
                if (elapsed >= AUTO_BRAKE_WAIT_MS)
                {
                    fsm->auto_state = AUTO_LOOK_RIGHT;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_LOOK_RIGHT:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                is_braking = true;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->auto_dist_right_cm = dist_cm;
                    fsm->auto_state = AUTO_LOOK_LEFT;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_LOOK_LEFT:
                servo_deg = SERVO_ANGLE_LEFT_DEG;
                is_braking = true;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->auto_dist_left_cm = dist_cm;
                    if (fsm->auto_dist_right_cm < AUTO_OBSTACLE_STOP_CM &&
                        fsm->auto_dist_left_cm < AUTO_OBSTACLE_STOP_CM)
                    {
                        fsm->auto_state = AUTO_REVERSE_ESCAPE;
                    }
                    else
                    {
                        fsm->auto_turn_right = (fsm->auto_dist_right_cm >= fsm->auto_dist_left_cm);
                        fsm->auto_state = AUTO_DECIDE_AND_TURN;
                    }
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_REVERSE_ESCAPE:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = -0.45f;
                target_norm_l = -0.45f;
                target_norm_r = -0.45f;
                if (elapsed >= AUTO_REVERSE_ESCAPE_MS)
                {
                    fsm->auto_turn_right = (fsm->auto_dist_right_cm >= fsm->auto_dist_left_cm);
                    fsm->auto_state = AUTO_DECIDE_AND_TURN;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_DECIDE_AND_TURN:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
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
                if (elapsed >= AUTO_TURN_DURATION_MS)
                {
                    fsm->auto_state = AUTO_SERVO_RECENTER;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;

            case AUTO_SERVO_RECENTER:
            default:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                if (elapsed >= 120U)
                {
                    fsm->auto_state = AUTO_DRIVE_FORWARD;
                    fsm->auto_state_start_ms = now_ms;
                }
                break;
        }
    }
    else if (fsm->active_mode == MODE_4_PARALLEL_PARK)
    {
        uint32_t elapsed = now_ms - fsm->park_state_start_ms;
        float search_spd = (float)PARK_SEARCH_SPEED_PCT / 100.0f;
        float man_spd = (float)PARK_MANEUVER_SPEED_PCT / 100.0f;

        switch (fsm->park_state)
        {
            case PARK_TURN_SENSOR_SIDE:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                if (elapsed >= AUTO_SERVO_SETTLE_MS)
                {
                    fsm->park_state = PARK_PASS_FIRST_OBSTACLE;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PASS_FIRST_OBSTACLE:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                throttle_norm = search_spd;
                target_norm_l = search_spd;
                target_norm_r = search_spd;
                /* Sagda park etmis araci/duvari gectikten sonra bosluk aramaya basla */
                if (dist_cm > PARK_GAP_MIN_DEPTH_CM && elapsed >= 250U)
                {
                    fsm->park_state = PARK_MEASURE_GAP;
                    fsm->park_state_start_ms = now_ms;
                    fsm->park_gap_start_ms = now_ms;
                    fsm->park_gap_timing = true;
                }
                break;

            case PARK_MEASURE_GAP:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                throttle_norm = search_spd;
                target_norm_l = search_spd;
                target_norm_r = search_spd;
                if (dist_cm >= PARK_GAP_MIN_DEPTH_CM)
                {
                    if ((uint32_t)(now_ms - fsm->park_gap_start_ms) >= PARK_MIN_GAP_TIME_MS)
                    {
                        fsm->park_state = PARK_STOP_BEFORE_MANEUVER;
                        fsm->park_state_start_ms = now_ms;
                    }
                }
                else
                {
                    /* Bosluk yeterince uzun degilse zamanlayiciyi sifirla */
                    fsm->park_gap_start_ms = now_ms;
                }
                break;

            case PARK_STOP_BEFORE_MANEUVER:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                is_braking = true;
                if (elapsed >= AUTO_BRAKE_WAIT_MS)
                {
                    fsm->park_state = PARK_PHASE_T1_BACK_RIGHT;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PHASE_T1_BACK_RIGHT:
                servo_deg = SERVO_ANGLE_RIGHT_DEG;
                throttle_norm = -man_spd;
                /* Geri saga kirarak cebe gir: sol tekerlekler daha hizli geri */
                target_norm_l = -man_spd;
                target_norm_r = -man_spd * 0.25f;
                if (elapsed >= PARK_T1_BACK_RIGHT_MS)
                {
                    fsm->park_state = PARK_PHASE_T2_BACK_STRAIGHT;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PHASE_T2_BACK_STRAIGHT:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = -man_spd;
                target_norm_l = -man_spd;
                target_norm_r = -man_spd;
                if (elapsed >= PARK_T2_BACK_STRAIGHT_MS)
                {
                    fsm->park_state = PARK_PHASE_T3_BACK_LEFT;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PHASE_T3_BACK_LEFT:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = -man_spd;
                /* Geri sola toparlama: sag tekerlekler daha hizli geri */
                target_norm_l = -man_spd * 0.25f;
                target_norm_r = -man_spd;
                if (elapsed >= PARK_T3_BACK_LEFT_MS)
                {
                    fsm->park_state = PARK_PHASE_T4_ALIGN_FWD;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_PHASE_T4_ALIGN_FWD:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = search_spd * 0.85f;
                target_norm_l = throttle_norm;
                target_norm_r = throttle_norm;
                if (elapsed >= PARK_T4_FORWARD_ALIGN_MS)
                {
                    fsm->park_state = PARK_DONE;
                    fsm->park_state_start_ms = now_ms;
                }
                break;

            case PARK_DONE:
            default:
                servo_deg = SERVO_ANGLE_CENTER_DEG;
                throttle_norm = 0.0f;
                is_braking = true;
                break;
        }
    }

    /* 4. PWM HARITALAMA VE SLEW-RATE RAMPA SINIRLAYICISI */
    target_pwm_l = DriveControl_MapNormToPwm(target_norm_l, MIN_PWM, MAX_PWM);
    target_pwm_r = DriveControl_MapNormToPwm(target_norm_r, MIN_PWM, MAX_PWM);

    fsm->current_pwm_left = DriveControl_SlewLimit(
        fsm->current_pwm_left, target_pwm_l, PWM_SLEW_RATE_PER_SEC, dt_s);
    fsm->current_pwm_right = DriveControl_SlewLimit(
        fsm->current_pwm_right, target_pwm_r, PWM_SLEW_RATE_PER_SEC, dt_s);

    /* 5. AYDINLATMA VE AKUSTIK GERI BILDIRIM SENARYOLARI */
    is_reversing = ((target_norm_l < -0.02f && target_norm_r < -0.02f) ||
                    (fsm->current_pwm_left < -10.0f && fsm->current_pwm_right < -10.0f));

    if (!is_reversing)
    {
        /* Ileri veya bekleme: ADAS freni, yavaslama veya notr bolgeye cekiste fren lambasi */
        if (adas_active || adas_blocked || is_braking)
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
                 fsm->active_mode == MODE_1_CRUISE && g_last_pkt_copy.cruise_speed_pct == 0U)
        {
            /* %0 hizda hareketsiz beklerken fren lambasi yanik kalir */
            brake_led = true;
        }
    }

    fsm->prev_target_speed_norm = throttle_norm;

    if (is_reversing)
    {
        /* Geri viteste arka beyaz LED yanar, on park sensoru devre disi birakilir,
           sabit araliklarla geri vites ikaz sesi verilir. */
        reverse_led = true;
        park_led = PARK_LED_OFF;
        buzzer = update_periodic_buzzer(fsm, now_ms, REVERSE_BEEP_PERIOD_MS / 2U, true);
    }
    else
    {
        reverse_led = false;
        /* Sadece servo one bakarken veya Mod 1/2'de on park sensoru aktif */
        if (servo_deg == SERVO_ANGLE_CENTER_DEG)
        {
            park_led = compute_park_led_color(dist_cm);
            if (dist_cm < PARK_LED_GREEN_CM)
            {
                float ratio = (dist_cm - ADAS_CRITICAL_DIST_CM)
                              / (PARK_LED_GREEN_CM - ADAS_CRITICAL_DIST_CM);
                uint32_t half_ms;
                ratio = clampf_local(ratio, 0.0f, 1.0f);
                half_ms = (uint32_t)(PARK_BEEP_MIN_MS
                                     + ratio * (float)(PARK_BEEP_MAX_MS - PARK_BEEP_MIN_MS)) / 2U;
                buzzer = update_periodic_buzzer(fsm, now_ms, half_ms, true);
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
        out_cmd->servo_angle_deg = servo_deg;
        out_cmd->park_led_color = park_led;
        out_cmd->brake_led_on = brake_led;
        out_cmd->reverse_led_on = reverse_led;
        out_cmd->buzzer_on = buzzer;
        out_cmd->adas_active = adas_active;
        out_cmd->adas_forward_blocked = adas_blocked;
        out_cmd->speed_display_pct = (int8_t)(pct + (pct >= 0.0f ? 0.5f : -0.5f));
    }
}
