#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "drive_control.h"
#include "espnow_protocol.h"
#include "kalman_imu.h"
#include "oled_ssd1306.h"
#include "ultrasonic_filter.h"
#include "wheel_odometry.h"

static void test_espnow_protocol(void)
{
    EspNowControlPacket_t pkt;
    uint8_t *raw;
    uint8_t tmp;

    assert(sizeof(EspNowControlPacket_t) == ESPNOW_PAYLOAD_SIZE);
    assert(sizeof(EspNowControlPacket_t) < 250U);

    EspNowProtocol_Pack(&pkt, 42U, MODE_2_JOYSTICK, 30U, 24.5f, -15.2f, ESPNOW_FLAG_CALIBRATED);
    assert(EspNowProtocol_Validate(&pkt));
    assert(pkt.seq_num == 42U);
    assert(pkt.pitch_deg_x10 == 245);
    assert(pkt.roll_deg_x10 == -152);

    /* CRC-8 byte sirasi degisimini de yakalamali */
    raw = (uint8_t *)&pkt;
    tmp = raw[1];
    raw[1] = raw[2];
    raw[2] = tmp;
    assert(!EspNowProtocol_Validate(&pkt));
}

static void test_kalman_imu_and_calib(void)
{
    GloveCalib_t cal_bad;
    GloveCalib_t cal;
    KalmanIMU_t kf_p;
    KalmanIMU_t kf_r;
    uint32_t i;
    float pitch_est = 0.0f;
    float before_shock;
    float after_shock;

    /* Hareketli kalibrasyon reddi */
    GloveCalib_Init(&cal_bad);
    for (i = 0U; i < 15U; ++i)
    {
        GloveCalib_AddSample(&cal_bad, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f);
    }
    for (i = 0U; i < 30U; ++i)
    {
        GloveCalib_AddSample(&cal_bad, 0.0f, 0.0f, 1.0f, 25.0f, 0.0f);
    }
    assert(cal_bad.rejected_count == 30U);
    assert(!GloveCalib_Finalize(&cal_bad));

    GloveCalib_Init(&cal);
    for (i = 0U; i < 100U; ++i)
    {
        GloveCalib_AddSample(&cal, -0.0871557f, 0.0f, 0.9961947f, 0.0f, 1.5f);
    }
    assert(GloveCalib_Finalize(&cal));
    assert(fabsf(cal.tare_pitch_deg - 5.0f) < 0.3f);
    assert(fabsf(cal.gyro_bias_y_dps - 1.5f) < 0.05f);

    KalmanIMU_Init(&kf_p, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    KalmanIMU_Init(&kf_r, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    KalmanIMU_Reset(&kf_p, 0.0f);
    KalmanIMU_Reset(&kf_r, 0.0f);

    {
        float true_angle = 0.0f;
        for (i = 0U; i < 250U; ++i)
        {
            float rate = (i < 100U) ? 25.0f : 0.0f;
            float noise = (i % 2U == 0U) ? 1.5f : -1.5f;
            true_angle += rate * 0.01f;
            pitch_est = KalmanIMU_UpdateAdaptive(&kf_p, true_angle + noise, rate + 1.0f, 1.0f, 0.01f);
        }
    }
    assert(fabsf(pitch_est - 25.0f) < 1.0f);

    /* Dogrusal ivme sokunda Adaptive R ivmeolcer sicramasini bastirmali */
    before_shock = kf_p.angle_deg;
    after_shock = KalmanIMU_UpdateAdaptive(&kf_p, before_shock + 30.0f, 0.0f, 1.6f, 0.01f);
    assert(fabsf(after_shock - before_shock) < 0.5f);
}

static void test_ultrasonic_median_kalman(void)
{
    Median5Filter_t mf;
    UltrasonicKalman_t ukf;
    UltrasonicState_t st;
    uint32_t i;
    float d_true = 100.0f;

    UltrasonicPipeline_Init(&mf, &ukf, 100.0f);
    for (i = 0U; i < 30U; ++i)
    {
        float raw = d_true;
        if (i == 10U)
        {
            raw = 0.0f;
        }
        else if (i == 20U)
        {
            raw = 350.0f;
        }
        UltrasonicPipeline_Step(&mf, &ukf, raw, 0.06f, &st);
        d_true -= 2.0f;
    }

    assert(st.filtered_cm > 20.0f && st.filtered_cm < 60.0f);
    assert(st.approach_speed_cms > 15.0f);

    /* Acik alanda (> 400 cm) filtre kilitli kalmamali */
    UltrasonicPipeline_Init(&mf, &ukf, 15.0f);
    for (i = 0U; i < 4U; ++i)
    {
        UltrasonicPipeline_Step(&mf, &ukf, 15.0f, 0.06f, &st);
    }
    for (i = 0U; i < 6U; ++i)
    {
        UltrasonicPipeline_Step(&mf, &ukf, 450.0f, 0.06f, &st);
    }
    assert(st.measurement_valid && st.filtered_cm > 100.0f);

    /* Servo donusunde invalidate temizleme testi (eski yakin engel sizmamali) */
    UltrasonicPipeline_Step(&mf, &ukf, 15.0f, 0.06f, &st);
    UltrasonicPipeline_Invalidate(&mf, &ukf);
    UltrasonicPipeline_Step(&mf, &ukf, 450.0f, 0.06f, &st);
    assert(st.filtered_cm >= US_MAX_VALID_CM - 1.0f);
    UltrasonicPipeline_Step(&mf, &ukf, 80.0f, 0.06f, &st);
    assert(fabsf(st.filtered_cm - 80.0f) < 1e-4f);
}

static void test_lm393_odometry_and_sync(void)
{
    WheelOdometry_t odom;
    WheelOdometry_t odom_one;
    uint32_t t_us = 10000U;
    uint32_t i;
    float trim;

    WheelOdometry_Init(&odom);
    assert(!odom.active);

    /* now_us == 0, 32-bit tasma ve 5000 us alti titresim glitch reddi */
    assert(WheelOdometry_OnPulseISR(&odom, false, 1, 0U));
    assert(!WheelOdometry_OnPulseISR(&odom, false, 1, 500U));
    assert(!WheelOdometry_OnPulseISR(&odom, false, 1, 3500U));
    assert(WheelOdometry_OnPulseISR(&odom, false, 1, 0xFFFFFF00U));
    assert(!WheelOdometry_OnPulseISR(&odom, false, 1, 0x00000100U));
    assert(odom.ticks_left == 2);

    /* Motor dururken kanal bazli titresim kilidi ve atalet tutma suresi testi */
    {
        WheelOdometry_t odom_gate;
        WheelOdometry_Init(&odom_gate);
        WheelOdometry_SetMotorActive(&odom_gate, false, false);
        assert(!WheelOdometry_OnPulseISR(&odom_gate, false, 1, 10000U));
        assert(!WheelOdometry_OnPulseISR(&odom_gate, true, 1, 10000U));
        assert(odom_gate.ticks_left == 0 && odom_gate.ticks_right == 0);

        WheelOdometry_SetMotorActive(&odom_gate, true, false);
        assert(WheelOdometry_OnPulseISR(&odom_gate, false, 1, 20000U));
        assert(!WheelOdometry_OnPulseISR(&odom_gate, true, 1, 20000U));
        assert(odom_gate.ticks_left == 1 && odom_gate.ticks_right == 0);

        WheelOdometry_SetMotorActive(&odom_gate, false, false);
        WheelOdometry_Update(&odom_gate, 0.15f);
        assert(WheelOdometry_OnPulseISR(&odom_gate, false, 1, 170000U));
        assert(odom_gate.ticks_left == 2);

        WheelOdometry_Update(&odom_gate, 0.15f);
        assert(!WheelOdometry_OnPulseISR(&odom_gate, false, 1, 320000U));
        assert(odom_gate.ticks_left == 2);
    }

    /* Tek enkoder kopukken trim 0 kalmali */
    WheelOdometry_Init(&odom_one);
    for (i = 1U; i <= 10U; ++i)
    {
        WheelOdometry_OnPulseISR(&odom_one, true, 1, i * 25000U);
    }
    WheelOdometry_Update(&odom_one, 0.25f);
    assert(!WheelOdometry_IsDualHealthy(&odom_one));
    assert(WheelOdometry_ComputeSyncTrim(&odom_one, 0.50f, 0.0f) == 0.0f);

    /* Sag tekerlekte daha fazla darbe -> sag daha hizli -> pozitif PI trim */
    WheelOdometry_Init(&odom);
    for (i = 1U; i <= 10U; ++i)
    {
        t_us += 20000U;
        WheelOdometry_OnPulseISR(&odom, false, 1, t_us);
        WheelOdometry_OnPulseISR(&odom, true, 1, t_us);
        if ((i % 2U) == 0U)
        {
            WheelOdometry_OnPulseISR(&odom, true, 1, t_us + 5000U);
        }
    }
    WheelOdometry_Update(&odom, 0.20f);
    assert(WheelOdometry_IsDualHealthy(&odom));
    assert(odom.vel_right_cms > odom.vel_left_cms);
    assert(odom.total_distance_cm > 10.0f);

    trim = WheelOdometry_ComputeSyncTrimPI(
        &odom, 0.50f, 0.0f, odom.dist_right_cm - odom.dist_left_cm);
    assert(trim > 0.0f && trim <= ENC_SYNC_MAX_PWM_TRIM);

    /* Donus yapilirken senkronizasyon trimi 0 olmali */
    assert(WheelOdometry_ComputeSyncTrim(&odom, 0.50f, 0.40f) == 0.0f);
}

static void test_deadzone_expo_adas(void)
{
    bool adas_act = false;
    bool adas_blk = false;
    float s_far;
    float s_mid;
    float s_crit;
    float s_hyst;
    float s_rel;

    assert(DriveControl_ApplyDeadzoneAndExpo(10.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) == 0.0f);
    assert(DriveControl_ApplyDeadzoneAndExpo(-12.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) == 0.0f);
    assert(DriveControl_ApplyDeadzoneAndExpo(45.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) > 0.99f);

    assert(DriveControl_MapNormToPwm(0.005f, MIN_PWM, MAX_PWM) == 0.0f);
    assert(DriveControl_MapNormToPwm(0.02f, MIN_PWM, MAX_PWM) > 0.0f);
    assert(DriveControl_MapNormToPwm(0.02f, MIN_PWM, MAX_PWM) < (float)MIN_PWM);
    assert(fabsf(DriveControl_MapNormToPwm(0.08f, MIN_PWM, MAX_PWM) - (float)MIN_PWM) < 1e-3f);
    assert(DriveControl_MapNormToPwm(1.0f, MIN_PWM, MAX_PWM) == (float)MAX_PWM);

    s_far = DriveControl_ComputeAdasThrottleScale(80.0f, 0.0f, &adas_act, &adas_blk);
    assert(s_far == 1.0f && !adas_act && !adas_blk);

    s_mid = DriveControl_ComputeAdasThrottleScale(40.0f, 40.0f, &adas_act, &adas_blk);
    assert(s_mid < 0.7f && adas_act && !adas_blk);

    s_crit = DriveControl_ComputeAdasThrottleScale(15.0f, 20.0f, &adas_act, &adas_blk);
    assert(s_crit == 0.0f && adas_act && adas_blk);

    s_hyst = DriveControl_ComputeAdasThrottleScaleHyst(19.5f, 0.0f, true, &adas_act, &adas_blk);
    assert(s_hyst == 0.0f && adas_blk);
    s_rel = DriveControl_ComputeAdasThrottleScaleHyst(22.0f, 0.0f, true, &adas_act, &adas_blk);
    assert(s_rel > 0.0f && !adas_blk);
}

static void test_buttons_and_dual_sensor_fsm(void)
{
    GloveButtonManager_t btn;
    VehicleFSM_t fsm;
    VehicleCommandOutput_t cmd;
    EspNowControlPacket_t pkt;
    WheelOdometry_t odom;
    uint32_t t = 0U;

    GloveButtonManager_Init(&btn);
    WheelOdometry_Init(&odom);
    assert(btn.current_mode == MODE_1_CRUISE);
    assert(btn.cruise_speed_pct == 0U);

    GloveButtonManager_Update(&btn, t, false, true, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    assert(btn.cruise_speed_pct == 10U);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);

    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    assert(btn.current_mode == MODE_2_JOYSTICK);
    assert(btn.joystick_max_speed_pct == 100U);

    /* Mod 2: Buton 3 azami hiz tavanini %10 dusurur */
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    assert(btn.joystick_max_speed_pct == 90U);
    assert(GloveButtonManager_GetActiveSpeedPct(&btn) == 90U);

    /* Mod 3: Buton 2 baslat/duraklat, Buton 3 otonom hiz (50->65->40->50) */
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    assert(btn.current_mode == MODE_3_AUTONOMOUS);
    assert(!btn.auto_running && btn.auto_speed_pct == 50U);

    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    assert(btn.auto_running);
    assert((GloveButtonManager_GetPacketFlags(&btn) & ESPNOW_FLAG_AUTO_RUNNING) != 0U);

    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    assert(btn.auto_speed_pct == 65U);

    /* Mod 4: Buton 2 sag/sol yon, Buton 3 baslat/durdur */
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    assert(btn.current_mode == MODE_4_PARALLEL_PARK);
    assert(!btn.auto_running && !btn.park_running && !btn.park_left);

    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    assert(btn.park_left);
    assert((GloveButtonManager_GetPacketFlags(&btn) & ESPNOW_FLAG_PARK_LEFT) != 0U);

    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, true);
    assert(btn.park_running);
    assert((GloveButtonManager_GetPacketFlags(&btn) & ESPNOW_FLAG_PARK_RUNNING) != 0U);

    VehicleFSM_Init(&fsm, 0U);
    VehicleFSM_Update(&fsm, 100U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_BOOT_SELFTEST);
    assert(cmd.front_servo_angle_deg == SERVO_ANGLE_RIGHT_DEG && cmd.rear_servo_angle_deg == 90U);

    VehicleFSM_Update(&fsm, 4300U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_BOOT_SELFTEST);
    assert(cmd.front_servo_angle_deg == 90U && cmd.rear_servo_angle_deg == SERVO_ANGLE_RIGHT_DEG);

    VehicleFSM_Update(&fsm, 8500U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_WAIT_SIGNAL);

    /* Once notr paketle arming, sonra Mod 2 geri ADAS blokaji + acil fren bypass */
    EspNowProtocol_Pack(&pkt, 1U, MODE_2_JOYSTICK, 0U, 0.0f, 0.0f, ESPNOW_FLAG_CALIBRATED);
    VehicleFSM_OnEspNowPacket(&fsm, &pkt, 8550U);
    VehicleFSM_Update(&fsm, 8550U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.armed);

    EspNowProtocol_Pack(&pkt, 2U, MODE_2_JOYSTICK, 0U, -35.0f, 0.0f, ESPNOW_FLAG_CALIBRATED);
    VehicleFSM_OnEspNowPacket(&fsm, &pkt, 8600U);
    VehicleFSM_Update(&fsm, 8610U, 0.01f, 100.0f, 0.0f, 14.0f, 20.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_RUNNING);
    assert(cmd.adas_reverse_blocked);
    assert(cmd.pwm_left == 0 && cmd.pwm_right == 0);
    assert(cmd.brake_led_on);
    assert(cmd.target_speed_pct == 100U);

    /* 500 ms sinyal kesilince Failsafe ve guvenli kilit acilimi */
    VehicleFSM_Update(&fsm, 9200U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_FAILSAFE);
    assert(!cmd.armed);

    /* Failsafe sonrasi egik el ile hemen hareket etmemeli */
    VehicleFSM_OnEspNowPacket(&fsm, &pkt, 9250U);
    VehicleFSM_Update(&fsm, 9260U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(!cmd.armed);
    assert(cmd.pwm_left == 0 && cmd.pwm_right == 0);
}

static void test_oled_integer_formatters(void)
{
    char buf[16];
    OLED_FormatUint(0U, buf, sizeof(buf));
    assert(buf[0] == '0' && buf[1] == '\0');
    OLED_FormatUint(125U, buf, sizeof(buf));
    assert(buf[0] == '1' && buf[1] == '2' && buf[2] == '5' && buf[3] == '\0');
    OLED_FormatSignedInt(-40, buf, sizeof(buf));
    assert(buf[0] == '-' && buf[1] == '4' && buf[2] == '0' && buf[3] == '\0');
    assert(!OLED_IsFlushBusy());
}

int main(void)
{
    test_espnow_protocol();
    test_kalman_imu_and_calib();
    test_ultrasonic_median_kalman();
    test_lm393_odometry_and_sync();
    test_deadzone_expo_adas();
    test_buttons_and_dual_sensor_fsm();
    test_oled_integer_formatters();
    printf("ALL_C_FIRMWARE_TESTS_PASSED\n");
    return 0;
}
