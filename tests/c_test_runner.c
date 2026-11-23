#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "drive_control.h"
#include "kalman_imu.h"
#include "oled_ssd1306.h"
#include "rf_protocol.h"
#include "ultrasonic_filter.h"
#include "wheel_odometry.h"

static void test_rf_protocol(void)
{
    RfControlPacket_t pkt;
    assert(sizeof(RfControlPacket_t) == RF_PAYLOAD_SIZE);
    assert(sizeof(RfControlPacket_t) < 32U);

    RfProtocol_Pack(&pkt, 42U, MODE_2_JOYSTICK, 30U, 24.5f, -15.2f, RF_FLAG_CALIBRATED);
    assert(RfProtocol_Validate(&pkt));
    assert(pkt.seq_num == 42U);
    assert(pkt.pitch_deg_x10 == 245);
    assert(pkt.roll_deg_x10 == -152);

    pkt.checksum ^= 0x01U;
    assert(!RfProtocol_Validate(&pkt));
}

static void test_kalman_imu_and_calib(void)
{
    GloveCalib_t cal;
    KalmanIMU_t kf_p;
    KalmanIMU_t kf_r;
    uint32_t i;
    float pitch_est = 0.0f;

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
            pitch_est = KalmanIMU_Update(&kf_p, true_angle + noise, rate + 1.0f, 0.01f);
        }
    }
    assert(fabsf(pitch_est - 25.0f) < 1.0f);
}

static void test_ultrasonic_median_kalman(void)
{
    Median5Filter_t mf;
    UltrasonicKalman_t ukf;
    UltrasonicState_t st;
    uint32_t i;
    float d_true = 100.0f;

    UltrasonicPipeline_Init(&mf, &ukf, 100.0f);
    for (i = 0U; i < 40U; ++i)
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
        UltrasonicPipeline_Step(&mf, &ukf, raw, 0.04f, &st);
        d_true -= 1.6f;
    }

    assert(st.filtered_cm > 20.0f && st.filtered_cm < 55.0f);
    assert(st.approach_speed_cms > 15.0f);
}

static void test_lm393_odometry_and_sync(void)
{
    WheelOdometry_t odom;
    uint32_t t_us = 10000U;
    uint32_t i;
    float trim;

    WheelOdometry_Init(&odom);
    assert(!odom.active);

    /* Glitch reddi: 1500 us altindaki ikinci darbe yoksayilmali */
    assert(WheelOdometry_OnPulseISR(&odom, false, 1, t_us));
    assert(!WheelOdometry_OnPulseISR(&odom, false, 1, t_us + 500U));
    assert(odom.ticks_left == 1);

    /* Sag tekerlekte daha fazla darbe -> sag daha hizli -> pozitif trim */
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
    assert(odom.active);
    assert(odom.vel_right_cms > odom.vel_left_cms);
    assert(odom.total_distance_cm > 10.0f);

    trim = WheelOdometry_ComputeSyncTrim(&odom, 0.50f, 0.0f);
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

    assert(DriveControl_ApplyDeadzoneAndExpo(10.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) == 0.0f);
    assert(DriveControl_ApplyDeadzoneAndExpo(-12.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) == 0.0f);
    assert(DriveControl_ApplyDeadzoneAndExpo(45.0f, DEADZONE_PITCH_DEG, MAX_TILT_DEG, EXPO_FACTOR) > 0.99f);

    assert(DriveControl_MapNormToPwm(0.005f, MIN_PWM, MAX_PWM) == 0.0f);
    assert(DriveControl_MapNormToPwm(0.02f, MIN_PWM, MAX_PWM) >= (float)MIN_PWM);
    assert(DriveControl_MapNormToPwm(1.0f, MIN_PWM, MAX_PWM) == (float)MAX_PWM);

    s_far = DriveControl_ComputeAdasThrottleScale(80.0f, 0.0f, &adas_act, &adas_blk);
    assert(s_far == 1.0f && !adas_act && !adas_blk);

    s_mid = DriveControl_ComputeAdasThrottleScale(35.0f, 40.0f, &adas_act, &adas_blk);
    assert(s_mid < 0.7f && adas_act && !adas_blk);

    s_crit = DriveControl_ComputeAdasThrottleScale(15.0f, 20.0f, &adas_act, &adas_blk);
    assert(s_crit == 0.0f && adas_act && adas_blk);
}

static void test_buttons_and_dual_sensor_fsm(void)
{
    GloveButtonManager_t btn;
    VehicleFSM_t fsm;
    VehicleCommandOutput_t cmd;
    RfControlPacket_t pkt;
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

    /* Arac sirali cift servo self-test -> SINYAL BEKLENIYOR -> Mod 2 geri ADAS blokaji */
    VehicleFSM_Init(&fsm, 0U);
    VehicleFSM_Update(&fsm, 100U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_BOOT_SELFTEST);
    assert(cmd.front_servo_angle_deg == 0U && cmd.rear_servo_angle_deg == 90U);

    VehicleFSM_Update(&fsm, 700U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_BOOT_SELFTEST);
    assert(cmd.front_servo_angle_deg == 90U && cmd.rear_servo_angle_deg == 0U);

    VehicleFSM_Update(&fsm, 1600U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_WAIT_SIGNAL);

    /* Mod 2'de arkada 14 cm engel varken geri gitme komutu bloke edilmeli */
    RfProtocol_Pack(&pkt, 1U, MODE_2_JOYSTICK, 0U, -35.0f, 0.0f, RF_FLAG_CALIBRATED);
    VehicleFSM_OnRfPacket(&fsm, &pkt, 1700U);
    VehicleFSM_Update(&fsm, 1710U, 0.01f, 100.0f, 0.0f, 14.0f, 20.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_RUNNING);
    assert(cmd.adas_reverse_blocked);
    assert(cmd.pwm_left == 0 && cmd.pwm_right == 0);
    assert(cmd.brake_led_on);

    /* 500 ms sinyal kesilince Failsafe */
    VehicleFSM_Update(&fsm, 2300U, 0.01f, 100.0f, 0.0f, 100.0f, 0.0f, &odom, true, &cmd);
    assert(cmd.sys_state == SYS_FAILSAFE);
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
}

int main(void)
{
    test_rf_protocol();
    test_kalman_imu_and_calib();
    test_ultrasonic_median_kalman();
    test_lm393_odometry_and_sync();
    test_deadzone_expo_adas();
    test_buttons_and_dual_sensor_fsm();
    test_oled_integer_formatters();
    printf("ALL_C_FIRMWARE_TESTS_PASSED\n");
    return 0;
}
