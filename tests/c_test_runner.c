#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "config.h"
#include "drive_control.h"
#include "kalman_imu.h"
#include "oled_ssd1306.h"
#include "rf_protocol.h"
#include "ultrasonic_filter.h"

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

    /* Checksum bozulursa reddedilmeli */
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
    /* Elde 5 derece rahat durus ofseti ve +1.5 dps gyro bias simule et */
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

    /* Ilk 1 sn boyunca 25 deg/s ile 25 dereceye egil, sonra sabit tut */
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
            raw = 0.0f; /* Gecersiz 0 cm spike */
        }
        else if (i == 20U)
        {
            raw = 350.0f; /* Anlik yuksek sicrama */
        }
        UltrasonicPipeline_Step(&mf, &ukf, raw, 0.04f, &st);
        d_true -= 1.6f; /* 40 cm/s yaklasma hizi */
    }

    assert(st.filtered_cm > 20.0f && st.filtered_cm < 55.0f);
    assert(st.approach_speed_cms > 15.0f);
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

static void test_buttons_and_fsm(void)
{
    GloveButtonManager_t btn;
    VehicleFSM_t fsm;
    VehicleCommandOutput_t cmd;
    RfControlPacket_t pkt;
    uint32_t t = 0U;

    GloveButtonManager_Init(&btn);
    assert(btn.current_mode == MODE_1_CRUISE);
    assert(btn.cruise_speed_pct == 0U);

    /* Mod 1'de Hiz + butonuna bas -> %10 */
    GloveButtonManager_Update(&btn, t, false, true, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    assert(btn.cruise_speed_pct == 10U);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);

    /* Mod 2'ye gec -> Hiz + / - islevsiz olmali */
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, true, false, false);
    assert(btn.current_mode == MODE_2_JOYSTICK);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, false, false);

    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    t += 40U;
    GloveButtonManager_Update(&btn, t, false, true, false);
    assert(btn.cruise_speed_pct == 10U);

    /* Arac acilis self-test -> SINYAL BEKLENIYOR -> Mod 1 %0 -> Failsafe */
    VehicleFSM_Init(&fsm, 0U);
    VehicleFSM_Update(&fsm, 100U, 0.01f, 100.0f, 0.0f, true, &cmd);
    assert(cmd.sys_state == SYS_BOOT_SELFTEST);

    VehicleFSM_Update(&fsm, 1500U, 0.01f, 100.0f, 0.0f, true, &cmd);
    assert(cmd.sys_state == SYS_WAIT_SIGNAL);
    assert(cmd.pwm_left == 0 && cmd.pwm_right == 0);

    RfProtocol_Pack(&pkt, 1U, MODE_1_CRUISE, 0U, 0.0f, 0.0f, RF_FLAG_CALIBRATED);
    VehicleFSM_OnRfPacket(&fsm, &pkt, 1600U);
    VehicleFSM_Update(&fsm, 1610U, 0.01f, 100.0f, 0.0f, true, &cmd);
    assert(cmd.sys_state == SYS_RUNNING);
    assert(cmd.pwm_left == 0 && cmd.pwm_right == 0);

    /* 500 ms sinyal gelmezse Failsafe */
    VehicleFSM_Update(&fsm, 2200U, 0.01f, 100.0f, 0.0f, true, &cmd);
    assert(cmd.sys_state == SYS_FAILSAFE);
    assert(cmd.brake_led_on);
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
    test_deadzone_expo_adas();
    test_buttons_and_fsm();
    test_oled_integer_formatters();
    printf("ALL_C_FIRMWARE_TESTS_PASSED\n");
    return 0;
}
