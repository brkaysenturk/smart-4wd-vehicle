#include "vehicle_app.h"
#include "main.h"
#include "config.h"
#include "rf_protocol.h"
#include "ultrasonic_filter.h"
#include "wheel_odometry.h"
#include "drive_control.h"
#include "nrf24l01.h"
#include "oled_ssd1306.h"

#ifdef STM32F103xB
extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
#endif

#ifdef STM32F103xB
static const uint8_t RF_PIPE_ADDR[5] = {0xE7U, 0xE7U, 0xE7U, 0xE7U, 0xE7U};
#endif

static NRF24_Handle_t g_nrf;
static Median5Filter_t g_front_median;
static Median5Filter_t g_rear_median;
static UltrasonicKalman_t g_front_ukf;
static UltrasonicKalman_t g_rear_ukf;
static UltrasonicState_t g_front_us_state;
static UltrasonicState_t g_rear_us_state;
static WheelOdometry_t g_odom;
static VehicleFSM_t g_fsm;
static VehicleCommandOutput_t g_cmd_out;

/* Cift HC-SR04 Input Capture durumu (0: On, 1: Arka) */
static volatile uint32_t g_ic_rise_ticks[2] = {0U, 0U};
static volatile uint32_t g_ic_pulse_us[2] = {0U, 0U};
static volatile bool g_ic_new_sample[2] = {false, false};
static volatile uint8_t g_ic_waiting_falling[2] = {0U, 0U};

/* Aktif motor yonu (LM393 tek kanalli optik enkoderlere yon isareti saglar) */
static volatile int8_t g_dir_sign_left = 1;
static volatile int8_t g_dir_sign_right = 1;

static uint32_t g_last_pingpong_ms = 0U;
static uint8_t g_pingpong_next_rear = 0U;
static uint32_t g_last_ctrl_ms = 0U;
static uint32_t g_last_oled_ms = 0U;
static bool g_nrf_ok = false;
static bool g_oled_ok = false;

static void apply_motor_pwm(int16_t pwm_left, int16_t pwm_right)
{
    if (pwm_left > 0) { g_dir_sign_left = 1; }
    else if (pwm_left < 0) { g_dir_sign_left = -1; }

    if (pwm_right > 0) { g_dir_sign_right = 1; }
    else if (pwm_right < 0) { g_dir_sign_right = -1; }

#ifdef STM32F103xB
    uint16_t mag_l = (pwm_left >= 0) ? (uint16_t)pwm_left : (uint16_t)(-pwm_left);
    uint16_t mag_r = (pwm_right >= 0) ? (uint16_t)pwm_right : (uint16_t)(-pwm_right);

    if (mag_l > PWM_TIMER_PERIOD) { mag_l = PWM_TIMER_PERIOD; }
    if (mag_r > PWM_TIMER_PERIOD) { mag_r = PWM_TIMER_PERIOD; }

    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN,
                      (mag_l > 0U || mag_r > 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    if (pwm_left > 0)
    {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
    }
    else if (pwm_left < 0)
    {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
    }

    if (pwm_right > 0)
    {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
    }
    else if (pwm_right < 0)
    {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, mag_l);
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, mag_r);
#endif
}

static void apply_dual_servos(uint8_t front_angle_deg, uint8_t rear_angle_deg)
{
#ifdef STM32F103xB
    uint32_t front_pulse_us;
    uint32_t rear_pulse_us;

    if (front_angle_deg > 180U) { front_angle_deg = 180U; }
    if (rear_angle_deg > 180U) { rear_angle_deg = 180U; }

    front_pulse_us = SERVO_MIN_PULSE_US
                     + ((uint32_t)front_angle_deg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180U;
    rear_pulse_us = SERVO_MIN_PULSE_US
                    + ((uint32_t)rear_angle_deg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180U;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, front_pulse_us);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, rear_pulse_us);
#else
    (void)front_angle_deg;
    (void)rear_angle_deg;
#endif
}

static void apply_lights_and_buzzer(const VehicleCommandOutput_t *cmd)
{
#ifdef STM32F103xB
    HAL_GPIO_WritePin(PARK_LED_G_PORT, PARK_LED_G_PIN,
                      (cmd->park_led_color == PARK_LED_GREEN) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PARK_LED_Y_PORT, PARK_LED_Y_PIN,
                      (cmd->park_led_color == PARK_LED_YELLOW) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(PARK_LED_R_PORT, PARK_LED_R_PIN,
                      (cmd->park_led_color == PARK_LED_RED) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    HAL_GPIO_WritePin(BRAKE_LED_PORT, BRAKE_LED_PIN,
                      cmd->brake_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(REVERSE_LED_PORT, REVERSE_LED_PIN,
                      cmd->reverse_led_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN,
                      cmd->buzzer_on ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)cmd;
#endif
}

static void trigger_hcsr04_channel(uint8_t is_rear)
{
#ifdef STM32F103xB
    uint32_t start_cnt = __HAL_TIM_GET_COUNTER(&htim4);
    uint8_t idx = (is_rear != 0U) ? 1U : 0U;
    g_ic_waiting_falling[idx] = 0U;

    if (idx == 0U)
    {
        __HAL_TIM_SET_CAPTUREPOLARITY(&htim4, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_RISING);
        HAL_GPIO_WritePin(FRONT_TRIG_PORT, FRONT_TRIG_PIN, GPIO_PIN_SET);
        while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim4) - start_cnt) < 12U) {}
        HAL_GPIO_WritePin(FRONT_TRIG_PORT, FRONT_TRIG_PIN, GPIO_PIN_RESET);
    }
    else
    {
        __HAL_TIM_SET_CAPTUREPOLARITY(&htim4, TIM_CHANNEL_4, TIM_INPUTCHANNELPOLARITY_RISING);
        HAL_GPIO_WritePin(REAR_TRIG_PORT, REAR_TRIG_PIN, GPIO_PIN_SET);
        while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim4) - start_cnt) < 12U) {}
        HAL_GPIO_WritePin(REAR_TRIG_PORT, REAR_TRIG_PIN, GPIO_PIN_RESET);
    }
#else
    (void)is_rear;
#endif
}

void VehicleApp_OnEchoCaptureISR(uint8_t is_rear, uint32_t captured_ticks, uint8_t is_rising_edge)
{
    uint8_t idx = (is_rear != 0U) ? 1U : 0U;
    if (is_rising_edge != 0U)
    {
        g_ic_rise_ticks[idx] = captured_ticks;
        g_ic_waiting_falling[idx] = 1U;
    }
    else if (g_ic_waiting_falling[idx] != 0U)
    {
        uint32_t diff = (captured_ticks >= g_ic_rise_ticks[idx])
                            ? (captured_ticks - g_ic_rise_ticks[idx])
                            : ((0xFFFFU - g_ic_rise_ticks[idx]) + captured_ticks + 1U);
        g_ic_pulse_us[idx] = diff;
        g_ic_new_sample[idx] = true;
        g_ic_waiting_falling[idx] = 0U;
    }
}

void VehicleApp_OnEncoderPulseISR(uint8_t is_right)
{
    uint32_t now_us = 0U;
#ifdef STM32F103xB
    now_us = __HAL_TIM_GET_COUNTER(&htim4);
#endif
    int8_t dir = (is_right != 0U) ? g_dir_sign_right : g_dir_sign_left;
    WheelOdometry_OnPulseISR(&g_odom, is_right != 0U, dir, now_us);
}

void VehicleApp_Init(void)
{
    uint32_t now_ms = 0U;
#ifdef STM32F103xB
    now_ms = HAL_GetTick();
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_3);
    HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_4);

    g_nrf.hspi = &hspi1;
    g_nrf.csn_port = NRF_CSN_PORT;
    g_nrf.csn_pin = NRF_CSN_PIN;
    g_nrf.ce_port = NRF_CE_PORT;
    g_nrf.ce_pin = NRF_CE_PIN;
    g_nrf.channel = RF_CHANNEL;
    g_nrf.payload_size = RF_PAYLOAD_SIZE;

    g_nrf_ok = NRF24_InitRX(&g_nrf, RF_PIPE_ADDR);
    g_oled_ok = OLED_Init(&hi2c1);
#endif

    UltrasonicPipeline_Init(&g_front_median, &g_front_ukf, 100.0f);
    UltrasonicPipeline_Init(&g_rear_median, &g_rear_ukf, 100.0f);
    g_front_us_state.raw_cm = 100.0f;
    g_front_us_state.median_cm = 100.0f;
    g_front_us_state.filtered_cm = 100.0f;
    g_front_us_state.approach_speed_cms = 0.0f;
    g_front_us_state.measurement_valid = false;

    g_rear_us_state.raw_cm = 100.0f;
    g_rear_us_state.median_cm = 100.0f;
    g_rear_us_state.filtered_cm = 100.0f;
    g_rear_us_state.approach_speed_cms = 0.0f;
    g_rear_us_state.measurement_valid = false;

    WheelOdometry_Init(&g_odom);
    VehicleFSM_Init(&g_fsm, now_ms);
    g_last_pingpong_ms = now_ms;
    g_last_ctrl_ms = now_ms;
    g_last_oled_ms = now_ms;

    apply_motor_pwm(0, 0);
    apply_dual_servos(SERVO_ANGLE_CENTER_DEG, SERVO_ANGLE_CENTER_DEG);
}

void VehicleApp_LoopTick(void)
{
    uint32_t now_ms = 0U;
#ifdef STM32F103xB
    now_ms = HAL_GetTick();
#endif

    /* 1. Yeni RF kontrol paketi geldi mi? */
    if (NRF24_DataReady(&g_nrf))
    {
        RfControlPacket_t pkt;
        if (NRF24_ReadPayload(&g_nrf, (uint8_t *)&pkt, sizeof(RfControlPacket_t)))
        {
            VehicleFSM_OnRfPacket(&g_fsm, &pkt, now_ms);
        }
    }

    /* 2. On ve Arka HC-SR04 Input Capture orneklerini Medyan + 1D Kalman'dan gecir */
    if (g_ic_new_sample[0])
    {
        float raw_cm;
        float dt_us_s = (float)ULTRASONIC_PERIOD_MS * 0.001f;
        uint32_t pulse_us = g_ic_pulse_us[0];
        g_ic_new_sample[0] = false;
        raw_cm = (float)pulse_us * 0.01715f;
        UltrasonicPipeline_Step(&g_front_median, &g_front_ukf, raw_cm, dt_us_s, &g_front_us_state);
    }

    if (g_ic_new_sample[1])
    {
        float raw_cm;
        float dt_us_s = (float)ULTRASONIC_PERIOD_MS * 0.001f;
        uint32_t pulse_us = g_ic_pulse_us[1];
        g_ic_new_sample[1] = false;
        raw_cm = (float)pulse_us * 0.01715f;
        UltrasonicPipeline_Step(&g_rear_median, &g_rear_ukf, raw_cm, dt_us_s, &g_rear_us_state);
    }

    /* 3. Sirali (Ping-Pong) HC-SR04 tetikleme (30 ms arayla On <-> Arka) */
    if ((uint32_t)(now_ms - g_last_pingpong_ms) >= ULTRASONIC_PINGPONG_MS)
    {
        g_last_pingpong_ms = now_ms;
        trigger_hcsr04_channel(g_pingpong_next_rear);
        g_pingpong_next_rear = (g_pingpong_next_rear == 0U) ? 1U : 0U;
    }

    /* 4. 100 Hz (10 ms) Odometri, Cift Yonlu ADAS Frenleme ve Durum Makinesi */
    if ((uint32_t)(now_ms - g_last_ctrl_ms) >= CONTROL_LOOP_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_ctrl_ms) * 0.001f;
        bool sensors_ok = g_nrf_ok;
        g_last_ctrl_ms = now_ms;

        WheelOdometry_Update(&g_odom, dt_s);
        VehicleFSM_Update(&g_fsm, now_ms, dt_s,
                          g_front_us_state.filtered_cm, g_front_us_state.approach_speed_cms,
                          g_rear_us_state.filtered_cm, g_rear_us_state.approach_speed_cms,
                          &g_odom, sensors_ok, &g_cmd_out);

        apply_motor_pwm(g_cmd_out.pwm_left, g_cmd_out.pwm_right);
        apply_dual_servos(g_cmd_out.front_servo_angle_deg, g_cmd_out.rear_servo_angle_deg);
        apply_lights_and_buzzer(&g_cmd_out);
    }

    /* 5. 10 Hz (100 ms) OLED Kokpit Telemetri Guncellemesi */
    if (g_oled_ok && (uint32_t)(now_ms - g_last_oled_ms) >= OLED_REFRESH_PERIOD_MS)
    {
        g_last_oled_ms = now_ms;
#ifdef STM32F103xB
        bool rf_conn = (g_fsm.sys_state == SYS_RUNNING);
        OLED_RenderCockpit(&hi2c1, &g_cmd_out,
                           g_front_us_state.filtered_cm, g_rear_us_state.filtered_cm,
                           rf_conn, g_fsm.last_rx_seq);
#endif
    }
}
