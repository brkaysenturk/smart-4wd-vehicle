#include "vehicle_app.h"
#include "main.h"
#include "config.h"
#include "rf_protocol.h"
#include "ultrasonic_filter.h"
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
static Median5Filter_t g_median;
static UltrasonicKalman_t g_ukf;
static UltrasonicState_t g_us_state;
static VehicleFSM_t g_fsm;
static VehicleCommandOutput_t g_cmd_out;

/* HC-SR04 Input Capture durumu (ISR -> ana dongu paylasimi) */
static volatile uint32_t g_ic_rise_ticks = 0U;
static volatile uint32_t g_ic_pulse_us = 0U;
static volatile bool g_ic_new_sample = false;
static volatile uint8_t g_ic_waiting_falling = 0U;

static uint32_t g_last_us_trigger_ms = 0U;
static uint32_t g_last_ctrl_ms = 0U;
static uint32_t g_last_oled_ms = 0U;
static bool g_nrf_ok = false;
static bool g_oled_ok = false;

static void apply_motor_pwm(int16_t pwm_left, int16_t pwm_right)
{
#ifdef STM32F103xB
    uint16_t mag_l = (pwm_left >= 0) ? (uint16_t)pwm_left : (uint16_t)(-pwm_left);
    uint16_t mag_r = (pwm_right >= 0) ? (uint16_t)pwm_right : (uint16_t)(-pwm_right);

    if (mag_l > PWM_TIMER_PERIOD) { mag_l = PWM_TIMER_PERIOD; }
    if (mag_r > PWM_TIMER_PERIOD) { mag_r = PWM_TIMER_PERIOD; }

    HAL_GPIO_WritePin(MOTOR_STBY_PORT, MOTOR_STBY_PIN,
                      (mag_l > 0U || mag_r > 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* Sol motor yonu */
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

    /* Sag motor yonu */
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
#else
    (void)pwm_left;
    (void)pwm_right;
#endif
}

static void apply_servo_angle(uint8_t angle_deg)
{
#ifdef STM32F103xB
    uint32_t pulse_us;
    if (angle_deg > 180U)
    {
        angle_deg = 180U;
    }
    pulse_us = SERVO_MIN_PULSE_US
               + ((uint32_t)angle_deg * (SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180U;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pulse_us);
#else
    (void)angle_deg;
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

static void trigger_hcsr04_nonblocking(void)
{
#ifdef STM32F103xB
    uint32_t start_cnt = __HAL_TIM_GET_COUNTER(&htim4);
    g_ic_waiting_falling = 0U;
    __HAL_TIM_SET_CAPTUREPOLARITY(&htim4, TIM_CHANNEL_3, TIM_INPUTCHANNELPOLARITY_RISING);

    HAL_GPIO_WritePin(HCSR04_TRIG_PORT, HCSR04_TRIG_PIN, GPIO_PIN_SET);
    /* 10 us darbe suresi icin donanim TIM4 (1 MHz) sayacini bekle */
    while ((uint16_t)(__HAL_TIM_GET_COUNTER(&htim4) - start_cnt) < 12U)
    {
    }
    HAL_GPIO_WritePin(HCSR04_TRIG_PORT, HCSR04_TRIG_PIN, GPIO_PIN_RESET);
#endif
}

void VehicleApp_OnEchoCaptureISR(uint32_t captured_ticks, uint8_t is_rising_edge)
{
    if (is_rising_edge != 0U)
    {
        g_ic_rise_ticks = captured_ticks;
        g_ic_waiting_falling = 1U;
    }
    else if (g_ic_waiting_falling != 0U)
    {
        uint32_t diff = (captured_ticks >= g_ic_rise_ticks)
                            ? (captured_ticks - g_ic_rise_ticks)
                            : ((0xFFFFU - g_ic_rise_ticks) + captured_ticks + 1U);
        g_ic_pulse_us = diff;
        g_ic_new_sample = true;
        g_ic_waiting_falling = 0U;
    }
}

void VehicleApp_Init(void)
{
    uint32_t now_ms = 0U;
#ifdef STM32F103xB
    now_ms = HAL_GetTick();
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_IC_Start_IT(&htim4, TIM_CHANNEL_3);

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

    UltrasonicPipeline_Init(&g_median, &g_ukf, 100.0f);
    g_us_state.raw_cm = 100.0f;
    g_us_state.median_cm = 100.0f;
    g_us_state.filtered_cm = 100.0f;
    g_us_state.approach_speed_cms = 0.0f;
    g_us_state.measurement_valid = false;

    VehicleFSM_Init(&g_fsm, now_ms);
    g_last_us_trigger_ms = now_ms;
    g_last_ctrl_ms = now_ms;
    g_last_oled_ms = now_ms;

    apply_motor_pwm(0, 0);
    apply_servo_angle(SERVO_ANGLE_CENTER_DEG);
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

    /* 2. HC-SR04 Input Capture tamamlandiysa Medyan + 1D Kalman adimini calistir */
    if (g_ic_new_sample)
    {
        float raw_cm;
        float dt_us_s = (float)ULTRASONIC_PERIOD_MS * 0.001f;
        uint32_t pulse_us = g_ic_pulse_us;
        g_ic_new_sample = false;

        /* Ses hizi: 343 m/s -> mesafe_cm = pulse_us * 0.01715f */
        raw_cm = (float)pulse_us * 0.01715f;
        UltrasonicPipeline_Step(&g_median, &g_ukf, raw_cm, dt_us_s, &g_us_state);
    }

    /* 3. Periyodik HC-SR04 tetikleme (25 Hz / 40 ms) */
    if ((uint32_t)(now_ms - g_last_us_trigger_ms) >= ULTRASONIC_PERIOD_MS)
    {
        g_last_us_trigger_ms = now_ms;
        trigger_hcsr04_nonblocking();
    }

    /* 4. 100 Hz (10 ms) Ana Kontrol, ADAS Frenleme ve Durum Makinesi Dongusu */
    if ((uint32_t)(now_ms - g_last_ctrl_ms) >= CONTROL_LOOP_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_ctrl_ms) * 0.001f;
        bool sensors_ok = g_nrf_ok;
        g_last_ctrl_ms = now_ms;

        VehicleFSM_Update(&g_fsm, now_ms, dt_s, g_us_state.filtered_cm,
                          g_us_state.approach_speed_cms, sensors_ok, &g_cmd_out);

        apply_motor_pwm(g_cmd_out.pwm_left, g_cmd_out.pwm_right);
        apply_servo_angle(g_cmd_out.servo_angle_deg);
        apply_lights_and_buzzer(&g_cmd_out);
    }

    /* 5. 10 Hz (100 ms) OLED Kokpit Telemetri Guncellemesi */
    if (g_oled_ok && (uint32_t)(now_ms - g_last_oled_ms) >= OLED_REFRESH_PERIOD_MS)
    {
        g_last_oled_ms = now_ms;
#ifdef STM32F103xB
        bool rf_conn = (g_fsm.sys_state == SYS_RUNNING);
        OLED_RenderCockpit(&hi2c1, &g_cmd_out, g_us_state.filtered_cm,
                           rf_conn, g_fsm.last_rx_seq);
#endif
    }
}
