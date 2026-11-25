#include "glove_app.h"
#include "main.h"
#include "config.h"
#include "rf_protocol.h"
#include "kalman_imu.h"
#include "drive_control.h"
#include "nrf24l01.h"
#include "mpu6050.h"

#include <math.h>

#ifdef STM32F103xB
extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;
#endif

#ifdef STM32F103xB
static const uint8_t RF_PIPE_ADDR[5] = {0xE7U, 0xE7U, 0xE7U, 0xE7U, 0xE7U};
#endif

static NRF24_Handle_t g_nrf;
static KalmanIMU_t g_kf_pitch;
static KalmanIMU_t g_kf_roll;
static GloveCalib_t g_calib;
static GloveButtonManager_t g_btn_mgr;

static float g_pitch_deg = 0.0f;
static float g_roll_deg = 0.0f;
static uint16_t g_tx_seq = 0U;

static uint32_t g_calib_start_ms = 0U;
static uint32_t g_retare_hold_start_ms = 0U;
static uint32_t g_last_imu_ms = 0U;
static uint32_t g_last_tx_ms = 0U;
static uint32_t g_last_led_blink_ms = 0U;
static bool g_led_state = false;
static bool g_imu_ok = false;
static bool g_retare_armed = false;

static void set_calib_led(bool on)
{
#ifdef STM32F103xB
    /* Blue Pill PC13 aktif LOW calisir */
    HAL_GPIO_WritePin(CALIB_LED_PORT, CALIB_LED_PIN, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    (void)on;
#endif
}

static bool read_button_pressed(void *port, uint16_t pin)
{
#ifdef STM32F103xB
    /* INPUT_PULLUP: basildiginda LOW okunur */
    return (HAL_GPIO_ReadPin((GPIO_TypeDef *)port, pin) == GPIO_PIN_RESET);
#else
    (void)port;
    (void)pin;
    return false;
#endif
}

void GloveApp_Init(void)
{
    uint32_t now_ms = 0U;
#ifdef STM32F103xB
    now_ms = HAL_GetTick();

    g_nrf.hspi = &hspi1;
    g_nrf.csn_port = NRF_CSN_PORT;
    g_nrf.csn_pin = NRF_CSN_PIN;
    g_nrf.ce_port = NRF_CE_PORT;
    g_nrf.ce_pin = NRF_CE_PIN;
    g_nrf.channel = RF_CHANNEL;
    g_nrf.payload_size = RF_PAYLOAD_SIZE;

    NRF24_InitTX(&g_nrf, RF_PIPE_ADDR);
    g_imu_ok = MPU6050_Init(&hi2c1);
#endif

    KalmanIMU_Init(&g_kf_pitch, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    KalmanIMU_Init(&g_kf_roll, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    GloveCalib_Init(&g_calib);
    GloveButtonManager_Init(&g_btn_mgr);

    g_calib_start_ms = now_ms;
    g_last_imu_ms = now_ms;
    g_last_tx_ms = now_ms;
    g_last_led_blink_ms = now_ms;
    set_calib_led(true);
}

void GloveApp_LoopTick(void)
{
    uint32_t now_ms = 0U;
    MPU6050_RawScaled_t imu;
    bool btn_mode = false;
    bool btn_up = false;
    bool btn_down = false;
#ifdef STM32F103xB
    now_ms = HAL_GetTick();
    btn_mode = read_button_pressed(BTN_MODE_PORT, BTN_MODE_PIN);
    btn_up = read_button_pressed(BTN_SPEED_UP_PORT, BTN_SPEED_UP_PIN);
    btn_down = read_button_pressed(BTN_SPEED_DOWN_PORT, BTN_SPEED_DOWN_PIN);
#else
    (void)read_button_pressed(0, 0U);
#endif

    /* 1. Sabit gorevli 3 butonu yazilimsal debouncing ile guncelle */
    GloveButtonManager_Update(&g_btn_mgr, now_ms, btn_mode, btn_up, btn_down);

    /* Iki hiz butonuna 1 sn birlikte basilirsa calisma sirasinda yeniden Tare kalibrasyonu baslat */
    if (btn_up && btn_down)
    {
        if (!g_retare_armed)
        {
            g_retare_armed = true;
            g_retare_hold_start_ms = now_ms;
        }
        else if (g_calib.completed && (uint32_t)(now_ms - g_retare_hold_start_ms) >= 1000U)
        {
            GloveCalib_Init(&g_calib);
            g_calib_start_ms = now_ms;
            g_pitch_deg = 0.0f;
            g_roll_deg = 0.0f;
            g_retare_armed = false;
        }
    }
    else
    {
        g_retare_armed = false;
    }

    /* 2. 100 Hz (10 ms) MPU-6050 okuma: Ilk ~1 saniye otomatik kalibrasyon, sonra Kalman */
    if ((uint32_t)(now_ms - g_last_imu_ms) >= IMU_SAMPLE_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_imu_ms) * 0.001f;
        g_last_imu_ms = now_ms;

        if (!g_imu_ok)
        {
            /* Sensor hatasinda sahte kalibrasyon paketi gonderme; guvenli hata LED'i yak */
            if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 250U)
            {
                g_led_state = !g_led_state;
                set_calib_led(g_led_state);
                g_last_led_blink_ms = now_ms;
            }
            return;
        }

#ifdef STM32F103xB
        if (!MPU6050_ReadScaled(&hi2c1, &imu))
        {
            return;
        }
#else
        imu.ax_g = 0.0f;
        imu.ay_g = 0.0f;
        imu.az_g = 1.0f;
        imu.gx_dps = 0.0f;
        imu.gy_dps = 0.0f;
        imu.gz_dps = 0.0f;
#endif

        if (!g_calib.completed)
        {
            /* Acilista ~1 saniye boyunca gyro bias ve elin rahat durus acisi (Tare) */
            GloveCalib_AddSample(&g_calib, imu.ax_g, imu.ay_g, imu.az_g, imu.gx_dps, imu.gy_dps);

            /* Kalibrasyon sirasinda PC13 LED hizlica yanip soner */
            if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 80U)
            {
                g_led_state = !g_led_state;
                set_calib_led(g_led_state);
                g_last_led_blink_ms = now_ms;
            }

            if ((uint32_t)(now_ms - g_calib_start_ms) >= GLOVE_CALIB_DURATION_MS)
            {
                if (GloveCalib_Finalize(&g_calib))
                {
                    KalmanIMU_Reset(&g_kf_pitch, 0.0f);
                    KalmanIMU_Reset(&g_kf_roll, 0.0f);
                    set_calib_led(false); /* Kalibrasyon bitti */
                }
                else
                {
                    /* Kalibrasyon sirasinda el hareket ettiyse pencereyi sifirla ve tekrarla */
                    GloveCalib_Init(&g_calib);
                    g_calib_start_ms = now_ms;
                }
            }
            return;
        }

        {
            float acc_pitch = 0.0f;
            float acc_roll = 0.0f;
            float rel_pitch;
            float rel_roll;
            float rate_pitch;
            float rate_roll;
            float accel_mag_g = sqrtf(imu.ax_g * imu.ax_g + imu.ay_g * imu.ay_g + imu.az_g * imu.az_g);

            KalmanIMU_ComputeAccelAngles(imu.ax_g, imu.ay_g, imu.az_g, &acc_pitch, &acc_roll);
            rel_pitch = acc_pitch - g_calib.tare_pitch_deg;
            rel_roll = acc_roll - g_calib.tare_roll_deg;
            rate_pitch = imu.gy_dps - g_calib.gyro_bias_y_dps;
            rate_roll = imu.gx_dps - g_calib.gyro_bias_x_dps;

            g_pitch_deg = KalmanIMU_UpdateAdaptive(&g_kf_pitch, rel_pitch, rate_pitch, accel_mag_g, dt_s);
            g_roll_deg = KalmanIMU_UpdateAdaptive(&g_kf_roll, rel_roll, rate_roll, accel_mag_g, dt_s);
        }
    }

    /* 3. Kalibrasyon tamamlandiktan sonra 50 Hz (20 ms) nRF24L01+ paket yayini */
    if (g_calib.completed && (uint32_t)(now_ms - g_last_tx_ms) >= RF_TX_PERIOD_MS)
    {
        RfControlPacket_t pkt;
        g_last_tx_ms = now_ms;
        g_tx_seq += 1U;

        RfProtocol_Pack(&pkt, g_tx_seq, g_btn_mgr.current_mode,
                        g_btn_mgr.cruise_speed_pct, g_pitch_deg, g_roll_deg,
                        RF_FLAG_CALIBRATED);
        NRF24_Transmit(&g_nrf, (const uint8_t *)&pkt, sizeof(RfControlPacket_t));

        /* Normal calismada PC13 her saniyede kisa kalp atisi verir */
        if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 500U)
        {
            g_led_state = !g_led_state;
            set_calib_led(g_led_state);
            g_last_led_blink_ms = now_ms;
        }
    }
}
