/**
 * ============================================================================
 * ESP32-C3 SUPERMINI AKILLI ELDIVEN - VERICI DUGUMU
 * ============================================================================
 * Haberlesme: ESP-NOW (2.4 GHz, Kanal 1, 11 dBm TX, 11-byte CRC-8, 50 Hz)
 *             Baglantisiz ve bloklamasiz (~1-3 ms gecikme); arka plan gorevi yok!
 * Guc       : 1x 18650 -> Korumali TP4056 -> Anahtar -> 470 uF -> 5V (Boost yok)
 * Sensor    : MPU-6050 (I2C GPIO 6 SDA / GPIO 10 SCL, 400 kHz), 100 Hz Kalman + 1 sn Tare
 * Butonlar  : GPIO 3 (Mod), 1 (Hiz +), 4 (Hiz -) [INPUT_PULLUP]
 *             Hiz+ ve Hiz- ayni anda 1 sn basili tutulursa yeniden Tare yapar.
 * Durum LED : Yok (PIN_CALIB_LED = -1, devre disi)
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include <string.h>

#include "pins_glove.h"
#include "mpu6050_esp32.h"

extern "C" {
#include "src/common/config.h"
#include "src/common/espnow_protocol.h"
#include "src/common/kalman_imu.h"
#include "src/common/drive_control.h"
}

/*
 * Varsayilan: 0 -> Broadcast (FF:FF:FF:FF:FF:FF) ile kutudan ciktigi gibi calisir.
 * Ayni ortamda birden fazla arac varsa: 1 yapin ve arac Seri Monitorde yazan
 * Wi-Fi MAC adresini asagiya girin (ornegin {0x24, 0x6F, 0x28, 0x11, 0x22, 0x33}).
 */
#define ESPNOW_USE_FIXED_MAC 0
static const uint8_t ESPNOW_BROADCAST_MAC[6] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
static const uint8_t ESPNOW_VEHICLE_MAC[6]   = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};

static const uint8_t *g_target_mac =
#if ESPNOW_USE_FIXED_MAC
    ESPNOW_VEHICLE_MAC;
#else
    ESPNOW_BROADCAST_MAC;
#endif

static KalmanIMU_t g_kf_pitch;
static KalmanIMU_t g_kf_roll;
static GloveCalib_t g_calib;
static GloveButtonManager_t g_btn_mgr;

static float g_pitch_deg = 0.0f;
static float g_roll_deg = 0.0f;
static uint16_t g_tx_seq = 0U;

/* Canli Seri Monitor izleme (1: USB bagliyken 5 Hz telemetri, pilde 0 yuk) */
#define GLOVE_SERIAL_TELEMETRY 1
#define GLOVE_SERIAL_PERIOD_MS 200U

static uint32_t g_calib_start_ms = 0U;
static uint32_t g_retare_hold_start_ms = 0U;
static uint32_t g_last_imu_ms = 0U;
static uint32_t g_last_tx_ms = 0U;
#if GLOVE_SERIAL_TELEMETRY
static uint32_t g_last_dbg_ms = 0U;
#endif
#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
static uint32_t g_last_led_blink_ms = 0U;
static bool g_led_state = false;
#endif
static bool g_imu_ok = false;
static bool g_espnow_ok = false;
static bool g_retare_armed = false;

static void set_calib_led(bool on)
{
#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
#if defined(CALIB_LED_ACTIVE_LOW) && (CALIB_LED_ACTIVE_LOW == 1)
    digitalWrite(PIN_CALIB_LED, on ? LOW : HIGH);
#else
    digitalWrite(PIN_CALIB_LED, on ? HIGH : LOW);
#endif
#else
    (void)on;
#endif
}

/* Reset aninda yarida kalan I2C okumasinda kilitlenen MPU-6050 SDA hattini kurtarir */
static void i2c_bus_recover(uint8_t sda_pin, uint8_t scl_pin)
{
    pinMode(sda_pin, INPUT_PULLUP);
    pinMode(scl_pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(scl_pin, HIGH);
    delayMicroseconds(5U);
    for (uint8_t i = 0U; i < 9U; ++i)
    {
        if (digitalRead(sda_pin) == HIGH)
        {
            break;
        }
        digitalWrite(scl_pin, LOW);
        delayMicroseconds(5U);
        digitalWrite(scl_pin, HIGH);
        delayMicroseconds(5U);
    }
    pinMode(sda_pin, OUTPUT_OPEN_DRAIN);
    digitalWrite(sda_pin, LOW);
    delayMicroseconds(5U);
    digitalWrite(scl_pin, HIGH);
    delayMicroseconds(5U);
    digitalWrite(sda_pin, HIGH);
    delayMicroseconds(5U);
}

/*
 * MPU-6050 eldiven montaj eksen donusumu (Z etrafinda +90 derece sag-el donusu):
 * Sensor +Y -> El ileri (+X), Sensor +X -> El sag (-Y), Sensor +Z -> Yukari (+Z).
 * Sonuc: Ileri -> Pitch (+), Geri -> Pitch (-), Sag -> Roll (+), Sol -> Roll (-).
 */
static void remap_imu_to_glove_frame(MPU6050_Scaled *imu)
{
    float raw_ax = imu->ax_g;
    float raw_ay = imu->ay_g;
    float raw_gx = imu->gx_dps;
    float raw_gy = imu->gy_dps;

    imu->ax_g   =  raw_ay;
    imu->ay_g   = -raw_ax;
    imu->gx_dps =  raw_gy;
    imu->gy_dps = -raw_gx;
}

void setup(void)
{
    Serial.begin(115200);

#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
    pinMode(PIN_CALIB_LED, OUTPUT);
    set_calib_led(true);
#endif

    pinMode(PIN_BTN_MODE, INPUT_PULLUP);
    pinMode(PIN_BTN_SPEED_UP, INPUT_PULLUP);
    pinMode(PIN_BTN_SPEED_DOWN, INPUT_PULLUP);

    i2c_bus_recover(PIN_IMU_SDA, PIN_IMU_SCL);
    Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL, 400000U);
    g_imu_ok = mpu6050_init();
    Serial.println(g_imu_ok ? "MPU-6050 OK" : "MPU-6050 BULUNAMADI!");

    KalmanIMU_Init(&g_kf_pitch, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    KalmanIMU_Init(&g_kf_roll, KF_IMU_Q_ANGLE, KF_IMU_Q_BIAS, KF_IMU_R_MEASURE);
    GloveCalib_Init(&g_calib);
    GloveButtonManager_Init(&g_btn_mgr);

    /* ESP-NOW Verici Baslatma (Sabit Kanal 1 + 1S pil icin 11 dBm TX gucu) */
    WiFi.mode(WIFI_STA);
    WiFi.setTxPower(WIFI_POWER_11dBm);
    WiFi.disconnect();
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("HATA: esp_now_init basarisiz!");
        g_espnow_ok = false;
    }
    else
    {
        esp_now_peer_info_t peer_info;
        memset(&peer_info, 0, sizeof(peer_info));
        memcpy(peer_info.peer_addr, g_target_mac, 6U);
        peer_info.channel = ESPNOW_CHANNEL;
        peer_info.encrypt = false;
        g_espnow_ok = (esp_now_add_peer(&peer_info) == ESP_OK);
        Serial.print("ESP-NOW Eldiven Hazir - Kanal: ");
        Serial.print(ESPNOW_CHANNEL);
        Serial.print(" | Peer: ");
        Serial.println(g_espnow_ok ? "OK" : "HATA");
    }

    uint32_t now_ms = millis();
    g_calib_start_ms = now_ms;
    g_last_imu_ms = now_ms;
    g_last_tx_ms = now_ms;
#if GLOVE_SERIAL_TELEMETRY
    g_last_dbg_ms = now_ms;
#endif
#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
    g_last_led_blink_ms = now_ms;
#endif
}

void loop(void)
{
    uint32_t now_ms = millis();
    bool btn_mode = (digitalRead(PIN_BTN_MODE) == LOW);
    bool btn_up   = (digitalRead(PIN_BTN_SPEED_UP) == LOW);
    bool btn_down = (digitalRead(PIN_BTN_SPEED_DOWN) == LOW);

    /* 1. Sabit gorevli 3 butonu yazilimsal debouncing ile guncelle */
    GloveButtonManager_Update(&g_btn_mgr, now_ms, btn_mode, btn_up, btn_down);

    /* Iki hiz butonuna 1 sn birlikte basilirsa yeniden Tare kalibrasyonu baslat */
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
            Serial.println("Yeniden Tare kalibrasyonu baslatildi...");
        }
    }
    else
    {
        g_retare_armed = false;
    }

    /* 2. 100 Hz (10 ms) MPU-6050 okuma: ilk ~1 sn Tare, ardindan Adaptive-R Kalman */
    if ((uint32_t)(now_ms - g_last_imu_ms) >= IMU_SAMPLE_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_imu_ms) * 0.001f;
        g_last_imu_ms = now_ms;

        if (!g_imu_ok)
        {
            static uint32_t last_retry_ms = 0U;
            if ((uint32_t)(now_ms - last_retry_ms) >= 500U)
            {
                last_retry_ms = now_ms;
                i2c_bus_recover(PIN_IMU_SDA, PIN_IMU_SCL);
                Wire.begin(PIN_IMU_SDA, PIN_IMU_SCL, 400000U);
                g_imu_ok = mpu6050_init();
                if (g_imu_ok)
                {
                    GloveCalib_Init(&g_calib);
                    g_calib_start_ms = now_ms;
                    Serial.println("MPU-6050 OK (kurtarildi)");
                }
            }
#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
            /* Sensor hatasi: 250 ms hizli hata yanip sonme */
            if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 250U)
            {
                g_led_state = !g_led_state;
                set_calib_led(g_led_state);
                g_last_led_blink_ms = now_ms;
            }
#endif
            return;
        }

        MPU6050_Scaled imu;
        if (!mpu6050_read_scaled(&imu))
        {
            return;
        }
        remap_imu_to_glove_frame(&imu);

        if (!g_calib.completed)
        {
            GloveCalib_AddSample(&g_calib, imu.ax_g, imu.ay_g, imu.az_g, imu.gx_dps, imu.gy_dps);

#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
            /* Kalibrasyon sirasinda LED 80 ms hizli yanip soner */
            if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 80U)
            {
                g_led_state = !g_led_state;
                set_calib_led(g_led_state);
                g_last_led_blink_ms = now_ms;
            }
#endif

            if ((uint32_t)(now_ms - g_calib_start_ms) >= GLOVE_CALIB_DURATION_MS)
            {
                if (GloveCalib_Finalize(&g_calib))
                {
                    KalmanIMU_Reset(&g_kf_pitch, 0.0f);
                    KalmanIMU_Reset(&g_kf_roll, 0.0f);
                    set_calib_led(false);
                    Serial.println("Tare kalibrasyonu tamamlandi.");
                }
                else
                {
                    GloveCalib_Init(&g_calib);
                    g_calib_start_ms = now_ms;
                }
            }
            return;
        }

        float acc_pitch = 0.0f;
        float acc_roll = 0.0f;
        float accel_mag_g = sqrtf(imu.ax_g * imu.ax_g + imu.ay_g * imu.ay_g + imu.az_g * imu.az_g);

        KalmanIMU_ComputeAccelAngles(imu.ax_g, imu.ay_g, imu.az_g, &acc_pitch, &acc_roll);
        float rel_pitch = acc_pitch - g_calib.tare_pitch_deg;
        float rel_roll = acc_roll - g_calib.tare_roll_deg;
        float rate_pitch = imu.gy_dps - g_calib.gyro_bias_y_dps;
        float rate_roll = imu.gx_dps - g_calib.gyro_bias_x_dps;

        g_pitch_deg = KalmanIMU_UpdateAdaptive(&g_kf_pitch, rel_pitch, rate_pitch, accel_mag_g, dt_s);
        g_roll_deg = KalmanIMU_UpdateAdaptive(&g_kf_roll, rel_roll, rate_roll, accel_mag_g, dt_s);
    }

    /* 3. Kalibrasyon tamamlandiktan sonra 50 Hz (20 ms) 11-byte ESP-NOW paket yayini */
    if (g_calib.completed && g_espnow_ok &&
        (uint32_t)(now_ms - g_last_tx_ms) >= ESPNOW_TX_PERIOD_MS)
    {
        EspNowControlPacket_t pkt;
        g_last_tx_ms = now_ms;
        g_tx_seq += 1U;

        EspNowProtocol_Pack(&pkt, g_tx_seq, g_btn_mgr.current_mode,
                            GloveButtonManager_GetActiveSpeedPct(&g_btn_mgr),
                            g_pitch_deg, g_roll_deg,
                            GloveButtonManager_GetPacketFlags(&g_btn_mgr));
        esp_now_send(g_target_mac, (const uint8_t *)&pkt, sizeof(EspNowControlPacket_t));

#if defined(PIN_CALIB_LED) && (PIN_CALIB_LED >= 0)
        /* Normal yayinda 1000 ms kalp atisi */
        if ((uint32_t)(now_ms - g_last_led_blink_ms) >= 1000U)
        {
            g_led_state = !g_led_state;
            set_calib_led(g_led_state);
            g_last_led_blink_ms = now_ms;
        }
#endif
    }

#if GLOVE_SERIAL_TELEMETRY
    /* 4. USB Seri Monitor acikken 5 Hz canli yon/buton telemetrisi (pilde bloklamaz) */
    if (g_calib.completed && Serial &&
        (uint32_t)(now_ms - g_last_dbg_ms) >= GLOVE_SERIAL_PERIOD_MS)
    {
        g_last_dbg_ms = now_ms;

        const char *dir_str = "NOTR";
        bool fwd   = (g_pitch_deg > DEADZONE_PITCH_DEG);
        bool back  = (g_pitch_deg < -DEADZONE_PITCH_DEG);
        bool right = (g_roll_deg > DEADZONE_ROLL_DEG);
        bool left  = (g_roll_deg < -DEADZONE_ROLL_DEG);

        if (fwd && right)       { dir_str = "ILERI+SAG"; }
        else if (fwd && left)   { dir_str = "ILERI+SOL"; }
        else if (back && right) { dir_str = "GERI+SAG"; }
        else if (back && left)  { dir_str = "GERI+SOL"; }
        else if (fwd)           { dir_str = "ILERI"; }
        else if (back)          { dir_str = "GERI"; }
        else if (right)         { dir_str = "SAG"; }
        else if (left)          { dir_str = "SOL"; }

        Serial.printf("MOD:%u | HIZ:%3u%% | PITCH:%+6.1f | ROLL:%+6.1f | YON:%-9s | BTN[M:%d +:%d -:%d] | PKT:%u\r\n",
                      (unsigned)g_btn_mgr.current_mode,
                      (unsigned)GloveButtonManager_GetActiveSpeedPct(&g_btn_mgr),
                      (double)g_pitch_deg,
                      (double)g_roll_deg,
                      dir_str,
                      btn_mode ? 1 : 0,
                      btn_up ? 1 : 0,
                      btn_down ? 1 : 0,
                      (unsigned)g_tx_seq);
    }
#endif
}
