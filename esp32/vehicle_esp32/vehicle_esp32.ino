/**
 * ============================================================================
 * ESP32-WROOM-32 (CP2102, 38-PIN) AKILLI OTONOM 4WD ARAC - ALICI DUGUMU
 * ============================================================================
 * Haberlesme: ESP-NOW (2.4 GHz, Kanal 1, 11-byte packed CRC-8 paket)
 *             Baglantisiz ~1-3 ms gecikme; menzilden cikinca aninda toparlar.
 * Kontrol   : 100 Hz odometri, cift yonlu PD ADAS, 4 mod FSM, 500 ms failsafe
 * Sensorler : 2x HC-SR04 (30 ms ping-pong), 2x SG90, 2x LM393, I2C OLED
 * Ek Kutuphane GEREKMEZ (yalnizca Arduino-ESP32 v2.x / v3.x yerlesik cekirdegi).
 * ============================================================================
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <string.h>

#include "pins_vehicle.h"

extern "C" {
#include "src/common/config.h"
#include "src/common/espnow_protocol.h"
#include "src/common/ultrasonic_filter.h"
#include "src/common/wheel_odometry.h"
#include "src/common/drive_control.h"
#include "src/common/oled_ssd1306.h"
}

/* Arduino-ESP32 v2.x ve v3.x LEDC uyumluluk yardimcilari */
static constexpr uint32_t MOTOR_PWM_FREQ_HZ   = 1000U;
static constexpr uint8_t  MOTOR_PWM_RES_BITS  = 10U;
static constexpr uint32_t SERVO_PWM_FREQ_HZ   = 50U;
static constexpr uint8_t  SERVO_PWM_RES_BITS  = 16U;
static constexpr uint8_t  BUZZER_PWM_RES_BITS = 8U;

static constexpr uint8_t LEDC_CH_MOTOR_L      = 0U;
static constexpr uint8_t LEDC_CH_MOTOR_R      = 1U;
static constexpr uint8_t LEDC_CH_SERVO_FRONT  = 2U;
static constexpr uint8_t LEDC_CH_SERVO_REAR   = 3U;
static constexpr uint8_t LEDC_CH_BUZZER       = 4U; /* Timer 2: motor/servo frekansindan bagimsiz */

static void pwm_attach_pin(uint8_t pin, uint8_t channel, uint32_t freq_hz, uint8_t res_bits)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcAttach(pin, freq_hz, res_bits);
#else
    ledcSetup(channel, freq_hz, res_bits);
    ledcAttachPin(pin, channel);
#endif
}

static void pwm_write_pin(uint8_t pin, uint8_t channel, uint32_t duty)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}

/* Global sistem durumlari */
static Median5Filter_t g_front_median;
static Median5Filter_t g_rear_median;
static UltrasonicKalman_t g_front_ukf;
static UltrasonicKalman_t g_rear_ukf;
static UltrasonicState_t g_front_us_state;
static UltrasonicState_t g_rear_us_state;
static WheelOdometry_t g_odom;
static VehicleFSM_t g_fsm;
static VehicleCommandOutput_t g_cmd_out;

/* ISR ve ESP-NOW geri cagrim senkronizasyon kilidi */
static portMUX_TYPE g_isr_mux = portMUX_INITIALIZER_UNLOCKED;

/* ESP-NOW gelen paket tamponu (Wi-Fi gorevinden loop() icine guvenli aktarim) */
static EspNowControlPacket_t g_rx_pkt;
static volatile bool g_rx_pending = false;

/* Cift HC-SR04 Echo yakalama (0: On, 1: Arka) */
static volatile uint32_t g_ic_rise_us[2] = {0U, 0U};
static volatile uint32_t g_ic_pulse_us[2] = {0U, 0U};
static volatile bool g_ic_new_sample[2] = {false, false};
static volatile bool g_ic_waiting_falling[2] = {false, false};

/* 2x LM393 Enkoder ISR halka tamponlari (main loop icinde islenir) */
static constexpr uint8_t ENC_RING_SIZE = 16U;
struct EncEvent {
    uint32_t ts_us;
    int8_t dir;
};
static volatile EncEvent g_enc_ring[2][ENC_RING_SIZE];
static volatile uint8_t g_enc_head[2] = {0U, 0U};
static volatile uint8_t g_enc_tail[2] = {0U, 0U};
static volatile uint32_t g_last_enc_isr_us[2] = {0U, 0U};
static volatile bool g_enc_isr_seen[2] = {false, false};
static volatile int8_t g_dir_sign_left = 1;
static volatile int8_t g_dir_sign_right = 1;

static uint32_t g_last_pingpong_ms = 0U;
static uint8_t g_pingpong_next_rear = 0U;
static uint32_t g_last_us_trig_ms[2] = {0U, 0U};
static uint32_t g_last_us_sample_ms[2] = {0U, 0U};
static uint32_t g_servo_settle_until_ms[2] = {0U, 0U};
static bool g_us_echo_pending[2] = {false, false};
static uint8_t g_prev_servo_deg[2] = {SERVO_ANGLE_CENTER_DEG, SERVO_ANGLE_CENTER_DEG};
static float g_cur_servo_deg[2] = {(float)SERVO_ANGLE_CENTER_DEG, (float)SERVO_ANGLE_CENTER_DEG};

static uint32_t g_last_ctrl_ms = 0U;
static uint32_t g_last_oled_ms = 0U;
static bool g_oled_ok = false;

static float clampf_app(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

/* I2C OLED yazma geri cagrimi (Arduino Wire) */
static bool esp32_oled_i2c_write(uint8_t addr7, const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    Wire.beginTransmission(addr7);
    Wire.write(data, len);
    return (Wire.endTransmission() == 0U);
}

/* ESP-NOW alim geri cagrimi (Arduino-ESP32 v2.x ve v3.x uyumlu) */
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    (void)info;
#else
static void on_espnow_recv(const uint8_t *mac, const uint8_t *data, int len)
{
    (void)mac;
#endif
    if (data == nullptr || len != (int)sizeof(EspNowControlPacket_t))
    {
        return;
    }
    portENTER_CRITICAL(&g_isr_mux);
    memcpy(&g_rx_pkt, data, sizeof(EspNowControlPacket_t));
    g_rx_pending = true;
    portEXIT_CRITICAL(&g_isr_mux);
}

/* IRAM_ATTR kesme rutinleri */
static void IRAM_ATTR handle_echo_isr(uint8_t idx, uint8_t pin)
{
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    bool is_high = (digitalRead(pin) == HIGH);

    portENTER_CRITICAL_ISR(&g_isr_mux);
    if (is_high)
    {
        g_ic_rise_us[idx] = now_us;
        g_ic_waiting_falling[idx] = true;
    }
    else if (g_ic_waiting_falling[idx])
    {
        g_ic_pulse_us[idx] = (uint32_t)(now_us - g_ic_rise_us[idx]);
        g_ic_new_sample[idx] = true;
        g_ic_waiting_falling[idx] = false;
    }
    portEXIT_CRITICAL_ISR(&g_isr_mux);
}

void IRAM_ATTR isr_front_echo(void)
{
    handle_echo_isr(0U, PIN_FRONT_ECHO);
}

void IRAM_ATTR isr_rear_echo(void)
{
    handle_echo_isr(1U, PIN_REAR_ECHO);
}

static void IRAM_ATTR handle_enc_isr(uint8_t idx)
{
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    int8_t dir = (idx == 0U) ? g_dir_sign_left : g_dir_sign_right;

    portENTER_CRITICAL_ISR(&g_isr_mux);
    if (g_enc_isr_seen[idx] && (uint32_t)(now_us - g_last_enc_isr_us[idx]) < ENC_MIN_PULSE_INTERVAL_US)
    {
        portEXIT_CRITICAL_ISR(&g_isr_mux);
        return;
    }
    g_last_enc_isr_us[idx] = now_us;
    g_enc_isr_seen[idx] = true;
    uint8_t next_head = (uint8_t)((g_enc_head[idx] + 1U) % ENC_RING_SIZE);
    if (next_head != g_enc_tail[idx])
    {
        g_enc_ring[idx][g_enc_head[idx]].ts_us = now_us;
        g_enc_ring[idx][g_enc_head[idx]].dir = dir;
        g_enc_head[idx] = next_head;
    }
    portEXIT_CRITICAL_ISR(&g_isr_mux);
}

void IRAM_ATTR isr_enc_left(void)
{
    handle_enc_isr(0U);
}

void IRAM_ATTR isr_enc_right(void)
{
    handle_enc_isr(1U);
}

static void drain_encoder_rings(void)
{
    for (uint8_t idx = 0U; idx < 2U; ++idx)
    {
        while (true)
        {
            uint32_t ts_us = 0U;
            int8_t dir = 1;
            bool has_item = false;

            portENTER_CRITICAL(&g_isr_mux);
            if (g_enc_tail[idx] != g_enc_head[idx])
            {
                ts_us = g_enc_ring[idx][g_enc_tail[idx]].ts_us;
                dir = g_enc_ring[idx][g_enc_tail[idx]].dir;
                g_enc_tail[idx] = (uint8_t)((g_enc_tail[idx] + 1U) % ENC_RING_SIZE);
                has_item = true;
            }
            portEXIT_CRITICAL(&g_isr_mux);

            if (!has_item)
            {
                break;
            }
            WheelOdometry_OnPulseISR(&g_odom, (idx == 1U), dir, ts_us);
        }
    }
}

static void apply_motor_pwm(int16_t pwm_left, int16_t pwm_right, bool active_brake)
{
    if (pwm_left > 0) { g_dir_sign_left = 1; }
    else if (pwm_left < 0) { g_dir_sign_left = -1; }

    if (pwm_right > 0) { g_dir_sign_right = 1; }
    else if (pwm_right < 0) { g_dir_sign_right = -1; }

    WheelOdometry_SetMotorActive(&g_odom, (pwm_left != 0), (pwm_right != 0));

    uint16_t mag_l = (pwm_left >= 0) ? (uint16_t)pwm_left : (uint16_t)(-pwm_left);
    uint16_t mag_r = (pwm_right >= 0) ? (uint16_t)pwm_right : (uint16_t)(-pwm_right);
    if (mag_l > PWM_TIMER_PERIOD) { mag_l = PWM_TIMER_PERIOD; }
    if (mag_r > PWM_TIMER_PERIOD) { mag_r = PWM_TIMER_PERIOD; }

    if (pwm_left > 0)
    {
        digitalWrite(PIN_MOTOR_L_IN1, HIGH);
        digitalWrite(PIN_MOTOR_L_IN2, LOW);
    }
    else if (pwm_left < 0)
    {
        digitalWrite(PIN_MOTOR_L_IN1, LOW);
        digitalWrite(PIN_MOTOR_L_IN2, HIGH);
    }
    else if (active_brake)
    {
        /* TB6612FNG Short-Brake (IN1=HIGH, IN2=HIGH) */
        digitalWrite(PIN_MOTOR_L_IN1, HIGH);
        digitalWrite(PIN_MOTOR_L_IN2, HIGH);
    }
    else
    {
        digitalWrite(PIN_MOTOR_L_IN1, LOW);
        digitalWrite(PIN_MOTOR_L_IN2, LOW);
    }

    if (pwm_right > 0)
    {
        digitalWrite(PIN_MOTOR_R_IN1, HIGH);
        digitalWrite(PIN_MOTOR_R_IN2, LOW);
    }
    else if (pwm_right < 0)
    {
        digitalWrite(PIN_MOTOR_R_IN1, LOW);
        digitalWrite(PIN_MOTOR_R_IN2, HIGH);
    }
    else if (active_brake)
    {
        digitalWrite(PIN_MOTOR_R_IN1, HIGH);
        digitalWrite(PIN_MOTOR_R_IN2, HIGH);
    }
    else
    {
        digitalWrite(PIN_MOTOR_R_IN1, LOW);
        digitalWrite(PIN_MOTOR_R_IN2, LOW);
    }

    pwm_write_pin(PIN_MOTOR_L_PWM, LEDC_CH_MOTOR_L, mag_l);
    pwm_write_pin(PIN_MOTOR_R_PWM, LEDC_CH_MOTOR_R, mag_r);
}

static void write_servo_angle_f(uint8_t pin, uint8_t ch, float angle_deg)
{
    angle_deg = clampf_app(angle_deg, (float)SERVO_ANGLE_RIGHT_DEG, (float)SERVO_ANGLE_LEFT_DEG);
    float pulse_us = (float)SERVO_MIN_PULSE_US
                     + (angle_deg * (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180.0f;
    uint32_t duty = (uint32_t)(((uint64_t)(pulse_us + 0.5f) * 65535ULL) / 20000ULL);
    pwm_write_pin(pin, ch, duty);
}

static void apply_dual_servos_smooth(uint8_t front_target_deg, uint8_t rear_target_deg, float dt_s)
{
    float targets[2] = {
        clampf_app((float)front_target_deg, (float)SERVO_ANGLE_RIGHT_DEG, (float)SERVO_ANGLE_LEFT_DEG),
        clampf_app((float)rear_target_deg,  (float)SERVO_ANGLE_RIGHT_DEG, (float)SERVO_ANGLE_LEFT_DEG)
    };
    float max_step = SERVO_SLEW_DEG_PER_SEC * clampf_app(dt_s, 0.001f, 0.05f);

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        float diff = targets[i] - g_cur_servo_deg[i];
        if (diff > max_step)
        {
            g_cur_servo_deg[i] += max_step;
        }
        else if (diff < -max_step)
        {
            g_cur_servo_deg[i] -= max_step;
        }
        else
        {
            g_cur_servo_deg[i] = targets[i];
        }
    }

    write_servo_angle_f(PIN_FRONT_SERVO, LEDC_CH_SERVO_FRONT, g_cur_servo_deg[0]);
    write_servo_angle_f(PIN_REAR_SERVO,  LEDC_CH_SERVO_REAR,  g_cur_servo_deg[1]);
}

static void set_buzzer(bool on)
{
#if BUZZER_IS_PASSIVE
    pwm_write_pin(PIN_BUZZER, LEDC_CH_BUZZER, on ? 128U : 0U);
#else
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
#endif
}

static void trigger_hcsr04_channel(uint8_t is_rear, uint32_t now_ms)
{
    uint8_t idx = (is_rear != 0U) ? 1U : 0U;
    uint8_t trig_pin = (idx == 0U) ? PIN_FRONT_TRIG : PIN_REAR_TRIG;

    g_last_us_trig_ms[idx] = now_ms;
    g_us_echo_pending[idx] = true;

    portENTER_CRITICAL(&g_isr_mux);
    g_ic_waiting_falling[idx] = false;
    portEXIT_CRITICAL(&g_isr_mux);

    digitalWrite(trig_pin, LOW);
    delayMicroseconds(2U);
    digitalWrite(trig_pin, HIGH);
    delayMicroseconds(12U);
    digitalWrite(trig_pin, LOW);
}

static void handle_servo_change(uint8_t idx, uint8_t new_deg, uint32_t now_ms,
                                Median5Filter_t *mf, UltrasonicKalman_t *ukf,
                                UltrasonicState_t *st)
{
    if (new_deg != g_prev_servo_deg[idx])
    {
        float delta_f = (float)new_deg - g_cur_servo_deg[idx];
        float abs_delta_f = (delta_f >= 0.0f) ? delta_f : -delta_f;
        uint32_t travel_ms = (uint32_t)((abs_delta_f * 1000.0f) / SERVO_SLEW_DEG_PER_SEC + 0.5f);
        g_servo_settle_until_ms[idx] = now_ms + 150U + travel_ms;
        g_prev_servo_deg[idx] = new_deg;
        UltrasonicPipeline_Invalidate(mf, ukf);

        if (st != nullptr)
        {
            st->raw_cm = US_MAX_VALID_CM;
            st->median_cm = US_MAX_VALID_CM;
            st->filtered_cm = US_MAX_VALID_CM;
            st->approach_speed_cms = 0.0f;
            st->measurement_valid = false;
        }

        portENTER_CRITICAL(&g_isr_mux);
        g_ic_new_sample[idx] = false;
        g_ic_waiting_falling[idx] = false;
        portEXIT_CRITICAL(&g_isr_mux);
        g_us_echo_pending[idx] = false;
    }
}

static void process_ultrasonic_channel(uint8_t idx, uint32_t now_ms,
                                       Median5Filter_t *mf, UltrasonicKalman_t *ukf,
                                       UltrasonicState_t *st)
{
    bool settled = ((int32_t)(now_ms - g_servo_settle_until_ms[idx]) >= 0);
    bool got_sample = false;
    uint32_t pulse_us = 0U;

    portENTER_CRITICAL(&g_isr_mux);
    if (g_ic_new_sample[idx])
    {
        pulse_us = g_ic_pulse_us[idx];
        g_ic_new_sample[idx] = false;
        got_sample = true;
    }
    portEXIT_CRITICAL(&g_isr_mux);

    if (got_sample)
    {
        g_us_echo_pending[idx] = false;
        if (settled)
        {
            float dt_us_s = clampf_app((float)(now_ms - g_last_us_sample_ms[idx]) * 0.001f,
                                       0.02f, 0.50f);
            float raw_cm = (float)pulse_us * 0.01715f;
            g_last_us_sample_ms[idx] = now_ms;
            UltrasonicPipeline_Step(mf, ukf, raw_cm, dt_us_s, st);
        }
    }
    else if (g_us_echo_pending[idx] &&
             (uint32_t)(now_ms - g_last_us_trig_ms[idx]) >= US_ECHO_TIMEOUT_MS)
    {
        g_us_echo_pending[idx] = false;
        if (settled)
        {
            float dt_us_s = clampf_app((float)(now_ms - g_last_us_sample_ms[idx]) * 0.001f,
                                       0.02f, 0.50f);
            g_last_us_sample_ms[idx] = now_ms;
            UltrasonicPipeline_Step(mf, ukf, US_MAX_VALID_CM + 10.0f, dt_us_s, st);
        }
    }
}

void setup(void)
{
    Serial.begin(115200);

    /* Motor yon pinleri */
    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

    /* Ultrasonik Trig / Echo pinleri */
    pinMode(PIN_FRONT_TRIG, OUTPUT);
    pinMode(PIN_REAR_TRIG, OUTPUT);
    digitalWrite(PIN_FRONT_TRIG, LOW);
    digitalWrite(PIN_REAR_TRIG, LOW);
    pinMode(PIN_FRONT_ECHO, INPUT);
    pinMode(PIN_REAR_ECHO, INPUT);

    /* LM393 Optik Enkoder pinleri */
    pinMode(PIN_ENC_LEFT, INPUT);
    pinMode(PIN_ENC_RIGHT, INPUT);

    /* Buzzer pini (Park, Fren ve Geri Vites LED'leri kullanilmiyor) */
#if BUZZER_IS_PASSIVE
    pwm_attach_pin(PIN_BUZZER, LEDC_CH_BUZZER, BUZZER_TONE_FREQ_HZ, BUZZER_PWM_RES_BITS);
#else
    pinMode(PIN_BUZZER, OUTPUT);
#endif
    set_buzzer(false);

    /* LEDC PWM kanallari (Motor 1 kHz 10-bit, Servo 50 Hz 16-bit) */
    pwm_attach_pin(PIN_MOTOR_L_PWM, LEDC_CH_MOTOR_L, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
    pwm_attach_pin(PIN_MOTOR_R_PWM, LEDC_CH_MOTOR_R, MOTOR_PWM_FREQ_HZ, MOTOR_PWM_RES_BITS);
    pwm_attach_pin(PIN_FRONT_SERVO, LEDC_CH_SERVO_FRONT, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);
    pwm_attach_pin(PIN_REAR_SERVO, LEDC_CH_SERVO_REAR, SERVO_PWM_FREQ_HZ, SERVO_PWM_RES_BITS);

    apply_motor_pwm(0, 0, false);
    g_cur_servo_deg[0] = (float)SERVO_ANGLE_CENTER_DEG;
    g_cur_servo_deg[1] = (float)SERVO_ANGLE_CENTER_DEG;
    write_servo_angle_f(PIN_FRONT_SERVO, LEDC_CH_SERVO_FRONT, g_cur_servo_deg[0]);
    write_servo_angle_f(PIN_REAR_SERVO,  LEDC_CH_SERVO_REAR,  g_cur_servo_deg[1]);

    /* Harici kesmeler: Echo (CHANGE) ve LM393 Enkoder (FALLING) */
    attachInterrupt(digitalPinToInterrupt(PIN_FRONT_ECHO), isr_front_echo, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_REAR_ECHO), isr_rear_echo, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT), isr_enc_left, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), isr_enc_right, FALLING);

    /* I2C OLED (acilis beklemesi + 400 kHz, basarisizsa 100 kHz yedek) */
    delay(100U);
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000U);
    g_oled_ok = OLED_Init(esp32_oled_i2c_write, nullptr);
    if (!g_oled_ok)
    {
        Wire.setClock(100000U);
        delay(50U);
        g_oled_ok = OLED_Init(esp32_oled_i2c_write, nullptr);
    }

    /* ESP-NOW Alici Baslatma (Sabit Kanal 1) */
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);

    Serial.print("ESP-NOW Arac Hazir - Kanal: ");
    Serial.print(ESPNOW_CHANNEL);
    Serial.print(" | MAC: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK)
    {
        Serial.println("HATA: esp_now_init basarisiz!");
    }
    else
    {
        esp_now_register_recv_cb(on_espnow_recv);
    }

    /* Kontrol ve filtre yapilarini baslat */
    uint32_t now_ms = millis();
    UltrasonicPipeline_Init(&g_front_median, &g_front_ukf, 100.0f);
    UltrasonicPipeline_Init(&g_rear_median, &g_rear_ukf, 100.0f);
    g_front_us_state = {100.0f, 100.0f, 100.0f, 0.0f, false};
    g_rear_us_state = {100.0f, 100.0f, 100.0f, 0.0f, false};

    WheelOdometry_Init(&g_odom);
    WheelOdometry_SetMotorActive(&g_odom, false, false);
    VehicleFSM_Init(&g_fsm, now_ms);
    g_last_pingpong_ms = now_ms;
    g_last_us_trig_ms[0] = now_ms;
    g_last_us_trig_ms[1] = now_ms;
    g_last_us_sample_ms[0] = now_ms;
    g_last_us_sample_ms[1] = now_ms;
    g_servo_settle_until_ms[0] = now_ms;
    g_servo_settle_until_ms[1] = now_ms;
    g_last_ctrl_ms = now_ms;
    g_last_oled_ms = now_ms;
}

void loop(void)
{
    uint32_t now_ms = millis();

    /* 1. ESP-NOW ile gelen son kontrol paketini guvenli bolgeden al ve isle */
    EspNowControlPacket_t rx_copy;
    bool has_pkt = false;
    portENTER_CRITICAL(&g_isr_mux);
    if (g_rx_pending)
    {
        rx_copy = g_rx_pkt;
        g_rx_pending = false;
        has_pkt = true;
    }
    portEXIT_CRITICAL(&g_isr_mux);
    if (has_pkt)
    {
        VehicleFSM_OnEspNowPacket(&g_fsm, &rx_copy, now_ms);
    }

    /* 2. LM393 optik enkoder ISR halka tamponlarini bosalt */
    drain_encoder_rings();

    /* 3. On ve Arka HC-SR04 ornekleri + acik alan timeout isleme */
    process_ultrasonic_channel(0U, now_ms, &g_front_median, &g_front_ukf, &g_front_us_state);
    process_ultrasonic_channel(1U, now_ms, &g_rear_median, &g_rear_ukf, &g_rear_us_state);

    /* 4. Sirali (Ping-Pong) HC-SR04 tetikleme (30 ms arayla On <-> Arka) */
    if ((uint32_t)(now_ms - g_last_pingpong_ms) >= ULTRASONIC_PINGPONG_MS)
    {
        g_last_pingpong_ms = now_ms;
        trigger_hcsr04_channel(g_pingpong_next_rear, now_ms);
        g_pingpong_next_rear = (g_pingpong_next_rear == 0U) ? 1U : 0U;
    }

    /* 5. 100 Hz (10 ms) Odometri, Cift Yonlu ADAS, Durum Makinesi + OLED sayfa gonderimi */
    if ((uint32_t)(now_ms - g_last_ctrl_ms) >= CONTROL_LOOP_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_ctrl_ms) * 0.001f;
        g_last_ctrl_ms = now_ms;

        WheelOdometry_Update(&g_odom, dt_s);
        VehicleFSM_Update(&g_fsm, now_ms, dt_s,
                          g_front_us_state.filtered_cm, g_front_us_state.approach_speed_cms,
                          g_rear_us_state.filtered_cm, g_rear_us_state.approach_speed_cms,
                          &g_odom, true, &g_cmd_out);

        handle_servo_change(0U, g_cmd_out.front_servo_angle_deg, now_ms,
                            &g_front_median, &g_front_ukf, &g_front_us_state);
        handle_servo_change(1U, g_cmd_out.rear_servo_angle_deg, now_ms,
                            &g_rear_median, &g_rear_ukf, &g_rear_us_state);

        apply_motor_pwm(g_cmd_out.pwm_left, g_cmd_out.pwm_right, g_cmd_out.emergency_brake);
        apply_dual_servos_smooth(g_cmd_out.front_servo_angle_deg, g_cmd_out.rear_servo_angle_deg, dt_s);
        set_buzzer(g_cmd_out.buzzer_on);

        if (g_oled_ok)
        {
            OLED_FlushNextPage(esp32_oled_i2c_write, nullptr);
        }
    }

    /* 6. Kokpit OLED tampon hazirlama (onceki 8 sayfanin yazimi bitmeden sifirlamaz) */
    if (g_oled_ok && !OLED_IsFlushBusy() &&
        (uint32_t)(now_ms - g_last_oled_ms) >= OLED_REFRESH_PERIOD_MS)
    {
        bool link_conn = (g_fsm.sys_state == SYS_RUNNING);
        g_last_oled_ms = now_ms;
        OLED_PrepareCockpit(&g_cmd_out,
                            g_front_us_state.filtered_cm, g_rear_us_state.filtered_cm,
                            link_conn, g_fsm.last_rx_seq);
    }
}
