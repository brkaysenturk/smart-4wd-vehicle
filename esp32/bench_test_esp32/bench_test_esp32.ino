/**
 * ============================================================================
 * ESP32-WROOM-32 (CP2102, 38-PIN) MASAUSTU (BENCH) DONANIM DOGRULAMA SKETCHI
 * ============================================================================
 * Tekerlekler havadayken sirayla asagidaki bilesenleri test eder:
 *   1) Buzzer
 *   2) Sirali Cift SG90 Servo (On -> Arka, 10..170 derece)
 *   3) Cift HC-SR04 (30 ms ping-pong + 1k/2k bolucu dogrulamasi)
 *   4) Motor Ileri/Geri ve 2x LM393 Optik Enkoder (3.3V, FALLING kesme)
 *   5) ESP-NOW Paket Sayaci & I2C OLED
 * Seri Monitor: 115200 baud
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

enum BenchStage {
    BENCH_BUZZER = 0,
    BENCH_DUAL_SERVO_SWEEP,
    BENCH_DUAL_ULTRASONIC_READ,
    BENCH_MOTOR_AND_ENCODER,
    BENCH_ESPNOW_LINK_PING
};

static WheelOdometry_t g_odom;
static Median5Filter_t g_front_mf;
static Median5Filter_t g_rear_mf;
static UltrasonicKalman_t g_front_ukf;
static UltrasonicKalman_t g_rear_ukf;
static UltrasonicState_t g_front_st;
static UltrasonicState_t g_rear_st;

static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t g_rise_us[2] = {0U, 0U};
static volatile uint32_t g_pulse_us[2] = {0U, 0U};
static volatile bool g_new_echo[2] = {false, false};
static volatile bool g_wait_fall[2] = {false, false};
static volatile int8_t g_dir_sign[2] = {1, 1};
static uint32_t g_filt_enc_count[2] = {0U, 0U};
static volatile uint32_t g_last_enc_isr_us[2] = {0U, 0U};
static volatile bool g_enc_isr_seen[2] = {false, false};

static EspNowControlPacket_t g_rx_pkt;
static volatile bool g_rx_pending = false;

static constexpr uint8_t ENC_RING_SIZE = 16U;
struct EncEvt {
    uint32_t ts_us;
    int8_t dir;
};
static volatile EncEvt g_enc_ring[2][ENC_RING_SIZE];
static volatile uint8_t g_enc_head[2] = {0U, 0U};
static volatile uint8_t g_enc_tail[2] = {0U, 0U};

static BenchStage g_stage = BENCH_BUZZER;
static uint32_t g_stage_ms = 0U;
static uint32_t g_last_ping_ms = 0U;
static uint32_t g_last_log_ms = 0U;
static uint32_t g_last_ctrl_ms = 0U;
static uint32_t g_enow_pkts = 0U;
static uint8_t g_next_rear = 0U;
static bool g_oled_ok = false;
static float g_cur_servo_deg[2] = {(float)SERVO_ANGLE_CENTER_DEG, (float)SERVO_ANGLE_CENTER_DEG};
static uint8_t g_tgt_servo_deg[2] = {SERVO_ANGLE_CENTER_DEG, SERVO_ANGLE_CENTER_DEG};

static void pwm_attach_pin(uint8_t pin, uint8_t ch, uint32_t freq_hz, uint8_t res_bits)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcAttach(pin, freq_hz, res_bits);
#else
    ledcSetup(ch, freq_hz, res_bits);
    ledcAttachPin(pin, ch);
#endif
}

static void pwm_write_pin(uint8_t pin, uint8_t ch, uint32_t duty)
{
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)ch;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(ch, duty);
#endif
}

static constexpr uint8_t LEDC_CH_BUZZER = 4U;
static constexpr uint8_t BUZZER_PWM_RES_BITS = 8U;

static void set_buzzer(bool on)
{
#if BUZZER_IS_PASSIVE
    pwm_write_pin(PIN_BUZZER, LEDC_CH_BUZZER, on ? 128U : 0U);
#else
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
#endif
}

static bool oled_i2c_write(uint8_t addr7, const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    Wire.beginTransmission(addr7);
    Wire.write(data, len);
    return (Wire.endTransmission() == 0U);
}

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
    portENTER_CRITICAL(&g_mux);
    memcpy(&g_rx_pkt, data, sizeof(EspNowControlPacket_t));
    g_rx_pending = true;
    portEXIT_CRITICAL(&g_mux);
}

static void IRAM_ATTR echo_isr_common(uint8_t idx, uint8_t pin)
{
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    bool hi = (digitalRead(pin) == HIGH);
    portENTER_CRITICAL_ISR(&g_mux);
    if (hi)
    {
        g_rise_us[idx] = now_us;
        g_wait_fall[idx] = true;
    }
    else if (g_wait_fall[idx])
    {
        g_pulse_us[idx] = (uint32_t)(now_us - g_rise_us[idx]);
        g_new_echo[idx] = true;
        g_wait_fall[idx] = false;
    }
    portEXIT_CRITICAL_ISR(&g_mux);
}

void IRAM_ATTR isr_f_echo(void) { echo_isr_common(0U, PIN_FRONT_ECHO); }
void IRAM_ATTR isr_r_echo(void) { echo_isr_common(1U, PIN_REAR_ECHO); }

static void IRAM_ATTR enc_isr_common(uint8_t idx)
{
    uint32_t now_us = (uint32_t)esp_timer_get_time();
    int8_t dir = g_dir_sign[idx];
    portENTER_CRITICAL_ISR(&g_mux);
    if (g_enc_isr_seen[idx] && (uint32_t)(now_us - g_last_enc_isr_us[idx]) < ENC_MIN_PULSE_INTERVAL_US)
    {
        portEXIT_CRITICAL_ISR(&g_mux);
        return;
    }
    g_last_enc_isr_us[idx] = now_us;
    g_enc_isr_seen[idx] = true;
    uint8_t next = (uint8_t)((g_enc_head[idx] + 1U) % ENC_RING_SIZE);
    if (next != g_enc_tail[idx])
    {
        g_enc_ring[idx][g_enc_head[idx]].ts_us = now_us;
        g_enc_ring[idx][g_enc_head[idx]].dir = dir;
        g_enc_head[idx] = next;
    }
    portEXIT_CRITICAL_ISR(&g_mux);
}

void IRAM_ATTR isr_l_enc(void) { enc_isr_common(0U); }
void IRAM_ATTR isr_r_enc(void) { enc_isr_common(1U); }

static void write_servo_deg_f(uint8_t pin, uint8_t ch, float deg)
{
    if (deg < (float)SERVO_ANGLE_RIGHT_DEG) { deg = (float)SERVO_ANGLE_RIGHT_DEG; }
    if (deg > (float)SERVO_ANGLE_LEFT_DEG)  { deg = (float)SERVO_ANGLE_LEFT_DEG; }
    float us = (float)SERVO_MIN_PULSE_US + (deg * (float)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US)) / 180.0f;
    uint32_t duty = (uint32_t)(((uint64_t)(us + 0.5f) * 65535ULL) / 20000ULL);
    pwm_write_pin(pin, ch, duty);
}

static void step_servos_smooth(float dt_s)
{
    if (dt_s < 0.001f) { dt_s = 0.001f; }
    if (dt_s > 0.05f)  { dt_s = 0.05f; }
    float max_step = SERVO_SLEW_DEG_PER_SEC * dt_s;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        float tgt = (float)g_tgt_servo_deg[i];
        float diff = tgt - g_cur_servo_deg[i];
        if (diff > max_step)       { g_cur_servo_deg[i] += max_step; }
        else if (diff < -max_step) { g_cur_servo_deg[i] -= max_step; }
        else                       { g_cur_servo_deg[i] = tgt; }
    }
    write_servo_deg_f(PIN_FRONT_SERVO, 2U, g_cur_servo_deg[0]);
    write_servo_deg_f(PIN_REAR_SERVO,  3U, g_cur_servo_deg[1]);
}

static void set_motors(int16_t pwm_l, int16_t pwm_r)
{
    if (pwm_l > 0) { g_dir_sign[0] = 1; } else if (pwm_l < 0) { g_dir_sign[0] = -1; }
    if (pwm_r > 0) { g_dir_sign[1] = 1; } else if (pwm_r < 0) { g_dir_sign[1] = -1; }

    WheelOdometry_SetMotorActive(&g_odom, (pwm_l != 0), (pwm_r != 0));

    digitalWrite(PIN_MOTOR_L_IN1, (pwm_l > 0) ? HIGH : LOW);
    digitalWrite(PIN_MOTOR_L_IN2, (pwm_l < 0) ? HIGH : LOW);
    digitalWrite(PIN_MOTOR_R_IN1, (pwm_r > 0) ? HIGH : LOW);
    digitalWrite(PIN_MOTOR_R_IN2, (pwm_r < 0) ? HIGH : LOW);

    pwm_write_pin(PIN_MOTOR_L_PWM, 0U, (uint32_t)(pwm_l >= 0 ? pwm_l : -pwm_l));
    pwm_write_pin(PIN_MOTOR_R_PWM, 1U, (uint32_t)(pwm_r >= 0 ? pwm_r : -pwm_r));
}

static void trigger_us(uint8_t is_rear)
{
    uint8_t pin = is_rear ? PIN_REAR_TRIG : PIN_FRONT_TRIG;
    portENTER_CRITICAL(&g_mux);
    g_wait_fall[is_rear ? 1U : 0U] = false;
    portEXIT_CRITICAL(&g_mux);

    digitalWrite(pin, LOW);
    delayMicroseconds(2U);
    digitalWrite(pin, HIGH);
    delayMicroseconds(12U);
    digitalWrite(pin, LOW);
}

void setup(void)
{
    Serial.begin(115200);
    Serial.println("=== ESP32-WROOM-32 BENCH TEST BASLADI ===");

    pinMode(PIN_MOTOR_L_IN1, OUTPUT);
    pinMode(PIN_MOTOR_L_IN2, OUTPUT);
    pinMode(PIN_MOTOR_R_IN1, OUTPUT);
    pinMode(PIN_MOTOR_R_IN2, OUTPUT);

    pinMode(PIN_FRONT_TRIG, OUTPUT);
    pinMode(PIN_REAR_TRIG, OUTPUT);
    pinMode(PIN_FRONT_ECHO, INPUT);
    pinMode(PIN_REAR_ECHO, INPUT);
    pinMode(PIN_ENC_LEFT, INPUT);
    pinMode(PIN_ENC_RIGHT, INPUT);

#if BUZZER_IS_PASSIVE
    pwm_attach_pin(PIN_BUZZER, LEDC_CH_BUZZER, BUZZER_TONE_FREQ_HZ, BUZZER_PWM_RES_BITS);
#else
    pinMode(PIN_BUZZER, OUTPUT);
#endif
    set_buzzer(false);

    pwm_attach_pin(PIN_MOTOR_L_PWM, 0U, 1000U, 10U);
    pwm_attach_pin(PIN_MOTOR_R_PWM, 1U, 1000U, 10U);
    pwm_attach_pin(PIN_FRONT_SERVO, 2U, 50U, 16U);
    pwm_attach_pin(PIN_REAR_SERVO, 3U, 50U, 16U);

    set_motors(0, 0);
    g_cur_servo_deg[0] = (float)SERVO_ANGLE_CENTER_DEG;
    g_cur_servo_deg[1] = (float)SERVO_ANGLE_CENTER_DEG;
    g_tgt_servo_deg[0] = SERVO_ANGLE_CENTER_DEG;
    g_tgt_servo_deg[1] = SERVO_ANGLE_CENTER_DEG;
    write_servo_deg_f(PIN_FRONT_SERVO, 2U, g_cur_servo_deg[0]);
    write_servo_deg_f(PIN_REAR_SERVO,  3U, g_cur_servo_deg[1]);

    attachInterrupt(digitalPinToInterrupt(PIN_FRONT_ECHO), isr_f_echo, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_REAR_ECHO), isr_r_echo, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_LEFT), isr_l_enc, FALLING);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC_RIGHT), isr_r_enc, FALLING);

    delay(100U);
    Wire.begin(PIN_OLED_SDA, PIN_OLED_SCL, 400000U);
    g_oled_ok = OLED_Init(oled_i2c_write, nullptr);
    if (!g_oled_ok)
    {
        Wire.setClock(100000U);
        delay(50U);
        g_oled_ok = OLED_Init(oled_i2c_write, nullptr);
    }
    if (g_oled_ok)
    {
        OLED_Clear();
        OLED_DrawString(0U, 0U, "BENCH TEST READY");
        OLED_DrawString(0U, 2U, "ESP-NOW KANAL 1");
        OLED_UpdateScreen(oled_i2c_write, nullptr);
    }
    Serial.println(g_oled_ok ? "OLED OK" : "OLED BULUNAMADI!");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    Serial.print("ESP-NOW Kanal: ");
    Serial.print(ESPNOW_CHANNEL);
    Serial.print(" | MAC: ");
    Serial.println(WiFi.macAddress());
    if (esp_now_init() == ESP_OK)
    {
        esp_now_register_recv_cb(on_espnow_recv);
    }

    UltrasonicPipeline_Init(&g_front_mf, &g_front_ukf, 100.0f);
    UltrasonicPipeline_Init(&g_rear_mf, &g_rear_ukf, 100.0f);
    WheelOdometry_Init(&g_odom);
    WheelOdometry_SetMotorActive(&g_odom, false, false);

    uint32_t now_ms = millis();
    g_stage_ms = now_ms;
    g_last_ping_ms = now_ms;
    g_last_log_ms = now_ms;
    g_last_ctrl_ms = now_ms;
}

void loop(void)
{
    uint32_t now_ms = millis();

    EspNowControlPacket_t pkt;
    bool has_pkt = false;
    portENTER_CRITICAL(&g_mux);
    if (g_rx_pending)
    {
        pkt = g_rx_pkt;
        g_rx_pending = false;
        has_pkt = true;
    }
    portEXIT_CRITICAL(&g_mux);
    if (has_pkt && EspNowProtocol_Validate(&pkt))
    {
        g_enow_pkts += 1U;
    }

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        while (true)
        {
            uint32_t ts = 0U;
            int8_t dir = 1;
            bool ok = false;
            portENTER_CRITICAL(&g_mux);
            if (g_enc_tail[i] != g_enc_head[i])
            {
                ts = g_enc_ring[i][g_enc_tail[i]].ts_us;
                dir = g_enc_ring[i][g_enc_tail[i]].dir;
                g_enc_tail[i] = (uint8_t)((g_enc_tail[i] + 1U) % ENC_RING_SIZE);
                ok = true;
            }
            portEXIT_CRITICAL(&g_mux);
            if (!ok) { break; }
            if (WheelOdometry_OnPulseISR(&g_odom, (i == 1U), dir, ts))
            {
                g_filt_enc_count[i] += 1U;
            }
        }
    }

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        uint32_t p_us = 0U;
        bool got = false;
        portENTER_CRITICAL(&g_mux);
        if (g_new_echo[i])
        {
            p_us = g_pulse_us[i];
            g_new_echo[i] = false;
            got = true;
        }
        portEXIT_CRITICAL(&g_mux);
        if (got)
        {
            float raw_cm = (float)p_us * 0.01715f;
            if (i == 0U)
            {
                UltrasonicPipeline_Step(&g_front_mf, &g_front_ukf, raw_cm, 0.06f, &g_front_st);
            }
            else
            {
                UltrasonicPipeline_Step(&g_rear_mf, &g_rear_ukf, raw_cm, 0.06f, &g_rear_st);
            }
        }
    }

    if ((uint32_t)(now_ms - g_last_ping_ms) >= ULTRASONIC_PINGPONG_MS)
    {
        g_last_ping_ms = now_ms;
        trigger_us(g_next_rear);
        g_next_rear = g_next_rear ? 0U : 1U;
    }

    if ((uint32_t)(now_ms - g_last_ctrl_ms) >= CONTROL_LOOP_PERIOD_MS)
    {
        float dt_s = (float)(now_ms - g_last_ctrl_ms) * 0.001f;
        g_last_ctrl_ms = now_ms;
        WheelOdometry_Update(&g_odom, dt_s);
        step_servos_smooth(dt_s);
    }

    uint32_t elapsed = (uint32_t)(now_ms - g_stage_ms);
    switch (g_stage)
    {
        case BENCH_BUZZER:
            set_buzzer(elapsed < 180U);
            if (elapsed >= 800U)
            {
                set_buzzer(false);
                g_stage = BENCH_DUAL_SERVO_SWEEP;
                g_stage_ms = now_ms;
                Serial.println("[TEST 2] Sirali Cift SG90 Servo (10..170 deg)...");
            }
            break;

        case BENCH_DUAL_SERVO_SWEEP:
            if (elapsed < 1100U)      { g_tgt_servo_deg[0] = SERVO_ANGLE_RIGHT_DEG;  g_tgt_servo_deg[1] = SERVO_ANGLE_CENTER_DEG; }
            else if (elapsed < 3200U) { g_tgt_servo_deg[0] = SERVO_ANGLE_LEFT_DEG;   g_tgt_servo_deg[1] = SERVO_ANGLE_CENTER_DEG; }
            else if (elapsed < 4300U) { g_tgt_servo_deg[0] = SERVO_ANGLE_CENTER_DEG; g_tgt_servo_deg[1] = SERVO_ANGLE_CENTER_DEG; }
            else if (elapsed < 5400U) { g_tgt_servo_deg[0] = SERVO_ANGLE_CENTER_DEG; g_tgt_servo_deg[1] = SERVO_ANGLE_RIGHT_DEG; }
            else if (elapsed < 7500U) { g_tgt_servo_deg[0] = SERVO_ANGLE_CENTER_DEG; g_tgt_servo_deg[1] = SERVO_ANGLE_LEFT_DEG; }
            else                      { g_tgt_servo_deg[0] = SERVO_ANGLE_CENTER_DEG; g_tgt_servo_deg[1] = SERVO_ANGLE_CENTER_DEG; }
            if (elapsed >= 8700U)
            {
                g_stage = BENCH_DUAL_ULTRASONIC_READ;
                g_stage_ms = now_ms;
                Serial.println("[TEST 3] Cift HC-SR04 (30 ms Ping-Pong)...");
            }
            break;

        case BENCH_DUAL_ULTRASONIC_READ:
            if (elapsed >= 2500U)
            {
                g_stage = BENCH_MOTOR_AND_ENCODER;
                g_stage_ms = now_ms;
                Serial.println("[TEST 4] Motor Ileri/Geri ve 2x LM393 Enkoder...");
            }
            break;

        case BENCH_MOTOR_AND_ENCODER:
            if (elapsed < 1000U)
            {
                set_motors((int16_t)MIN_PWM, (int16_t)MIN_PWM);
            }
            else if (elapsed < 2000U)
            {
                set_motors((int16_t)(-(int16_t)MIN_PWM), (int16_t)(-(int16_t)MIN_PWM));
            }
            else
            {
                set_motors(0, 0);
                g_stage = BENCH_ESPNOW_LINK_PING;
                g_stage_ms = now_ms;
                Serial.println("[TEST 5] Surekli Sensor + ESP-NOW Izleme Modu (Enkoder titresim kilidi aktif)");
            }
            break;

        case BENCH_ESPNOW_LINK_PING:
            set_motors(0, 0);
            break;
    }

    if ((uint32_t)(now_ms - g_last_log_ms) >= 500U)
    {
        g_last_log_ms = now_ms;
        Serial.print("ON:");
        Serial.print((int32_t)g_front_st.filtered_cm);
        Serial.print("cm | ARK:");
        Serial.print((int32_t)g_rear_st.filtered_cm);
        Serial.print("cm | ENC L/R:");
        Serial.print(g_filt_enc_count[0]);
        Serial.print("/");
        Serial.print(g_filt_enc_count[1]);
        Serial.print(" | HIZ:");
        Serial.print((int32_t)g_odom.vehicle_speed_cms);
        Serial.print("cm/s | ENOW_PKT:");
        Serial.println(g_enow_pkts);
    }
}
