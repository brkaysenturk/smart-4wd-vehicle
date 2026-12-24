#ifndef SMART_4WD_ESP32_PINS_VEHICLE_H
#define SMART_4WD_ESP32_PINS_VEHICLE_H

/*
 * ============================================================================
 * ARAC DUGUMU - ESP32-WROOM-32 (CP2102, 38-PIN TYPE-C, DAHILI PCB ANTENLI)
 * PIN HARITASI (17 GUVENLI GPIO - STRAPPING/FLASH PINLERI 0,1,3,6-11,12 BOS)
 * ============================================================================
 * KRITIK DONANIM UYARILARI:
 *  1) HC-SR04 ECHO pinleri (GPIO 34, 35) 5V toleransli DEGILDIR! Her iki ECHO
 *     hattinda mutlaka 1 kOhm (seri) + 2 kOhm (GND) gerilim bolucu kullanin.
 *  2) LM393 optik enkoder modullerini (GPIO 36, 39) 3.3V ile besleyin.
 *  3) TB6612FNG kullaniyorsaniz STBY pinini dogrudan 3V3 hattina baglayin.
 *  4) Park, fren ve geri vites LED'leri kullanilmiyor (devre disi).
 * ============================================================================
 */

/* Motor PWM (LEDC 1 kHz, 10-bit cozunurluk: 0..999 siniri) */
#define PIN_MOTOR_L_PWM     25  /* PWMA (Sol Motor) */
#define PIN_MOTOR_R_PWM     14  /* PWMB (Sag Motor) */

/* Motor Yon Pinleri (TB6612FNG veya L298N uyumlu; TB6612FNG STBY -> 3V3) */
#define PIN_MOTOR_L_IN1     26  /* AIN1 (Sol Motor) */
#define PIN_MOTOR_L_IN2     27  /* AIN2 (Sol Motor) */
#define PIN_MOTOR_R_IN1     13  /* BIN1 (Sag Motor) */
#define PIN_MOTOR_R_IN2     32  /* BIN2 (Sag Motor) */

/* Cift SG90 Mikro Servo (LEDC 50 Hz, 16-bit cozunurluk, 10..170 derece) */
#define PIN_FRONT_SERVO     18  /* SERVO_ON_PIN */
#define PIN_REAR_SERVO      19  /* SERVO_ARKA_PIN */

/* Cift HC-SR04 Ultrasonik Sensor (30 ms Ping-Pong) */
#define PIN_FRONT_TRIG      16  /* TRIG_ON */
#define PIN_REAR_TRIG       17  /* TRIG_ARKA */
#define PIN_FRONT_ECHO      34  /* ECHO_ON (Yalnizca Giris: 1k/2k gerilim bolucu ile 5V -> 3.3V) */
#define PIN_REAR_ECHO       35  /* ECHO_ARKA (Yalnizca Giris: 1k/2k gerilim bolucu ile 5V -> 3.3V) */

/* 2x LM393 (FC-03) 20-Yarikli Optik Enkoder (3.3V besleme, FALLING kesme) */
#define PIN_ENC_LEFT        36  /* VP (Yalnizca Giris): Sol Tekerlek */
#define PIN_ENC_RIGHT       39  /* VN (Yalnizca Giris): Sag Tekerlek */

/* I2C OLED Kokpit Ekrani (SSD1306 0.96" / SH1106 1.3", 400 kHz, 3.3V) */
#define PIN_OLED_SDA        21
#define PIN_OLED_SCL        22

/* Akustik Ikaz */
#define PIN_BUZZER          23  /* Pasif Buzzer (LEDC 2500 Hz, BUZZER_IS_PASSIVE=1) */

#endif /* SMART_4WD_ESP32_PINS_VEHICLE_H */
