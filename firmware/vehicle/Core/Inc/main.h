#ifndef __VEHICLE_MAIN_H
#define __VEHICLE_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

/* ============================================================================
 * ARAC DUGUMU (STM32F103C8T6 BLUE PILL) PIN HARITASI
 * ============================================================================ */

/* Motor PWM (TIM2: 1 MHz clock, ARR=999 -> 1 kHz / prescaler=0 ile 20 kHz) */
#define MOTOR_L_PWM_PORT        GPIOA
#define MOTOR_L_PWM_PIN         GPIO_PIN_0      /* TIM2_CH1 */
#define MOTOR_R_PWM_PORT        GPIOA
#define MOTOR_R_PWM_PIN         GPIO_PIN_1      /* TIM2_CH2 */

/* Motor Yon ve STBY Pinleri (L298N veya TB6612FNG) */
#define MOTOR_L_IN1_PORT        GPIOA
#define MOTOR_L_IN1_PIN         GPIO_PIN_2
#define MOTOR_L_IN2_PORT        GPIOA
#define MOTOR_L_IN2_PIN         GPIO_PIN_3
#define MOTOR_R_IN1_PORT        GPIOB
#define MOTOR_R_IN1_PIN         GPIO_PIN_12
#define MOTOR_R_IN2_PORT        GPIOB
#define MOTOR_R_IN2_PIN         GPIO_PIN_13
#define MOTOR_STBY_PORT         GPIOB
#define MOTOR_STBY_PIN          GPIO_PIN_14     /* TB6612FNG STBY */

/* SG90 Mikro Servo (TIM3_CH3: 50 Hz / 20 ms periyot, 1 us cozunurluk) */
#define SERVO_PWM_PORT          GPIOB
#define SERVO_PWM_PIN           GPIO_PIN_0      /* TIM3_CH3 */

/* HC-SR04 Ultrasonik Sensor (5V Toleransli FT Pinler - TIM4 1 MHz) */
#define HCSR04_ECHO_PORT        GPIOB
#define HCSR04_ECHO_PIN         GPIO_PIN_8      /* PB8: FT (5V Tolerant), TIM4_CH3 IC */
#define HCSR04_TRIG_PORT        GPIOB
#define HCSR04_TRIG_PIN         GPIO_PIN_9      /* PB9: FT (5V Tolerant) */

/* nRF24L01+ Kablosuz Modul (SPI1 + YL-105 3.3V Regulator Karti) */
#define NRF_CSN_PORT            GPIOA
#define NRF_CSN_PIN             GPIO_PIN_4      /* SPI1_NSS yazilimsal CSN */
#define NRF_SCK_PORT            GPIOA
#define NRF_SCK_PIN             GPIO_PIN_5      /* SPI1_SCK */
#define NRF_MISO_PORT           GPIOA
#define NRF_MISO_PIN            GPIO_PIN_6      /* SPI1_MISO */
#define NRF_MOSI_PORT           GPIOA
#define NRF_MOSI_PIN            GPIO_PIN_7      /* SPI1_MOSI */
#define NRF_CE_PORT             GPIOB
#define NRF_CE_PIN              GPIO_PIN_1      /* Chip Enable */

/* I2C1 OLED Kokpit Ekrani (SSD1306 0.96" / SH1106 1.3" - FT Pinler) */
#define OLED_SCL_PORT           GPIOB
#define OLED_SCL_PIN            GPIO_PIN_6      /* PB6: FT, I2C1_SCL */
#define OLED_SDA_PORT           GPIOB
#define OLED_SDA_PIN            GPIO_PIN_7      /* PB7: FT, I2C1_SDA */

/* Aydinlatma ve Akustik Geri Bildirim Pinleri */
#define PARK_LED_G_PORT         GPIOB
#define PARK_LED_G_PIN          GPIO_PIN_15     /* On Park LED Yesil */
#define PARK_LED_Y_PORT         GPIOA
#define PARK_LED_Y_PIN          GPIO_PIN_8      /* On Park LED Sari (veya RGB Mavi) */
#define PARK_LED_R_PORT         GPIOA
#define PARK_LED_R_PIN          GPIO_PIN_9      /* On Park LED Kirmizi */
#define BRAKE_LED_PORT          GPIOA
#define BRAKE_LED_PIN           GPIO_PIN_10     /* Arka 2x Kirmizi Fren LED (Paralel) */
#define REVERSE_LED_PORT        GPIOA
#define REVERSE_LED_PIN         GPIO_PIN_11     /* Arka 1x Beyaz Geri Vites LED */
#define BUZZER_PORT             GPIOA
#define BUZZER_PIN              GPIO_PIN_12     /* Aktif Buzzer (NPN Transistor / Direkt) */

/* Ileride Eklenecek 2x LM393/FC-03 Optik Enkoder Icin Rezerve FT EXTI Pinleri */
#define ENC_L_RES_PORT          GPIOB
#define ENC_L_RES_PIN           GPIO_PIN_10     /* PB10: FT, EXTI10 (Rezerve) */
#define ENC_R_RES_PORT          GPIOB
#define ENC_R_RES_PIN           GPIO_PIN_11     /* PB11: FT, EXTI11 (Rezerve) */

/* Blue Pill Dahili Durum LED'i (Aktif LOW) */
#define ONBOARD_LED_PORT        GPIOC
#define ONBOARD_LED_PIN         GPIO_PIN_13

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __VEHICLE_MAIN_H */
