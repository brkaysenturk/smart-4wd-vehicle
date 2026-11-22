#ifndef __GLOVE_MAIN_H
#define __GLOVE_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

/* ============================================================================
 * ELDIVEN VERICI DUGUMU (STM32F103C8T6 BLUE PILL) PIN HARITASI
 * ============================================================================ */

/* nRF24L01+ Kablosuz Modul (SPI1 + 10 uF // 100 nF Filtre Kondansatorleri) */
#define NRF_CSN_PORT            GPIOA
#define NRF_CSN_PIN             GPIO_PIN_4
#define NRF_SCK_PORT            GPIOA
#define NRF_SCK_PIN             GPIO_PIN_5
#define NRF_MISO_PORT           GPIOA
#define NRF_MISO_PIN            GPIO_PIN_6
#define NRF_MOSI_PORT           GPIOA
#define NRF_MOSI_PIN            GPIO_PIN_7
#define NRF_CE_PORT             GPIOB
#define NRF_CE_PIN              GPIO_PIN_1

/* I2C1 MPU-6050 (GY-521) 6-Eksen IMU (FT Pinler) */
#define IMU_SCL_PORT            GPIOB
#define IMU_SCL_PIN             GPIO_PIN_6
#define IMU_SDA_PORT            GPIOB
#define IMU_SDA_PIN             GPIO_PIN_7

/* 3x Sabit Gorevli Taktik Buton (INPUT_PULLUP, aktif LOW -> GND'ye basilir) */
#define BTN_MODE_PORT           GPIOB
#define BTN_MODE_PIN            GPIO_PIN_12     /* Buton 1: Mod (1->2->3->4) */
#define BTN_SPEED_UP_PORT       GPIOB
#define BTN_SPEED_UP_PIN        GPIO_PIN_13     /* Buton 2: Hiz + (Yalnizca Mod 1) */
#define BTN_SPEED_DOWN_PORT     GPIOB
#define BTN_SPEED_DOWN_PIN      GPIO_PIN_14     /* Buton 3: Hiz - (Yalnizca Mod 1) */

/* Blue Pill Dahili LED (Kalibrasyon durumu gostergesi - Aktif LOW) */
#define CALIB_LED_PORT          GPIOC
#define CALIB_LED_PIN           GPIO_PIN_13

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __GLOVE_MAIN_H */
