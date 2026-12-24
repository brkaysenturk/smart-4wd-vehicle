#ifndef SMART_4WD_ESP32_PINS_GLOVE_H
#define SMART_4WD_ESP32_PINS_GLOVE_H

/*
 * ============================================================================
 * ELDIVEN VERICI DUGUMU - ESP32-C3 SUPERMINI (RISC-V, DAHILI ANTENLI)
 * PIN HARITASI (5 GUVENLI GPIO - STRAPPING PINLERI GPIO 2, 8, 9 BOS)
 * ============================================================================
 * GUC VE DONANIM UYARILARI:
 *  1) Besleme: 1x 18650 (3.7V) -> Korumali TP4056 (B+/B-, OUT+/OUT-) ->
 *     ON/OFF Anahtar -> 470 uF kondansator -> ESP32-C3 SuperMini 5V pini.
 *     (ME6211 dusuk dusumlu LDO sayesinde boost yukseltici GEREKMEZ.)
 *  2) MPU-6050 modulunu 3V3 pininden besleyin (GPIO 6 SDA, GPIO 10 SCL).
 *  3) Kod yuklerken veya pili sarj ederken ON/OFF anahtarini KAPALI tutun.
 * ============================================================================
 */

/* I2C MPU-6050 (GY-521) 6-Eksen IMU (400 kHz, 3.3V) */
#define PIN_IMU_SDA             6
#define PIN_IMU_SCL             10

/* 3x Sabit Gorevli Taktik Buton (INPUT_PULLUP, aktif LOW -> GND) */
#define PIN_BTN_MODE            3   /* Buton 1: Mod (1->2->3->4->1) */
#define PIN_BTN_SPEED_UP        1   /* Buton 2: Hiz + */
#define PIN_BTN_SPEED_DOWN      4   /* Buton 3: Hiz - */

/* Durum LED'i kullanilmiyor (-1: devre disi) */
#define PIN_CALIB_LED           (-1)
#define CALIB_LED_ACTIVE_LOW    1

#endif /* SMART_4WD_ESP32_PINS_GLOVE_H */
