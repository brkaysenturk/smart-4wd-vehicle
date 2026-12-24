#ifndef SMART_4WD_OLED_SSD1306_H
#define SMART_4WD_OLED_SSD1306_H

#include <stdbool.h>
#include <stdint.h>

#include "drive_control.h"

#ifdef __cplusplus
extern "C" {
#endif

#define OLED_WIDTH          128U
#define OLED_HEIGHT         64U
#define OLED_I2C_ADDR_7BIT  0x3CU

/**
 * Platformdan bagimsiz I2C yazma geri cagrim tipi.
 * addr7: 7-bit I2C adresi (0x3C), data: gonderilecek baytlar, len: bayt sayisi.
 */
typedef bool (*OledI2cWriteFn_t)(uint8_t addr7, const uint8_t *data, uint16_t len, void *ctx);

/**
 * Yalnizca tamsayi formatlayicilar kullanan SSD1306 (0.96") / SH1106 (1.3") OLED surucusu.
 */
bool OLED_Init(OledI2cWriteFn_t write_fn, void *ctx);
void OLED_Clear(void);
void OLED_DrawString(uint8_t x, uint8_t page, const char *str);
bool OLED_UpdateScreen(OledI2cWriteFn_t write_fn, void *ctx);
void OLED_PrepareCockpit(const VehicleCommandOutput_t *cmd,
                         float front_dist_cm, float rear_dist_cm,
                         bool link_connected, uint16_t pkt_seq);
bool OLED_FlushNextPage(OledI2cWriteFn_t write_fn, void *ctx);
bool OLED_IsFlushBusy(void);

void OLED_FormatUint(uint32_t value, char *buf, uint8_t buf_len);
void OLED_FormatSignedInt(int32_t value, char *buf, uint8_t buf_len);

/**
 * Kokpit telemetri arayuzunu gunceller:
 * - Self-test, SINYAL BEKLENIYOR, SINYAL YOK veya aktif MOD 1..4
 * - ESP-NOW baglanti durumu ve paket sayaci
 * - Kalman filtreli On ve Arka mesafe (cm)
 * - Hiz yuzdesi (%), LM393 enkoder hizi (cm/s) ve ADAS durumu
 */
void OLED_RenderCockpit(OledI2cWriteFn_t write_fn, void *ctx,
                        const VehicleCommandOutput_t *cmd,
                        float front_dist_cm, float rear_dist_cm,
                        bool link_connected, uint16_t pkt_seq);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_OLED_SSD1306_H */
