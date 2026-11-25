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
#define OLED_I2C_ADDR       (0x3CU << 1)

/**
 * 64 KB Flash sinirini korumak icin yalnizca tamsayi formatlayicilar kullanan OLED surucusu.
 */
bool OLED_Init(void *hi2c);
void OLED_Clear(void);
void OLED_DrawString(uint8_t x, uint8_t page, const char *str);
bool OLED_UpdateScreen(void *hi2c);
void OLED_PrepareCockpit(const VehicleCommandOutput_t *cmd,
                         float front_dist_cm, float rear_dist_cm,
                         bool rf_connected, uint16_t rf_seq);
bool OLED_FlushNextPage(void *hi2c);

void OLED_FormatUint(uint32_t value, char *buf, uint8_t buf_len);
void OLED_FormatSignedInt(int32_t value, char *buf, uint8_t buf_len);

/**
 * Kokpit telemetri arayuzunu gunceller:
 * - Self-test, SINYAL BEKLENIYOR, SINYAL YOK veya aktif MOD 1..4
 * - RF baglanti durumu ve paket sayaci
 * - Kalman filtreli On ve Arka mesafe (cm)
 * - Hiz yuzdesi (%), LM393 enkoder hizi (cm/s) ve ADAS durumu
 */
void OLED_RenderCockpit(void *hi2c, const VehicleCommandOutput_t *cmd,
                        float front_dist_cm, float rear_dist_cm,
                        bool rf_connected, uint16_t rf_seq);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_OLED_SSD1306_H */
