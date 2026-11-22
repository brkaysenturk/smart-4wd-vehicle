#ifndef SMART_4WD_VEHICLE_APP_H
#define SMART_4WD_VEHICLE_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Arac donanimini, ultrasonik filtreyi, durum makinesini ve OLED'i baslatir.
 */
void VehicleApp_Init(void);

/**
 * Ana dongude (while(1)) surekli cagrilan bloklamasiz gorev dongusu.
 * Kesinlikle HAL_Delay() icermez.
 */
void VehicleApp_LoopTick(void);

/**
 * TIM4_CH3 Input Capture kesmesinden cagrilarak HC-SR04 Echo darbe suresini yakalar.
 */
void VehicleApp_OnEchoCaptureISR(uint32_t captured_ticks, uint8_t is_rising_edge);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_VEHICLE_APP_H */
