#ifndef SMART_4WD_VEHICLE_APP_H
#define SMART_4WD_VEHICLE_APP_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Arac donanimini, cift ultrasonik filtreyi, LM393 odometriyi,
 * durum makinesini ve OLED'i baslatir.
 */
void VehicleApp_Init(void);

/**
 * Ana dongude (while(1)) surekli cagrilan bloklamasiz gorev dongusu.
 */
void VehicleApp_LoopTick(void);

/**
 * TIM4_CH3 (On) veya TIM4_CH4 (Arka) Input Capture kesmesinden cagrilir.
 */
void VehicleApp_OnEchoCaptureISR(uint8_t is_rear, uint32_t captured_ticks, uint8_t is_rising_edge);

/**
 * PB10 (Sol) veya PB11 (Sag) EXTI kesmesinden cagrilarak LM393 darbesini sayar.
 */
void VehicleApp_OnEncoderPulseISR(uint8_t is_right);

/**
 * TIM4 16-bit tasma kesmesinden cagrilir (gercek 32-bit us zamanlayici uzantisi).
 */
void VehicleApp_OnTim4OverflowISR(void);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_VEHICLE_APP_H */
