#ifndef SMART_4WD_GLOVE_APP_H
#define SMART_4WD_GLOVE_APP_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Eldiven donanimini, MPU-6050, nRF24L01+ vericisini ve otomatik Tare kalibrasyonunu baslatir.
 */
void GloveApp_Init(void);

/**
 * Ana dongude (while(1)) surekli cagrilan bloklamasiz gorev dongusu.
 * Kesinlikle HAL_Delay() icermez.
 */
void GloveApp_LoopTick(void);

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_GLOVE_APP_H */
