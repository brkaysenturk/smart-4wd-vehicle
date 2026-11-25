#include "nrf24l01.h"

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

/* Ortak SPI1 HAL nRF24L01+ surucusu (vehicle dugumuyle birebir uyumlu) */
#include "../../../vehicle/Core/Src/nrf24l01.c"
