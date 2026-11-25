#ifndef SMART_4WD_NRF24L01_H
#define SMART_4WD_NRF24L01_H

#include <stdbool.h>
#include <stdint.h>

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"
#endif

/**
 * nRF24L01+ Register Adresleri ve SPI Komutlari.
 * Donanimsal 16-bit CRC ve Auto-ACK aktif yapilandirma.
 */
#define NRF_CMD_R_REGISTER      0x00U
#define NRF_CMD_W_REGISTER      0x20U
#define NRF_CMD_R_RX_PAYLOAD    0x61U
#define NRF_CMD_W_TX_PAYLOAD    0xA0U
#define NRF_CMD_FLUSH_TX        0xE1U
#define NRF_CMD_FLUSH_RX        0xE2U
#define NRF_CMD_NOP             0xFFU

#define NRF_REG_CONFIG          0x00U
#define NRF_REG_EN_AA           0x01U
#define NRF_REG_EN_RXADDR       0x02U
#define NRF_REG_SETUP_AW        0x03U
#define NRF_REG_SETUP_RETR      0x04U
#define NRF_REG_RF_CH           0x05U
#define NRF_REG_RF_SETUP        0x06U
#define NRF_REG_STATUS          0x07U
#define NRF_REG_RX_ADDR_P0      0x0AU
#define NRF_REG_TX_ADDR         0x10U
#define NRF_REG_RX_PW_P0        0x11U
#define NRF_REG_FIFO_STATUS     0x17U

#define NRF_STATUS_RX_DR        0x40U
#define NRF_STATUS_TX_DS        0x20U
#define NRF_STATUS_MAX_RT       0x10U
#define NRF_FIFO_RX_EMPTY       0x01U

typedef struct
{
    void *hspi;
    void *csn_port;
    uint16_t csn_pin;
    void *ce_port;
    uint16_t ce_pin;
    uint8_t channel;
    uint8_t payload_size;
} NRF24_Handle_t;

bool NRF24_InitRX(NRF24_Handle_t *dev, const uint8_t addr[5]);
bool NRF24_InitTX(NRF24_Handle_t *dev, const uint8_t addr[5]);
bool NRF24_CheckConnected(NRF24_Handle_t *dev);
bool NRF24_DataReady(NRF24_Handle_t *dev);
bool NRF24_RxFifoEmpty(NRF24_Handle_t *dev);
bool NRF24_ReadPayload(NRF24_Handle_t *dev, uint8_t *buf, uint8_t len);
bool NRF24_Transmit(NRF24_Handle_t *dev, const uint8_t *buf, uint8_t len);

#endif /* SMART_4WD_NRF24L01_H */
