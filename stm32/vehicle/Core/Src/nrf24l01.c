#include "nrf24l01.h"

#ifdef STM32F103xB
#include "stm32f1xx_hal.h"

static void csn_low(NRF24_Handle_t *dev)
{
    HAL_GPIO_WritePin((GPIO_TypeDef *)dev->csn_port, dev->csn_pin, GPIO_PIN_RESET);
}

static void csn_high(NRF24_Handle_t *dev)
{
    HAL_GPIO_WritePin((GPIO_TypeDef *)dev->csn_port, dev->csn_pin, GPIO_PIN_SET);
}

static void ce_low(NRF24_Handle_t *dev)
{
    HAL_GPIO_WritePin((GPIO_TypeDef *)dev->ce_port, dev->ce_pin, GPIO_PIN_RESET);
}

static void ce_high(NRF24_Handle_t *dev)
{
    HAL_GPIO_WritePin((GPIO_TypeDef *)dev->ce_port, dev->ce_pin, GPIO_PIN_SET);
}

static uint8_t nrf_read_reg(NRF24_Handle_t *dev, uint8_t reg)
{
    uint8_t tx[2] = {(uint8_t)(NRF_CMD_R_REGISTER | (reg & 0x1FU)), NRF_CMD_NOP};
    uint8_t rx[2] = {0U, 0U};

    csn_low(dev);
    HAL_SPI_TransmitReceive((SPI_HandleTypeDef *)dev->hspi, tx, rx, 2U, 20U);
    csn_high(dev);
    return rx[1];
}

static void nrf_write_reg(NRF24_Handle_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {(uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1FU)), val};

    csn_low(dev);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, tx, 2U, 20U);
    csn_high(dev);
}

static void nrf_write_reg_buf(NRF24_Handle_t *dev, uint8_t reg, const uint8_t *buf, uint8_t len)
{
    uint8_t cmd = (uint8_t)(NRF_CMD_W_REGISTER | (reg & 0x1FU));

    csn_low(dev);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, &cmd, 1U, 20U);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, (uint8_t *)buf, len, 20U);
    csn_high(dev);
}

static void nrf_cmd(NRF24_Handle_t *dev, uint8_t cmd)
{
    csn_low(dev);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, &cmd, 1U, 20U);
    csn_high(dev);
}
#endif

bool NRF24_CheckConnected(NRF24_Handle_t *dev)
{
#ifdef STM32F103xB
    uint8_t aw;
    if (dev == 0) { return false; }
    aw = nrf_read_reg(dev, NRF_REG_SETUP_AW);
    return (aw >= 0x01U && aw <= 0x03U);
#else
    (void)dev;
    return true;
#endif
}

bool NRF24_InitRX(NRF24_Handle_t *dev, const uint8_t addr[5])
{
#ifdef STM32F103xB
    if (dev == 0 || addr == 0) { return false; }
    ce_low(dev);
    csn_high(dev);
    HAL_Delay(5U);

    nrf_write_reg(dev, NRF_REG_EN_AA, 0x01U);       /* Auto-ACK Pipe 0 */
    nrf_write_reg(dev, NRF_REG_EN_RXADDR, 0x01U);   /* Pipe 0 aktif */
    nrf_write_reg(dev, NRF_REG_SETUP_AW, 0x03U);    /* 5-byte adres */
    nrf_write_reg(dev, NRF_REG_RF_CH, dev->channel);
    nrf_write_reg(dev, NRF_REG_RF_SETUP, 0x06U);    /* 1 Mbps, 0 dBm */
    nrf_write_reg_buf(dev, NRF_REG_RX_ADDR_P0, addr, 5U);
    nrf_write_reg(dev, NRF_REG_RX_PW_P0, dev->payload_size);
    nrf_write_reg(dev, NRF_REG_STATUS, 0x70U);
    nrf_cmd(dev, NRF_CMD_FLUSH_RX);

    /* PWR_UP = 1, PRIM_RX = 1, EN_CRC = 1, CRCO = 1 (16-bit CRC) */
    nrf_write_reg(dev, NRF_REG_CONFIG, 0x0FU);
    HAL_Delay(2U);
    ce_high(dev);
    return NRF24_CheckConnected(dev);
#else
    (void)dev;
    (void)addr;
    return true;
#endif
}

bool NRF24_InitTX(NRF24_Handle_t *dev, const uint8_t addr[5])
{
#ifdef STM32F103xB
    if (dev == 0 || addr == 0) { return false; }
    ce_low(dev);
    csn_high(dev);
    HAL_Delay(5U);

    nrf_write_reg(dev, NRF_REG_EN_AA, 0x01U);
    nrf_write_reg(dev, NRF_REG_SETUP_AW, 0x03U);
    nrf_write_reg(dev, NRF_REG_SETUP_RETR, 0x25U);  /* 750 us aralik, 5 tekrar */
    nrf_write_reg(dev, NRF_REG_RF_CH, dev->channel);
    nrf_write_reg(dev, NRF_REG_RF_SETUP, 0x06U);    /* 1 Mbps, 0 dBm */
    nrf_write_reg_buf(dev, NRF_REG_TX_ADDR, addr, 5U);
    nrf_write_reg_buf(dev, NRF_REG_RX_ADDR_P0, addr, 5U);
    nrf_write_reg(dev, NRF_REG_STATUS, 0x70U);
    nrf_cmd(dev, NRF_CMD_FLUSH_TX);

    /* PWR_UP = 1, PRIM_RX = 0, EN_CRC = 1, CRCO = 1 (16-bit CRC) */
    nrf_write_reg(dev, NRF_REG_CONFIG, 0x0EU);
    HAL_Delay(2U);
    return NRF24_CheckConnected(dev);
#else
    (void)dev;
    (void)addr;
    return true;
#endif
}

bool NRF24_DataReady(NRF24_Handle_t *dev)
{
#ifdef STM32F103xB
    uint8_t status;
    if (dev == 0) { return false; }
    status = nrf_read_reg(dev, NRF_REG_STATUS);
    return (status & NRF_STATUS_RX_DR) != 0U;
#else
    (void)dev;
    return false;
#endif
}

bool NRF24_RxFifoEmpty(NRF24_Handle_t *dev)
{
#ifdef STM32F103xB
    uint8_t fifo;
    if (dev == 0) { return true; }
    fifo = nrf_read_reg(dev, NRF_REG_FIFO_STATUS);
    return (fifo & NRF_FIFO_RX_EMPTY) != 0U;
#else
    (void)dev;
    return true;
#endif
}

bool NRF24_ReadPayload(NRF24_Handle_t *dev, uint8_t *buf, uint8_t len)
{
#ifdef STM32F103xB
    uint8_t cmd = NRF_CMD_R_RX_PAYLOAD;
    if (dev == 0 || buf == 0) { return false; }

    csn_low(dev);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, &cmd, 1U, 20U);
    HAL_SPI_Receive((SPI_HandleTypeDef *)dev->hspi, buf, len, 20U);
    csn_high(dev);

    nrf_write_reg(dev, NRF_REG_STATUS, NRF_STATUS_RX_DR);
    return true;
#else
    (void)dev;
    (void)buf;
    (void)len;
    return false;
#endif
}

bool NRF24_Transmit(NRF24_Handle_t *dev, const uint8_t *buf, uint8_t len)
{
#ifdef STM32F103xB
    uint8_t cmd = NRF_CMD_W_TX_PAYLOAD;
    uint8_t status;
    uint32_t t0;
    if (dev == 0 || buf == 0) { return false; }

    nrf_write_reg(dev, NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
    nrf_cmd(dev, NRF_CMD_FLUSH_TX);

    csn_low(dev);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, &cmd, 1U, 20U);
    HAL_SPI_Transmit((SPI_HandleTypeDef *)dev->hspi, (uint8_t *)buf, len, 20U);
    csn_high(dev);

    ce_high(dev);
    t0 = HAL_GetTick();
    do
    {
        status = nrf_read_reg(dev, NRF_REG_STATUS);
        if ((status & (NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT)) != 0U)
        {
            break;
        }
    } while ((HAL_GetTick() - t0) < 5U);
    ce_low(dev);

    nrf_write_reg(dev, NRF_REG_STATUS, NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
    return (status & NRF_STATUS_TX_DS) != 0U;
#else
    (void)dev;
    (void)buf;
    (void)len;
    return false;
#endif
}
