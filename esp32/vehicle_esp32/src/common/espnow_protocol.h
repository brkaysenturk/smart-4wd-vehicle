#ifndef SMART_4WD_ESPNOW_PROTOCOL_H
#define SMART_4WD_ESPNOW_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESPNOW_PACKET_MAGIC        0xA5U
#define ESPNOW_FLAG_CALIBRATED     0x01U  /* Bit 0: Acilis Tare kalibrasyonu tamam */
#define ESPNOW_FLAG_AUTO_RUNNING   0x02U  /* Bit 1: Mod 3 otonom surus aktif (0=duraklat) */
#define ESPNOW_FLAG_PARK_LEFT      0x04U  /* Bit 2: Mod 4 park yonu (0=sag cep, 1=sol cep) */
#define ESPNOW_FLAG_PARK_RUNNING   0x08U  /* Bit 3: Mod 4 park manevrasi aktif (0=hazir/dur) */

/**
 * Eldiven Buton 1 ile secilen 4 sabit calisma modu.
 */
typedef enum
{
    MODE_1_CRUISE = 1U,
    MODE_2_JOYSTICK = 2U,
    MODE_3_AUTONOMOUS = 3U,
    MODE_4_PARALLEL_PARK = 4U
} DriveMode_t;

/**
 * ESP-NOW 2.4 GHz uzerinden dogrudan gonderilen 11 byte kontrol paketi.
 * 250 byte ESP-NOW limitinin cok altinda olup seq_num ve CRC-8 icerir.
 */
#pragma pack(push, 1)
typedef struct __attribute__((packed))
{
    uint8_t magic;              /* Baslangic bayti: 0xA5 */
    uint16_t seq_num;           /* Artan paket sayaci */
    uint8_t mode;               /* DriveMode_t (1..4) */
    uint8_t cruise_speed_pct;   /* Mod 1 sabit hiz yuzdesi (0..100) */
    int16_t pitch_deg_x10;      /* Eldiven Pitch acisi (0.1 derece birimi) */
    int16_t roll_deg_x10;       /* Eldiven Roll acisi (0.1 derece birimi) */
    uint8_t flags;              /* Bit 0: Kalibrasyon tamam bayragi */
    uint8_t checksum;           /* Ilk 10 byte CRC-8 (init 0x5A, poly 0x07) */
} EspNowControlPacket_t;
#pragma pack(pop)

/**
 * Paket CRC-8 saglama toplamini hesaplar (byte sirasi degisimlerini de yakalar).
 */
static inline uint8_t EspNowProtocol_ComputeChecksum(const EspNowControlPacket_t *pkt)
{
    const uint8_t *raw = (const uint8_t *)pkt;
    uint8_t crc = 0x5AU;
    uint8_t i;
    uint8_t bit;
    for (i = 0U; i < (uint8_t)(sizeof(EspNowControlPacket_t) - 1U); ++i)
    {
        crc ^= raw[i];
        for (bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x80U) != 0U)
            {
                crc = (uint8_t)((crc << 1) ^ 0x07U);
            }
            else
            {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

/**
 * Verilen parametrelerden gecerli bir ESP-NOW kontrol paketi olusturur ve checksum yazar.
 */
static inline void EspNowProtocol_Pack(EspNowControlPacket_t *pkt, uint16_t seq_num,
                                       DriveMode_t mode, uint8_t cruise_speed_pct,
                                       float pitch_deg, float roll_deg, uint8_t flags)
{
    int32_t pitch_scaled;
    int32_t roll_scaled;

    if (pkt == 0)
    {
        return;
    }

    if (pitch_deg > 90.0f) { pitch_deg = 90.0f; }
    if (pitch_deg < -90.0f) { pitch_deg = -90.0f; }
    if (roll_deg > 90.0f) { roll_deg = 90.0f; }
    if (roll_deg < -90.0f) { roll_deg = -90.0f; }

    pitch_scaled = (int32_t)(pitch_deg * 10.0f + (pitch_deg >= 0.0f ? 0.5f : -0.5f));
    roll_scaled = (int32_t)(roll_deg * 10.0f + (roll_deg >= 0.0f ? 0.5f : -0.5f));

    pkt->magic = ESPNOW_PACKET_MAGIC;
    pkt->seq_num = seq_num;
    pkt->mode = (uint8_t)mode;
    pkt->cruise_speed_pct = cruise_speed_pct;
    pkt->pitch_deg_x10 = (int16_t)pitch_scaled;
    pkt->roll_deg_x10 = (int16_t)roll_scaled;
    pkt->flags = flags;
    pkt->checksum = EspNowProtocol_ComputeChecksum(pkt);
}

/**
 * Gelen paketin magic, mod araligi, hiz araligi ve checksum alanlarini dogrular.
 */
static inline bool EspNowProtocol_Validate(const EspNowControlPacket_t *pkt)
{
    if (pkt == 0)
    {
        return false;
    }
    if (pkt->magic != ESPNOW_PACKET_MAGIC)
    {
        return false;
    }
    if (pkt->mode < (uint8_t)MODE_1_CRUISE || pkt->mode > (uint8_t)MODE_4_PARALLEL_PARK)
    {
        return false;
    }
    if (pkt->cruise_speed_pct > 100U)
    {
        return false;
    }
    return pkt->checksum == EspNowProtocol_ComputeChecksum(pkt);
}

#ifdef __cplusplus
}
#endif

#endif /* SMART_4WD_ESPNOW_PROTOCOL_H */
