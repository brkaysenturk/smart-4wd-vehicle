#include "oled_ssd1306.h"
#include "config.h"

#include <string.h>

static uint8_t g_oled_buf[OLED_WIDTH * (OLED_HEIGHT / 8U)];
static uint8_t g_oled_flush_page = 0U;
static bool g_oled_flush_active = false;

static const uint8_t g_font5x7[][5] = {
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* 0x20 ' ' */
    {0x00, 0x00, 0x5F, 0x00, 0x00}, /* 0x21 '!' */
    {0x00, 0x07, 0x00, 0x07, 0x00}, /* 0x22 '"' */
    {0x14, 0x7F, 0x14, 0x7F, 0x14}, /* 0x23 '#' */
    {0x00, 0x00, 0x00, 0x00, 0x00}, /* 0x24 placeholder */
    {0x23, 0x13, 0x08, 0x64, 0x62}, /* 0x25 '%' */
    {0x36, 0x49, 0x55, 0x22, 0x50}, /* 0x26 '&' */
    {0x00, 0x05, 0x03, 0x00, 0x00}, /* 0x27 ''' */
    {0x00, 0x1C, 0x22, 0x41, 0x00}, /* 0x28 '(' */
    {0x00, 0x41, 0x22, 0x1C, 0x00}, /* 0x29 ')' */
    {0x14, 0x08, 0x3E, 0x08, 0x14}, /* 0x2A '*' */
    {0x08, 0x08, 0x3E, 0x08, 0x08}, /* 0x2B '+' */
    {0x00, 0x50, 0x30, 0x00, 0x00}, /* 0x2C ',' */
    {0x08, 0x08, 0x08, 0x08, 0x08}, /* 0x2D '-' */
    {0x00, 0x60, 0x60, 0x00, 0x00}, /* 0x2E '.' */
    {0x20, 0x10, 0x08, 0x04, 0x02}, /* 0x2F '/' */
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, /* 0x30 '0' */
    {0x00, 0x42, 0x7F, 0x40, 0x00}, /* 0x31 '1' */
    {0x42, 0x61, 0x51, 0x49, 0x46}, /* 0x32 '2' */
    {0x21, 0x41, 0x45, 0x4B, 0x31}, /* 0x33 '3' */
    {0x18, 0x14, 0x12, 0x7F, 0x10}, /* 0x34 '4' */
    {0x27, 0x45, 0x45, 0x45, 0x39}, /* 0x35 '5' */
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, /* 0x36 '6' */
    {0x01, 0x71, 0x09, 0x05, 0x03}, /* 0x37 '7' */
    {0x36, 0x49, 0x49, 0x49, 0x36}, /* 0x38 '8' */
    {0x06, 0x49, 0x49, 0x29, 0x1E}, /* 0x39 '9' */
    {0x00, 0x36, 0x36, 0x00, 0x00}, /* 0x3A ':' */
    {0x00, 0x56, 0x36, 0x00, 0x00}, /* 0x3B ';' */
    {0x08, 0x14, 0x22, 0x41, 0x00}, /* 0x3C '<' */
    {0x14, 0x14, 0x14, 0x14, 0x14}, /* 0x3D '=' */
    {0x00, 0x41, 0x22, 0x14, 0x08}, /* 0x3E '>' */
    {0x02, 0x01, 0x51, 0x09, 0x06}, /* 0x3F '?' */
    {0x32, 0x49, 0x79, 0x41, 0x3E}, /* 0x40 '@' */
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, /* 0x41 'A' */
    {0x7F, 0x49, 0x49, 0x49, 0x36}, /* 0x42 'B' */
    {0x3E, 0x41, 0x41, 0x41, 0x22}, /* 0x43 'C' */
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, /* 0x44 'D' */
    {0x7F, 0x49, 0x49, 0x49, 0x41}, /* 0x45 'E' */
    {0x7F, 0x09, 0x09, 0x09, 0x01}, /* 0x46 'F' */
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, /* 0x47 'G' */
    {0x7F, 0x08, 0x08, 0x08, 0x7F}, /* 0x48 'H' */
    {0x00, 0x41, 0x7F, 0x41, 0x00}, /* 0x49 'I' */
    {0x20, 0x40, 0x41, 0x3F, 0x01}, /* 0x4A 'J' */
    {0x7F, 0x08, 0x14, 0x22, 0x41}, /* 0x4B 'K' */
    {0x7F, 0x40, 0x40, 0x40, 0x40}, /* 0x4C 'L' */
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, /* 0x4D 'M' */
    {0x7F, 0x04, 0x08, 0x10, 0x7F}, /* 0x4E 'N' */
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, /* 0x4F 'O' */
    {0x7F, 0x09, 0x09, 0x09, 0x06}, /* 0x50 'P' */
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, /* 0x51 'Q' */
    {0x7F, 0x09, 0x19, 0x29, 0x46}, /* 0x52 'R' */
    {0x46, 0x49, 0x49, 0x49, 0x31}, /* 0x53 'S' */
    {0x01, 0x01, 0x7F, 0x01, 0x01}, /* 0x54 'T' */
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, /* 0x55 'U' */
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, /* 0x56 'V' */
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, /* 0x57 'W' */
    {0x63, 0x14, 0x08, 0x14, 0x63}, /* 0x58 'X' */
    {0x07, 0x08, 0x70, 0x08, 0x07}, /* 0x59 'Y' */
    {0x61, 0x51, 0x49, 0x45, 0x43}, /* 0x5A 'Z' */
    {0x00, 0x7F, 0x41, 0x41, 0x00}, /* 0x5B '[' */
    {0x02, 0x04, 0x08, 0x10, 0x20}, /* 0x5C '\' */
    {0x00, 0x41, 0x41, 0x7F, 0x00}  /* 0x5D ']' */
};

static bool oled_write_cmd(OledI2cWriteFn_t write_fn, void *ctx, uint8_t cmd)
{
    uint8_t data[2];
    if (write_fn == 0)
    {
        return true;
    }
    data[0] = 0x00U;
    data[1] = cmd;
    return write_fn(OLED_I2C_ADDR_7BIT, data, 2U, ctx);
}

bool OLED_Init(OledI2cWriteFn_t write_fn, void *ctx)
{
#if OLED_CONTROLLER_SH1106
    static const uint8_t init_cmds[] = {
        0xAEU, 0x02U, 0x10U, 0x40U, 0xB0U, 0x81U, 0xCFU, 0xA1U,
        0xA6U, 0xA8U, 0x3FU, 0xADU, 0x8BU, 0x32U, 0xC8U, 0xD3U,
        0x00U, 0xD5U, 0x80U, 0xD9U, 0x22U, 0xDAU, 0x12U, 0xDBU,
        0x35U, 0xA4U, 0xAFU
    };
#else
    static const uint8_t init_cmds[] = {
        0xAEU, 0x20U, 0x02U, 0xB0U, 0xC8U, 0x00U, 0x10U, 0x40U,
        0x81U, 0xCFU, 0xA1U, 0xA6U, 0xA8U, 0x3FU, 0xA4U, 0xD3U,
        0x00U, 0xD5U, 0x80U, 0xD9U, 0xF1U, 0xDAU, 0x12U, 0xDBU,
        0x40U, 0x8DU, 0x14U, 0xAFU
    };
#endif
    uint8_t i;

    for (i = 0U; i < (uint8_t)(sizeof(init_cmds)); ++i)
    {
        if (!oled_write_cmd(write_fn, ctx, init_cmds[i]))
        {
            return false;
        }
    }
    OLED_Clear();
    return OLED_UpdateScreen(write_fn, ctx);
}

void OLED_Clear(void)
{
    memset(g_oled_buf, 0x00, sizeof(g_oled_buf));
}

static void oled_draw_char(uint8_t x, uint8_t page, char ch)
{
    uint8_t idx;
    uint8_t col;
    uint16_t base;

    if (page >= (OLED_HEIGHT / 8U) || (x + 6U) > OLED_WIDTH)
    {
        return;
    }

    if (ch >= 'a' && ch <= 'z')
    {
        ch = (char)(ch - 'a' + 'A');
    }
    if (ch < ' ' || ch > ']')
    {
        ch = ' ';
    }

    idx = (uint8_t)(ch - ' ');
    base = (uint16_t)page * OLED_WIDTH + x;
    for (col = 0U; col < 5U; ++col)
    {
        g_oled_buf[base + col] = g_font5x7[idx][col];
    }
    g_oled_buf[base + 5U] = 0x00U;
}

void OLED_DrawString(uint8_t x, uint8_t page, const char *str)
{
    if (str == 0)
    {
        return;
    }
    while (*str != '\0' && (x + 6U) <= OLED_WIDTH)
    {
        oled_draw_char(x, page, *str);
        x = (uint8_t)(x + 6U);
        ++str;
    }
}

bool OLED_FlushNextPage(OledI2cWriteFn_t write_fn, void *ctx)
{
    uint8_t col_off = (OLED_CONTROLLER_SH1106 != 0) ? 0x02U : 0x00U;
    uint8_t chunk[17];
    uint8_t page;
    uint16_t offset;

    if (!g_oled_flush_active)
    {
        return true;
    }

    if (write_fn == 0)
    {
        g_oled_flush_active = false;
        return true;
    }

    page = g_oled_flush_page;
    if (!oled_write_cmd(write_fn, ctx, (uint8_t)(0xB0U + page)) ||
        !oled_write_cmd(write_fn, ctx, (uint8_t)(0x00U + col_off)) ||
        !oled_write_cmd(write_fn, ctx, 0x10U))
    {
        g_oled_flush_active = false;
        return false;
    }

    /* 16-byte parcalar halinde yazim her Wire/I2C cekirdek surumunde guvenlidir */
    chunk[0] = 0x40U;
    for (offset = 0U; offset < OLED_WIDTH; offset = (uint16_t)(offset + 16U))
    {
        memcpy(&chunk[1], &g_oled_buf[(uint16_t)page * OLED_WIDTH + offset], 16U);
        if (!write_fn(OLED_I2C_ADDR_7BIT, chunk, 17U, ctx))
        {
            g_oled_flush_active = false;
            return false;
        }
    }

    g_oled_flush_page += 1U;
    if (g_oled_flush_page >= 8U)
    {
        g_oled_flush_page = 0U;
        g_oled_flush_active = false;
    }
    return true;
}

bool OLED_IsFlushBusy(void)
{
    return g_oled_flush_active;
}

bool OLED_UpdateScreen(OledI2cWriteFn_t write_fn, void *ctx)
{
    uint8_t page;
    g_oled_flush_page = 0U;
    g_oled_flush_active = true;
    for (page = 0U; page < 8U; ++page)
    {
        if (!OLED_FlushNextPage(write_fn, ctx))
        {
            return false;
        }
    }
    return true;
}

void OLED_FormatUint(uint32_t value, char *buf, uint8_t buf_len)
{
    char tmp[12];
    uint8_t len = 0U;
    uint8_t i;

    if (buf == 0 || buf_len < 2U)
    {
        return;
    }

    if (value == 0U)
    {
        buf[0] = '0';
        buf[1] = '\0';
        return;
    }

    while (value > 0U && len < sizeof(tmp))
    {
        tmp[len++] = (char)('0' + (value % 10U));
        value /= 10U;
    }

    for (i = 0U; i < len && (i + 1U) < buf_len; ++i)
    {
        buf[i] = tmp[len - 1U - i];
    }
    buf[i] = '\0';
}

void OLED_FormatSignedInt(int32_t value, char *buf, uint8_t buf_len)
{
    uint32_t mag;
    uint8_t offset = 0U;

    if (buf == 0 || buf_len < 3U)
    {
        return;
    }

    if (value < 0)
    {
        buf[0] = '-';
        offset = 1U;
        mag = (uint32_t)(-value);
    }
    else
    {
        mag = (uint32_t)value;
    }
    OLED_FormatUint(mag, &buf[offset], (uint8_t)(buf_len - offset));
}

static void append_str(char *dst, uint8_t dst_len, const char *src)
{
    uint8_t i = 0U;
    uint8_t j = 0U;
    while (i < dst_len && dst[i] != '\0')
    {
        ++i;
    }
    while ((i + 1U) < dst_len && src[j] != '\0')
    {
        dst[i++] = src[j++];
    }
    dst[i] = '\0';
}

void OLED_PrepareCockpit(const VehicleCommandOutput_t *cmd,
                         float front_dist_cm, float rear_dist_cm,
                         bool link_connected, uint16_t pkt_seq)
{
    char line[24];
    char num[12];
    uint32_t front_int;
    uint32_t rear_int;
    int32_t spd_cms_int;

    if (cmd == 0)
    {
        return;
    }

    OLED_Clear();
    OLED_DrawString(0U, 0U, "4WD AKILLI ARAC");

    /* Satir 2: Sistem durumu ve aktif mod */
    if (cmd->sys_state == SYS_BOOT_SELFTEST)
    {
        OLED_DrawString(0U, 2U, "DURUM: SELF-TEST");
    }
    else if (cmd->sys_state == SYS_WAIT_SIGNAL)
    {
        OLED_DrawString(0U, 2U, "SINYAL BEKLENIYOR");
    }
    else if (cmd->sys_state == SYS_FAILSAFE)
    {
        OLED_DrawString(0U, 2U, "SINYAL YOK - FAILSAFE");
    }
    else if (!cmd->armed)
    {
        OLED_DrawString(0U, 2U, "EL NOTR KONUM BEKLE");
    }
    else
    {
        switch (cmd->active_mode)
        {
            case MODE_1_CRUISE:
                OLED_DrawString(0U, 2U, "MOD 1: SABIT HIZ");
                break;
            case MODE_2_JOYSTICK:
                OLED_DrawString(0U, 2U, "MOD2: ELDIVEN KONTROL");
                break;
            case MODE_3_AUTONOMOUS:
                OLED_DrawString(0U, 2U, cmd->auto_paused ? "MOD 3: OTONOM HAZIR" : "MOD 3: OTONOM PARKUR");
                break;
            case MODE_4_PARALLEL_PARK:
                if (cmd->park_completed)
                {
                    OLED_DrawString(0U, 2U, "MOD 4: PARK TAMAM");
                }
                else if (cmd->park_paused)
                {
                    OLED_DrawString(0U, 2U, cmd->park_left_side ? "MOD 4: PARK SOL HAZIR" : "MOD 4: PARK SAG HAZIR");
                }
                else
                {
                    OLED_DrawString(0U, 2U, cmd->park_left_side ? "MOD 4: PARK SOL AKTIF" : "MOD 4: PARK SAG AKTIF");
                }
                break;
            default:
                OLED_DrawString(0U, 2U, "MOD: BILINMEYEN");
                break;
        }
    }

    /* Satir 3: ESP-NOW baglanti durumu ve paket sayaci */
    line[0] = '\0';
    append_str(line, sizeof(line), link_connected ? "ENOW:OK #" : "ENOW:YOK #");
    OLED_FormatUint((uint32_t)pkt_seq, num, sizeof(num));
    append_str(line, sizeof(line), num);
    OLED_DrawString(0U, 3U, line);

    /* Satir 4: On ve Arka Kalman filtreli mesafe (cm) */
    front_int = (front_dist_cm >= 0.0f) ? (uint32_t)(front_dist_cm + 0.5f) : 0U;
    rear_int = (rear_dist_cm >= 0.0f) ? (uint32_t)(rear_dist_cm + 0.5f) : 0U;
    line[0] = '\0';
    append_str(line, sizeof(line), "ON:");
    OLED_FormatUint(front_int, num, sizeof(num));
    append_str(line, sizeof(line), num);
    append_str(line, sizeof(line), " ARK:");
    OLED_FormatUint(rear_int, num, sizeof(num));
    append_str(line, sizeof(line), num);
    append_str(line, sizeof(line), " CM");
    OLED_DrawString(0U, 4U, line);

    /* Satir 5: Hiz yuzdesi, LM393 gercek hiz (cm/s) ve ADAS durumu */
    spd_cms_int = (int32_t)(cmd->actual_speed_cms + (cmd->actual_speed_cms >= 0.0f ? 0.5f : -0.5f));
    line[0] = '\0';
    append_str(line, sizeof(line), "HIZ:%");
    OLED_FormatSignedInt((int32_t)cmd->speed_display_pct, num, sizeof(num));
    append_str(line, sizeof(line), num);
    if (cmd->adas_forward_blocked || cmd->adas_reverse_blocked)
    {
        append_str(line, sizeof(line), " [BLOK]");
    }
    else if (cmd->adas_active)
    {
        append_str(line, sizeof(line), " [ADAS]");
    }
    else
    {
        append_str(line, sizeof(line), " ");
        OLED_FormatSignedInt(spd_cms_int, num, sizeof(num));
        append_str(line, sizeof(line), num);
        append_str(line, sizeof(line), "CM/S");
    }
    OLED_DrawString(0U, 5U, line);

    /* Satir 6: Mod 1 hedef / Mod 2 azami tavan / Mod 3 otonom hiz ayari */
    if (cmd->sys_state == SYS_RUNNING && cmd->armed)
    {
        line[0] = '\0';
        if (cmd->active_mode == MODE_1_CRUISE)
        {
            append_str(line, sizeof(line), "HEDEF:%");
            OLED_FormatUint((uint32_t)cmd->target_speed_pct, num, sizeof(num));
            append_str(line, sizeof(line), num);
            OLED_DrawString(0U, 6U, line);
        }
        else if (cmd->active_mode == MODE_2_JOYSTICK)
        {
            append_str(line, sizeof(line), "TAVAN:%");
            OLED_FormatUint((uint32_t)cmd->target_speed_pct, num, sizeof(num));
            append_str(line, sizeof(line), num);
            OLED_DrawString(0U, 6U, line);
        }
        else if (cmd->active_mode == MODE_3_AUTONOMOUS)
        {
            append_str(line, sizeof(line), "OTO HIZ:%");
            OLED_FormatUint((uint32_t)cmd->target_speed_pct, num, sizeof(num));
            append_str(line, sizeof(line), num);
            OLED_DrawString(0U, 6U, line);
        }
    }

    g_oled_flush_page = 0U;
    g_oled_flush_active = true;
}

void OLED_RenderCockpit(OledI2cWriteFn_t write_fn, void *ctx,
                        const VehicleCommandOutput_t *cmd,
                        float front_dist_cm, float rear_dist_cm,
                        bool link_connected, uint16_t pkt_seq)
{
    OLED_PrepareCockpit(cmd, front_dist_cm, rear_dist_cm, link_connected, pkt_seq);
    OLED_UpdateScreen(write_fn, ctx);
}
