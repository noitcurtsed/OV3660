/*
 * SPDX-FileCopyrightText: 2026
 * SPDX-License-Identifier: Apache-2.0
 */
#include "hm0360.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "hm0360";

typedef struct {
    uint16_t reg;
    uint8_t val;
} hm0360_reg_t;

/*
 * QVGA Bayer on the 8-bit parallel port (8 MHz XCLK, external 1.2 V DVDD).
 * Analog / pixel-core / BLC / AE register table matches the Himax reference
 * sequence (as in Zephyr drivers/video/hm0360.c), adapted for Bayer color,
 * external LDO (0x311A=0x31), and full pad drive on 2.8 V IOVDD.
 */
static const hm0360_reg_t s_bayer_qvga[] = {
    /* Bayer color mode (not monochrome). */
    {0x0370, 0x00},
    {0x0371, 0x00},
    {0x0372, 0x00},

    /* BLC control (0x100A[1]=0 Bayer, [0]=1 required by datasheet). */
    {0x1000, 0x01},
    {0x1003, 0x04},
    {0x1004, 0x04}, /* BLC_TGT */
    {0x1007, 0x01},
    {0x1008, 0x04},
    {0x1009, 0x04}, /* BLC2_TGT */
    {0x100A, 0x01}, /* MONO_CTRL: Bayer */

    /* Output format: gated PCLKO, parallel 8-bit. */
    {0x1014, 0x0C},

    /* Reserved ISP regs. */
    {0x101D, 0x00},
    {0x101E, 0x01},
    {0x101F, 0x00},
    {0x1020, 0x01},
    {0x1021, 0x00},

    /* 10-bit -> 8-bit tone-mapping compression curve (overridden to bypass for test patterns). */
    {0x102F, 0x00},
    {0x1030, 0x09},
    {0x1031, 0x12},
    {0x1032, 0x23},
    {0x1033, 0x31},
    {0x1034, 0x3E},
    {0x1035, 0x4B},
    {0x1036, 0x56},
    {0x1037, 0x5E},
    {0x1038, 0x65},
    {0x1039, 0x72},
    {0x103A, 0x7F},
    {0x103B, 0x8C},
    {0x103C, 0x98},
    {0x103D, 0xB2},
    {0x103E, 0xCC},
    {0x103F, 0xE6},

    /* Clock setup for 8 MHz XCLK (in 6-24 MHz spec): PCLKO /2, CLK_TB /2 (for QVGA). */
    {0x0300, 0x09},
    {0x0301, 0x0A},
    {0x0302, 0x68}, /* 8 MHz reference divided to 1 MHz */

    /* Disable context switching so direct registers take effect. */
    {0x3024, 0x08},

    /* Auto Exposure (fixed frame rate so FPS stays locked; uses AGAIN/DGAIN in low light). */
    {0x2000, 0x1F},
    {0x2001, 0x00},
    {0x2031, 0x20}, /* T damping */
    {0x2032, 0x00}, /* N damping */
    {0x2034, 0x64}, /* AE target mean */
    {0x2035, 0x0A}, /* AE min mean */
    {0x2036, 0x23}, /* AE target zone */
    {0x2037, 0x03}, /* converge in th */
    {0x2038, 0x05}, /* converge out th */
    {0x2029, 0x01}, /* max integration 0x0105 */
    {0x202A, 0x05},
    {0x202B, 0x04}, /* max analog gain */
    {0x202C, 0x03}, /* max digital gain H */
    {0x202D, 0x3F}, /* max digital gain L */
    {0x0202, 0x01}, /* initial integration H */
    {0x0203, 0x08}, /* initial integration L */

    /* Motion/ROI defaults. */
    {0x2080, 0x00}, /* motion detection off (saves digital power) */
    {0x2083, 0x01},
    {0x209B, 0x01},
    {0x209E, 0x06},
    {0x2061, 0x00},
    {0x2081, 0xE0},
    {0x2082, 0xF0},

    /* QVGA 320x240 timing (640x480 window, 2x subsample). */
    {0x0340, 0x01}, /* frame length 0x0109 */
    {0x0341, 0x09},
    {0x0342, 0x01}, /* line length 0x0178 */
    {0x0343, 0x78},
    {0x0380, 0x01}, /* H subsample /2 */
    {0x0381, 0x01}, /* V subsample /2 */
    {0x0382, 0x00}, /* no binning */
    {0x3507, 0x01},
    {0x3508, 0x01},
    {0x3030, 0x01}, /* window 640x480 */
    {0x350D, 0x01},
    {0x0101, 0x00}, /* no mirror/flip (BGGR) */

    /* SYNC / PREMETER config. */
    {0x3010, 0x00},
    {0x3013, 0x01},
    {0x3019, 0x00},
    {0x301A, 0x00},
    {0x301B, 0x20},
    {0x301C, 0xFF},
    {0x3026, 0x00}, /* premeter off (saves wake/digital power) */
    {0x3027, 0x81},
    {0x3028, 0x01},
    {0x3029, 0x00},
    {0x302A, 0x30},
    {0x302E, 0x00},
    {0x302F, 0x00},

    /* Himax analog / pixel-core initialization registers. */
    {0x302B, 0x2A},
    {0x302C, 0x00},
    {0x302D, 0x03},
    {0x3031, 0x01},
    {0x3051, 0x00},
    {0x305C, 0x03},
    {0x3060, 0x00},
    {0x3061, 0xFA},
    {0x3062, 0xFF},
    {0x3063, 0xFF},
    {0x3064, 0xFF},
    {0x3065, 0xFF},
    {0x3066, 0xFF},
    {0x3067, 0xFF},
    {0x3068, 0xFF},
    {0x3069, 0xFF},
    {0x306A, 0xFF},
    {0x306B, 0xFF},
    {0x306C, 0xFF},
    {0x306D, 0xFF},
    {0x306E, 0xFF},
    {0x306F, 0xFF},
    {0x3070, 0xFF},
    {0x3071, 0xFF},
    {0x3072, 0xFF},
    {0x3073, 0xFF},
    {0x3074, 0xFF},
    {0x3075, 0xFF},
    {0x3076, 0xFF},
    {0x3077, 0xFF},
    {0x3078, 0xFF},
    {0x3079, 0xFF},
    {0x307A, 0xFF},
    {0x307B, 0xFF},
    {0x307C, 0xFF},
    {0x307D, 0xFF},
    {0x307E, 0xFF},
    {0x307F, 0xFF},
    {0x3080, 0x01},
    {0x3081, 0x01},
    {0x3082, 0x03},
    {0x3083, 0x20},
    {0x3084, 0x00},
    {0x3085, 0x20},
    {0x3086, 0x00},
    {0x3087, 0x20},
    {0x3088, 0x00},
    {0x3089, 0x04},
    {0x3094, 0x02},
    {0x3095, 0x02},
    {0x3096, 0x00},
    {0x3097, 0x02},
    {0x3098, 0x00},
    {0x3099, 0x02},
    {0x309E, 0x02}, /* PCLKO gated by line (stops during H-blank & V-blank) */
    {0x309F, 0x02},
    {0x30A0, 0x02},
    {0x30A1, 0x00},
    {0x30A2, 0x08},
    {0x30A3, 0x00},
    {0x30A4, 0x20},
    {0x30A5, 0x01}, /* PCLKO gated + VSYNC mode (saves ~125 uA on IOVDD) */
    {0x30A6, 0x02},
    {0x30A7, 0x02},
    {0x30A8, 0x01}, /* enable parallel frame output */
    {0x3510, 0x01}, /* context-A copy of FRAME_OUTPUT_EN */
    {0x30A9, 0x00},
    {0x30AA, 0x02},
    {0x30AB, 0x34},
    {0x30B0, 0x03},
    {0x30C4, 0x10},
    {0x30C5, 0x01},
    {0x30C6, 0xBF},
    {0x30C7, 0x00},
    {0x30C8, 0x00},
    {0x30CB, 0xFF},
    {0x30CC, 0xFF},
    {0x30CD, 0x7F},
    {0x30CE, 0x7F},
    {0x30D3, 0x01},
    {0x30D4, 0xFF},
    {0x30D5, 0x00},
    {0x30D6, 0x40},
    {0x30D7, 0x00},
    {0x30D8, 0xA7},
    {0x30D9, 0x05},
    {0x30DA, 0x01},
    {0x30DB, 0x40},
    {0x30DC, 0x00},
    {0x30DD, 0x27},
    {0x30DE, 0x05},
    {0x30DF, 0x07},
    {0x30E0, 0x40},
    {0x30E1, 0x00},
    {0x30E2, 0x27},
    {0x30E3, 0x05},
    {0x30E4, 0x47},
    {0x30E5, 0x30},
    {0x30E6, 0x00},
    {0x30E7, 0x27},
    {0x30E8, 0x05},
    {0x30E9, 0x87},
    {0x30EA, 0x30},
    {0x30EB, 0x00},
    {0x30EC, 0x27},
    {0x30ED, 0x05},
    {0x30EE, 0x00},
    {0x30EF, 0x40},
    {0x30F0, 0x00},
    {0x30F1, 0xA7},
    {0x30F2, 0x05},
    {0x30F3, 0x01},
    {0x30F4, 0x40},
    {0x30F5, 0x00},
    {0x30F6, 0x27},
    {0x30F7, 0x05},
    {0x30F8, 0x07},
    {0x30F9, 0x40},
    {0x30FA, 0x00},
    {0x30FB, 0x27},
    {0x30FC, 0x05},
    {0x30FD, 0x47},
    {0x30FE, 0x30},
    {0x30FF, 0x00},
    {0x3100, 0x27},
    {0x3101, 0x05},
    {0x3102, 0x87},
    {0x3103, 0x30},
    {0x3104, 0x00},
    {0x3105, 0x27},
    {0x3106, 0x05},
    {0x310B, 0x10},
    {0x3113, 0xA0},
    {0x3114, 0x67},
    {0x3115, 0x42},
    {0x3116, 0x10},
    {0x3117, 0x0A},
    {0x3118, 0x3F},
    /* Datasheet p.29 Note 5: disable internal DVDD LDO when using external 1.2 V DVDD. */
    {0x311A, 0x31},
    {0x311C, 0x10},
    {0x311D, 0x06},
    {0x311E, 0x0F},
    {0x311F, 0x0E},
    {0x3120, 0x0D},
    {0x3121, 0x0F},
    {0x3122, 0x00},
    {0x3123, 0x1D},
    {0x3126, 0x03},
    {0x3128, 0x57},
    {0x312A, 0x11},
    {0x312B, 0x41},
    {0x312E, 0x00},
    {0x312F, 0x00},
    {0x3130, 0x0C},
    {0x3141, 0x2A},
    {0x3142, 0x9F},
    {0x3147, 0x18},
    {0x3149, 0x18},
    {0x314B, 0x01},
    {0x3150, 0x50},
    {0x3152, 0x00},
    {0x3156, 0x2C},
    {0x315A, 0x0A},
    {0x315B, 0x2F},
    {0x315C, 0xE0},
    {0x315F, 0x02},
    {0x3160, 0x1F},
    {0x3163, 0x1F},
    {0x3164, 0x7F},
    {0x3165, 0x7F},
    {0x317B, 0x94},
    {0x317C, 0x00},
    {0x317D, 0x02},
    {0x318C, 0x00},

    /* Pad drive & PCLK polarity (kept at end so nothing above overwrites them). */
    {0x310E, 0x01}, /* D0 slew=0, VLD slew=0, Hi-Z in blanking (low-power IOVDD) */
    {0x310F, 0x00}, /* 8-bit; D[7:4] slew=0, D[3:1] slew=0 */
    {0x3110, 0x00}, /* PCLKO slew=0, res_in_pull0=0 */
    {0x3112, 0x00}, /* data launched on PCLK falling edge */
};

static const hm0360_reg_t s_vga_timing[] = {
    /*
     * VGA 640x480 @ 20.0 fps with 16 MHz XCLK ("race-to-sleep" long V-blank):
     *   - 480 active rows burst out in ~23 ms, leaving ~27 ms V-blank so AVDD
     *     drops from ~2.5 mA -> ~310 uA (saving ~3.3 mW vs 8 MHz XCLK) while
     *     preserving full 50 ms AE headroom and zero image degradation.
     *   - 0x0300=0x38 sets CLK_I2C /8 (saves ~0.2 mW on DVDD), PCLKO /2, CLK_TB /1.
     */
    {0x0300, 0x38},
    {0x0340, 0x04}, /* frame length 0x0412 (1042) -> 16e6 / (1042 * 768) = 19.99 fps */
    {0x0341, 0x12},
    {0x0342, 0x03}, /* line length 0x0300 (768) */
    {0x0343, 0x00},
    {0x3502, 0x04}, /* Context-A mirror of frame length */
    {0x3503, 0x12},
    {0x3504, 0x03}, /* Context-A mirror of line length */
    {0x3505, 0x00},
    {0x2029, 0x04}, /* max integration 0x040E (1038 lines, ~50 ms headroom) */
    {0x202A, 0x0E},
    {0x0380, 0x00}, /* H subsample off */
    {0x0381, 0x00}, /* V subsample off */
    {0x0382, 0x00}, /* no binning */
    {0x3507, 0x00},
    {0x3508, 0x00},
    {0x3030, 0x01}, /* 640x480 window from 656x496 array */
    {0x350D, 0x01},
};

esp_err_t hm0360_read_reg(esp_sccb_io_handle_t io, uint16_t reg, uint8_t *val)
{
    return esp_sccb_transmit_receive_reg_a16v8(io, reg, val);
}

esp_err_t hm0360_write_reg(esp_sccb_io_handle_t io, uint16_t reg, uint8_t val)
{
    esp_err_t err = esp_sccb_transmit_reg_a16v8(io, reg, val);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "write 0x%04x failed: %s", reg, esp_err_to_name(err));
    }
    return err;
}

esp_err_t hm0360_read_id(esp_sccb_io_handle_t io, uint16_t *id)
{
    uint8_t hi = 0;
    uint8_t lo = 0;
    esp_err_t err = hm0360_read_reg(io, 0x0000, &hi);
    if (err != ESP_OK) {
        return err;
    }
    err = hm0360_read_reg(io, 0x0001, &lo);
    if (err != ESP_OK) {
        return err;
    }
    *id = ((uint16_t)hi << 8) | lo;
    return ESP_OK;
}

static esp_err_t hm0360_command_update(esp_sccb_io_handle_t io)
{
    return hm0360_write_reg(io, 0x0104, 0x01);
}

static esp_err_t hm0360_start_bayer_mode(esp_sccb_io_handle_t io, bool vga, int test_pattern)
{
    static const char *const tp_names[] = {
        "color bar", "fade-to-grey", "walking 1's", "solid", "PN9",
    };

    esp_err_t err = hm0360_write_reg(io, 0x0103, 0x01);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    for (size_t i = 0; i < sizeof(s_bayer_qvga) / sizeof(s_bayer_qvga[0]); i++) {
        err = hm0360_write_reg(io, s_bayer_qvga[i].reg, s_bayer_qvga[i].val);
        if (err != ESP_OK) {
            return err;
        }
    }

    if (vga) {
        for (size_t i = 0; i < sizeof(s_vga_timing) / sizeof(s_vga_timing[0]); i++) {
            err = hm0360_write_reg(io, s_vga_timing[i].reg, s_vga_timing[i].val);
            if (err != ESP_OK) {
                return err;
            }
        }
    }

    if (test_pattern >= 0 && test_pattern <= 4) {
        const char *name = tp_names[test_pattern];
        ESP_LOGI(TAG, "test pattern on (%s), AE off", name);
        err = hm0360_write_reg(io, 0x2000, 0x00);
        if (err != ESP_OK) {
            return err;
        }
        /* Bypass 10b->8b compression for raw test patterns. */
        err = hm0360_write_reg(io, 0x102F, 0x80);
        if (err != ESP_OK) {
            return err;
        }
        if (test_pattern == 3) {
            static const uint16_t solid_regs[] = {
                0x0602, 0x0603, 0x0604, 0x0605, 0x0606, 0x0607, 0x0608, 0x0609
            };
            for (size_t i = 0; i < sizeof(solid_regs) / sizeof(solid_regs[0]); i++) {
                err = hm0360_write_reg(io, solid_regs[i], (i & 1) ? 0xFF : 0x03);
                if (err != ESP_OK) {
                    return err;
                }
            }
        }
        /* 0x0601[6:4]=mode, [0]=enable */
        err = hm0360_write_reg(io, 0x0601, (uint8_t)((test_pattern << 4) | 0x01));
        if (err != ESP_OK) {
            return err;
        }
    } else {
        ESP_LOGI(TAG, "live Bayer capture (%s), AE on", vga ? "VGA 640x480" : "QVGA 320x240");
        err = hm0360_write_reg(io, 0x0601, 0x00);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = hm0360_command_update(io);
    if (err != ESP_OK) {
        return err;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    err = hm0360_write_reg(io, 0x0100, 0x01); /* continuous stream */
    if (err != ESP_OK) {
        return err;
    }
    err = hm0360_command_update(io);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t mode = 0, mask = 0, win = 0, cmprs = 0, ldo = 0, pad4 = 0, tp = 0;
    if (hm0360_read_reg(io, 0x0100, &mode) == ESP_OK &&
            hm0360_read_reg(io, 0x30A8, &mask) == ESP_OK &&
            hm0360_read_reg(io, 0x3030, &win) == ESP_OK &&
            hm0360_read_reg(io, 0x102F, &cmprs) == ESP_OK &&
            hm0360_read_reg(io, 0x311A, &ldo) == ESP_OK &&
            hm0360_read_reg(io, 0x310F, &pad4) == ESP_OK &&
            hm0360_read_reg(io, 0x0601, &tp) == ESP_OK) {
        ESP_LOGI(TAG, "streaming %s Bayer mode=0x%02x frame_out=0x%02x win=0x%02x "
                 "cmprs=0x%02x ldo=0x%02x pad4=0x%02x tp=0x%02x",
                 vga ? "VGA" : "QVGA", mode, mask, win, cmprs, ldo, pad4, tp);
    }
    return ESP_OK;
}

esp_err_t hm0360_start_bayer_qvga(esp_sccb_io_handle_t io, int test_pattern)
{
    return hm0360_start_bayer_mode(io, false, test_pattern);
}

esp_err_t hm0360_start_bayer_vga(esp_sccb_io_handle_t io, int test_pattern)
{
    return hm0360_start_bayer_mode(io, true, test_pattern);
}
