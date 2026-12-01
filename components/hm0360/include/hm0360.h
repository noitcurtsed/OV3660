/*
 * SPDX-FileCopyrightText: 2026
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "esp_sccb_intf.h"

#ifdef __cplusplus
extern "C" {
#endif

/** MODEL_ID at registers 0x0000/0x0001. */
#define HM0360_CHIP_ID 0x0360

/** VGA Bayer still: 640x480 window, no subsampling. */
#define HM0360_VGA_WIDTH   640
#define HM0360_VGA_HEIGHT  480

/** QVGA Bayer still: 640x480 window, 2x subsample. */
#define HM0360_QVGA_WIDTH  320
#define HM0360_QVGA_HEIGHT 240

esp_err_t hm0360_read_reg(esp_sccb_io_handle_t io, uint16_t reg, uint8_t *val);
esp_err_t hm0360_write_reg(esp_sccb_io_handle_t io, uint16_t reg, uint8_t val);

/** Read the 16-bit model id (0x0360 on a real HM0360). */
esp_err_t hm0360_read_id(esp_sccb_io_handle_t io, uint16_t *id);

/**
 * Reset the sensor and start a continuous 8-bit Bayer QVGA (320x240) stream.
 * test_pattern: -1 = lens/AE, else datasheet 0x0601[6:4] mode
 * (0 color bar, 1 fade-grey, 2 walking 1's, 3 solid, 4 PN9).
 */
esp_err_t hm0360_start_bayer_qvga(esp_sccb_io_handle_t io, int test_pattern);

/**
 * Reset the sensor and start a continuous 8-bit Bayer VGA (640x480) stream.
 * test_pattern: -1 = lens/AE, else datasheet 0x0601[6:4] mode.
 */
esp_err_t hm0360_start_bayer_vga(esp_sccb_io_handle_t io, int test_pattern);

#ifdef __cplusplus
}
#endif
