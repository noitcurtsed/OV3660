/*
 * SPDX-FileCopyrightText: 2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <fcntl.h>
#include "sdkconfig.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_dev.h"
#include "esp_cache.h"
#include "driver/i2c_master.h"
#include "esp_cam_ctlr.h"
#include "esp_cam_ctlr_dvp.h"
#include "esp_private/esp_cam_dvp.h"
#include "example_config.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#if CONFIG_ESP_CONSOLE_UART
#include "driver/uart_vfs.h"
#endif
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#include "driver/usb_serial_jtag.h"
#include "driver/usb_serial_jtag_vfs.h"
#endif
#include "example_sensor_init.h"
#include "hm0360.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"

static const char *TAG = "dvp_spi_lcd";

#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
static void hm0360_log_ae_status(esp_sccb_io_handle_t hm_io)
{
    if (!hm_io) {
        return;
    }
    uint8_t ae_mean = 0, ae_conv = 0, intg_h = 0, intg_l = 0, again = 0;
    if (hm0360_read_reg(hm_io, 0x205D, &ae_mean) == ESP_OK &&
            hm0360_read_reg(hm_io, 0x2060, &ae_conv) == ESP_OK &&
            hm0360_read_reg(hm_io, 0x0202, &intg_h) == ESP_OK &&
            hm0360_read_reg(hm_io, 0x0203, &intg_l) == ESP_OK &&
            hm0360_read_reg(hm_io, 0x0205, &again) == ESP_OK) {
        ESP_LOGI(TAG, "AE mean=%u converge=0x%02x intg=0x%04x again=0x%02x",
                 ae_mean, ae_conv, ((unsigned)intg_h << 8) | intg_l, again);
    }
}
#endif

#define BUFFER_SIZE         (EXAMPLE_CAM_HRES_RUNTIME * EXAMPLE_CAM_VRES_RUNTIME * EXAMPLE_CAM_BYTES_PER_PIXEL)

typedef struct {
    esp_lcd_panel_handle_t panel_hdl;
    esp_cam_ctlr_trans_t cam_trans;
#if CONFIG_EXAMPLE_ENABLE_LCD
    void *bufs[2];
    uint8_t next_buf;
#endif
} example_cam_context_t;

#if CONFIG_EXAMPLE_ENABLE_LCD
typedef struct {
    void *pix;
    esp_lcd_panel_handle_t panel;
} example_lcd_frame_t;

static QueueHandle_t s_lcd_frame_q;

static void lcd_draw_task(void *arg)
{
    example_lcd_frame_t frame;
    while (xQueueReceive(s_lcd_frame_q, &frame, portMAX_DELAY) == pdTRUE) {
        if (frame.panel && frame.pix) {
            esp_lcd_panel_draw_bitmap(frame.panel, 0, 0, EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME, frame.pix);
        }
    }
}
#endif

static bool s_camera_get_new_vb(esp_cam_ctlr_handle_t handle, esp_cam_ctlr_trans_t *trans, void *user_data);
static bool s_camera_get_finished_trans(esp_cam_ctlr_handle_t handle, esp_cam_ctlr_trans_t *trans, void *user_data);

#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
#define HM0360_SKIP_FRAMES 16
#define HM0360_CLIP_MAX_FRAMES 25

static uint8_t *s_hm_buf[2];
static uint8_t s_hm_next;
#if !CONFIG_EXAMPLE_HM0360_POWER_BENCH && CONFIG_EXAMPLE_HM0360_CLIP_MS == 0
static volatile uint8_t *s_hm_kept;
#endif
static volatile uint32_t s_hm_seen;
static volatile uint8_t *s_hm_last_buf;
static SemaphoreHandle_t s_hm_frame_sem;

#if !CONFIG_EXAMPLE_HM0360_POWER_BENCH && CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
static uint8_t *s_hm_clip_pool[HM0360_CLIP_MAX_FRAMES];
static uint8_t *s_hm_clip_out[HM0360_CLIP_MAX_FRAMES];
static int64_t s_hm_clip_ts_us[HM0360_CLIP_MAX_FRAMES];
static unsigned s_hm_clip_cap;
static volatile unsigned s_hm_clip_next;
static volatile unsigned s_hm_clip_done;
static volatile int64_t s_hm_clip_t0_us;
static volatile bool s_hm_clip_finished;
#endif

#if !CONFIG_EXAMPLE_HM0360_POWER_BENCH
static void console_write_raw(const void *data, size_t len)
{
    const uint8_t *p = data;
    int stalls = 0;
    size_t since_yield = 0;
    while (len > 0) {
        size_t chunk = len > 256 ? 256 : len;
        ssize_t n = write(STDOUT_FILENO, p, chunk);
        if (n <= 0) {
            if (++stalls > 5000) {
                return;
            }
            vTaskDelay(1);
            continue;
        }
        stalls = 0;
        p += n;
        len -= (size_t)n;
        since_yield += (size_t)n;
        if (since_yield >= 4096) {
            since_yield = 0;
            vTaskDelay(1);
        }
    }
}

#if CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
static void hm0360_send_clip(unsigned count, size_t frame_bytes)
{
    int64_t dur_us = (count > 1) ? (s_hm_clip_ts_us[count - 1] - s_hm_clip_ts_us[0]) : 0;
    unsigned dur_ms = (unsigned)(dur_us / 1000);
    double fps = (dur_us > 0 && count > 1) ? ((double)(count - 1) * 1e6 / (double)dur_us) : 0.0;

    ESP_LOGI(TAG, "clip %ux%u frames=%u duration=%u ms (%.2f fps) total=%u bytes",
             EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME,
             count, dur_ms, fps, (unsigned)(count * frame_bytes));
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(100));

#if CONFIG_ESP_CONSOLE_UART
    uart_vfs_dev_port_set_tx_line_endings(CONFIG_ESP_CONSOLE_UART_NUM, ESP_LINE_ENDINGS_LF);
#endif
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF);
#endif

    char header[128];
    int header_len = snprintf(header, sizeof(header),
                              "HM0360_CLIP W=%d H=%d BAYER=BGGR FRAMES=%u DURATION_MS=%u BYTES_PER_FRAME=%u\n",
                              EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME,
                              count, dur_ms, (unsigned)frame_bytes);
    if (header_len > 0) {
        console_write_raw(header, (size_t)header_len);
    }
    for (unsigned i = 0; i < count; i++) {
        uint32_t crc = esp_rom_crc32_le(0, s_hm_clip_out[i], frame_bytes);
        int fh_len = snprintf(header, sizeof(header), "HM0360_F %u %u %08x\n",
                              i, (unsigned)frame_bytes, (unsigned)crc);
        if (fh_len > 0) {
            console_write_raw(header, (size_t)fh_len);
        }
        console_write_raw(s_hm_clip_out[i], frame_bytes);
        console_write_raw("\n", 1);
    }
    const char endmark[] = "HM0360_CLIP_END\n";
    console_write_raw(endmark, sizeof(endmark) - 1);
    fsync(STDOUT_FILENO);
}
#else
static void hm0360_send_frame(const uint8_t *frame, size_t len)
{
    uint32_t nonzero = 0;
    uint8_t lo = 255;
    uint8_t hi = 0;
    for (size_t i = 0; i < len; i++) {
        uint8_t b = frame[i];
        if (b != 0) {
            nonzero++;
        }
        if (b < lo) {
            lo = b;
        }
        if (b > hi) {
            hi = b;
        }
    }
    ESP_LOGI(TAG, "frame %ux%u bytes=%u nonzero=%u min=%u max=%u",
             EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME,
             (unsigned)len, (unsigned)nonzero, lo, hi);
    {
        const unsigned w = EXAMPLE_CAM_HRES_RUNTIME;
        const unsigned h = EXAMPLE_CAM_VRES_RUNTIME;
        unsigned same_rows = 1;
        unsigned bit_seen[8] = {0};
        for (unsigned i = 0; i < len; i++) {
            for (unsigned b = 0; b < 8; b++) {
                if (frame[i] & (1u << b)) {
                    bit_seen[b]++;
                }
            }
        }
        for (unsigned y = 1; y < h; y++) {
            if (memcmp(frame, frame + y * w, w) == 0) {
                same_rows++;
            }
        }
        ESP_LOGI(TAG, "unique-ish rows vs row0: %u/%u different; stuck data bits:%s%s%s%s%s%s%s%s",
                 h - same_rows, h,
                 bit_seen[0] ? "" : " D0", bit_seen[1] ? "" : " D1",
                 bit_seen[2] ? "" : " D2", bit_seen[3] ? "" : " D3",
                 bit_seen[4] ? "" : " D4", bit_seen[5] ? "" : " D5",
                 bit_seen[6] ? "" : " D6", bit_seen[7] ? "" : " D7");
    }
    ESP_LOGI(TAG, "close idf.py monitor, then: python tools/hm0360_grab.py COMx -o frame.ppm");
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(100));

#if CONFIG_ESP_CONSOLE_UART
    uart_vfs_dev_port_set_tx_line_endings(CONFIG_ESP_CONSOLE_UART_NUM, ESP_LINE_ENDINGS_LF);
#endif
#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    usb_serial_jtag_vfs_set_tx_line_endings(ESP_LINE_ENDINGS_LF);
#endif

    char header[80];
    int header_len = snprintf(header, sizeof(header),
                              "HM0360 W=%d H=%d BAYER=BGGR BYTES=%u\n",
                              EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME,
                              (unsigned)len);
    if (header_len > 0) {
        console_write_raw(header, (size_t)header_len);
    }
    console_write_raw(frame, len);
    const char endmark[] = "\nHM0360_END\n";
    console_write_raw(endmark, sizeof(endmark) - 1);
    fsync(STDOUT_FILENO);
}
#endif
#else /* CONFIG_EXAMPLE_HM0360_POWER_BENCH */
static void bench_reply(const char *fmt, ...)
{
    char out[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(out, sizeof(out), fmt, ap);
    va_end(ap);
    if (n > 0) {
        size_t len = (size_t)n < sizeof(out) ? (size_t)n : sizeof(out) - 1;
        usb_serial_jtag_write_bytes(out, len, pdMS_TO_TICKS(200));
    }
}

static void hm0360_run_power_bench(esp_sccb_io_handle_t hm_io, size_t frame_bytes)
{
    usb_serial_jtag_driver_config_t usj_cfg = {
        .rx_buffer_size = 512,
        .tx_buffer_size = 512,
    };
    esp_err_t usj_err = usb_serial_jtag_driver_install(&usj_cfg);
    if (usj_err != ESP_OK && usj_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(usj_err));
    }

    bench_reply("BENCH_READY W=%d H=%d\n", EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME);

    char line[64];
    size_t pos = 0;

    while (1) {
        char ch = 0;
        int n = usb_serial_jtag_read_bytes(&ch, 1, pdMS_TO_TICKS(50));
        if (n <= 0) {
            continue;
        }
        if (ch == '\r') {
            continue;
        }
        if (ch != '\n') {
            if (pos + 1 < sizeof(line)) {
                line[pos++] = ch;
            }
            continue;
        }
        line[pos] = '\0';
        pos = 0;
        if (line[0] == '\0') {
            continue;
        }

        unsigned reg = 0, val = 0;
        if (line[0] == 'P') {
            bench_reply("PONG W=%d H=%d\n", EXAMPLE_CAM_HRES_RUNTIME, EXAMPLE_CAM_VRES_RUNTIME);
        } else if (sscanf(line, "W %x %x", &reg, &val) == 2) {
            esp_err_t e = hm0360_write_reg(hm_io, (uint16_t)reg, (uint8_t)val);
            bench_reply("%s W 0x%04x=0x%02x\n", (e == ESP_OK) ? "OK" : "ERR", reg, val);
        } else if (sscanf(line, "R %x", &reg) == 1) {
            uint8_t v = 0;
            esp_err_t e = hm0360_read_reg(hm_io, (uint16_t)reg, &v);
            bench_reply("%s R 0x%04x=0x%02x\n", (e == ESP_OK) ? "OK" : "ERR", reg, v);
        } else if (line[0] == 'U') {
            esp_err_t e = hm0360_write_reg(hm_io, 0x0104, 0x01);
            bench_reply("%s U\n", (e == ESP_OK) ? "OK" : "ERR");
        } else if (sscanf(line, "X %u", &val) == 1) {
            esp_err_t e = esp_cam_ctlr_dvp_output_clock(0, CAM_CLK_SRC_PLL240M, val);
            bench_reply("%s X %u\n", (e == ESP_OK) ? "OK" : "ERR", val);
        } else if (line[0] == 'S') {
            uint32_t f0 = s_hm_seen;
            int64_t t0 = esp_timer_get_time();
            vTaskDelay(pdMS_TO_TICKS(1000));
            uint32_t f1 = s_hm_seen;
            int64_t t1 = esp_timer_get_time();
            double fps = (t1 > t0) ? ((double)(f1 - f0) * 1e6 / (double)(t1 - t0)) : 0.0;

            uint8_t *buf = (uint8_t *)s_hm_last_buf;
            uint8_t lo = 255, hi = 0, bit_mask = 0;
            uint64_t sum = 0;
            if (buf) {
                esp_cache_msync(buf, frame_bytes, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
                for (size_t i = 0; i < frame_bytes; i += 4) {
                    uint8_t b = buf[i];
                    if (b < lo) lo = b;
                    if (b > hi) hi = b;
                    bit_mask |= b;
                    sum += b;
                }
            }
            double mean = buf ? ((double)sum / (double)(frame_bytes / 4)) : 0.0;
            uint8_t ae_mean = 0, ae_conv = 0;
            hm0360_read_reg(hm_io, 0x205D, &ae_mean);
            hm0360_read_reg(hm_io, 0x2060, &ae_conv);
            bench_reply("STAT fps=%.2f df=%u min=%u max=%u mean=%.1f bits=0x%02x ae=%u conv=%u\n",
                        fps, (unsigned)(f1 - f0), lo, hi, mean, bit_mask, ae_mean, ae_conv);
        } else {
            bench_reply("ERR CMD %s\n", line);
        }
    }
}
#endif
#endif

#if CONFIG_EXAMPLE_ENABLE_LCD
static void lcd_display_init(esp_lcd_panel_handle_t *lcd_panel_hdl, esp_lcd_panel_io_handle_t lcd_io_hdl)
{
    esp_lcd_panel_handle_t panel_handle = NULL;
    //----------LEDC initialization------------//
    const ledc_timer_config_t lcd_timer = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .duty_resolution  = LEDC_TIMER_10_BIT,
        .timer_num        = EXAMPLE_LEDC_LCD_BACKLIGHT,
        .freq_hz          = 5000,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&lcd_timer));
    const ledc_channel_config_t lcd_channel = {
        .gpio_num       = EXAMPLE_LCD_BACKLIGHT,
        .speed_mode     = LEDC_LOW_SPEED_MODE,
        .channel        = LEDC_CHANNEL_0,
        .timer_sel      = EXAMPLE_LEDC_LCD_BACKLIGHT,
        .intr_type      = LEDC_INTR_DISABLE,
        .duty           = 0,
        .hpoint         = 0,
        .flags.output_invert = true,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&lcd_channel));

    //----------SPI initialization------------//
    ESP_LOGI(TAG, "Init SPI bus");
    const spi_bus_config_t bus_cfg = {
        .sclk_io_num = EXAMPLE_LCD_SPI_CLK,
        .mosi_io_num = EXAMPLE_LCD_SPI_MOSI,
        .miso_io_num = GPIO_NUM_NC,
        .quadwp_io_num = GPIO_NUM_NC,
        .quadhd_io_num = GPIO_NUM_NC,
        .max_transfer_sz = BUFFER_SIZE,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(EXAMPLE_LCD_SPI_NUM, &bus_cfg, SPI_DMA_CH_AUTO));

    //----------Panel IO initialization------------//
    ESP_LOGI(TAG, "New panel IO SPI");
    const esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = EXAMPLE_LCD_DC,
        .cs_gpio_num = EXAMPLE_LCD_SPI_CS,
        .pclk_hz = EXAMPLE_LCD_PIXEL_CLOCK_HZ,
        .lcd_cmd_bits = EXAMPLE_LCD_CMD_BITS,
        .lcd_param_bits = EXAMPLE_LCD_PARAM_BITS,
        .spi_mode         = 2,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi(
                        (esp_lcd_spi_bus_handle_t)EXAMPLE_LCD_SPI_NUM,
                        &io_cfg,
                        &lcd_io_hdl
                    ));

    //----------ST7789 Panel initialization------------//
#if CONFIG_EXAMPLE_CAMERA_SENSOR_OV5640 && CONFIG_EXAMPLE_OV5640_LCD_BGR565
    const lcd_rgb_element_order_t lcd_rgb_order = LCD_RGB_ELEMENT_ORDER_BGR;
#else
    const lcd_rgb_element_order_t lcd_rgb_order = LCD_RGB_ELEMENT_ORDER_RGB;
#endif
    ESP_LOGI(TAG, "New ST7789 panel (RGB element order %s)",
             lcd_rgb_order == LCD_RGB_ELEMENT_ORDER_BGR ? "BGR565" : "RGB565");

    const esp_lcd_panel_dev_config_t panel_dev_cfg = {
        .reset_gpio_num   = EXAMPLE_LCD_RST,
        .rgb_ele_order    = lcd_rgb_order,
        .bits_per_pixel   = EXAMPLE_RGB565_BITS_PER_PIXEL,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(lcd_io_hdl, &panel_dev_cfg, &panel_handle));

    ESP_LOGI(TAG, "Reset and init panel");
    esp_lcd_panel_reset(panel_handle);
    esp_lcd_panel_init(panel_handle);
#if CONFIG_EXAMPLE_OV5640_LCD_SWAP_XY
    ESP_LOGI(TAG, "LCD swap_xy enabled (OV5640 QVGA vs portrait ST7789)");
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, true));
#endif
    esp_lcd_panel_invert_color(panel_handle, true);

    ESP_LOGI(TAG, "Turn on display");
    esp_lcd_panel_disp_on_off(panel_handle, true);

    const int brightness = 100;
    uint32_t duty = (1023 * brightness) / 100;
    ESP_ERROR_CHECK(ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0));

    *lcd_panel_hdl = panel_handle;
}
#endif

void app_main(void)
{
    esp_err_t ret = ESP_FAIL;

    esp_lcd_panel_handle_t lcd_panel_hdl = NULL;
#if CONFIG_EXAMPLE_ENABLE_LCD
    esp_lcd_panel_io_handle_t lcd_io_hdl = NULL;
    lcd_display_init(&lcd_panel_hdl, lcd_io_hdl);
#else
    ESP_LOGI(TAG, "LCD disabled (Example Configuration): camera-only mode");
#endif

    //----------CAM Controller Init------------//
    esp_cam_ctlr_handle_t cam_handle = NULL;
    esp_cam_ctlr_dvp_pin_config_t pin_cfg = {
        .data_width = EXAMPLE_DVP_CAM_DATA_WIDTH,
        .data_io = {
            EXAMPLE_DVP_CAM_D0_IO,
            EXAMPLE_DVP_CAM_D1_IO,
            EXAMPLE_DVP_CAM_D2_IO,
            EXAMPLE_DVP_CAM_D3_IO,
            EXAMPLE_DVP_CAM_D4_IO,
            EXAMPLE_DVP_CAM_D5_IO,
            EXAMPLE_DVP_CAM_D6_IO,
            EXAMPLE_DVP_CAM_D7_IO,
        },
        .vsync_io = EXAMPLE_DVP_CAM_VSYNC_IO,
        .de_io = EXAMPLE_DVP_CAM_DE_IO,
        .pclk_io = EXAMPLE_DVP_CAM_PCLK_IO,
        .xclk_io = EXAMPLE_DVP_CAM_XCLK_IO,
    };

    esp_cam_ctlr_dvp_config_t dvp_config = {
        .ctlr_id = 0,
        .clk_src = CAM_CLK_SRC_DEFAULT,
        .h_res = EXAMPLE_CAM_HRES_RUNTIME,
        .v_res = EXAMPLE_CAM_VRES_RUNTIME,
#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
        .input_data_color_type = CAM_CTLR_COLOR_RAW8,
        .cam_data_width = 8,
#elif CONFIG_EXAMPLE_CAM_INPUT_FORMAT_YUV422
        .input_data_color_type = CAM_CTLR_COLOR_YUV422,
#else
        .input_data_color_type = CAM_CTLR_COLOR_RGB565,
#endif
        .dma_burst_size = 64,
        .pin = &pin_cfg,
        .bk_buffer_dis = 1,
        .xclk_freq = EXAMPLE_DVP_CAM_XCLK_FREQ_HZ,
    };

    ret = esp_cam_new_dvp_ctlr(&dvp_config, &cam_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "dvp init fail[%d]", ret);
        return;
    }

    /* DVP driver starts XCLK here; allow SCCB settle before sensor ID probe (OV3660/OV5640). */
    vTaskDelay(pdMS_TO_TICKS(CONFIG_EXAMPLE_CAM_XCLK_SETTLE_MS));

    //--------Allocate Camera Buffer----------//
    size_t cam_buffer_size = EXAMPLE_CAM_HRES_RUNTIME * EXAMPLE_CAM_VRES_RUNTIME * EXAMPLE_CAM_BYTES_PER_PIXEL;
#if CONFIG_EXAMPLE_ENABLE_LCD
    void *cam_buf0 = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
    void *cam_buf1 = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
    if (cam_buf0 == NULL || cam_buf1 == NULL) {
        ESP_LOGE(TAG, "camera buffer alloc fail");
        return;
    }
#elif CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    s_hm_buf[0] = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
    s_hm_buf[1] = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
    if (s_hm_buf[0] == NULL || s_hm_buf[1] == NULL) {
        ESP_LOGE(TAG, "camera buffer alloc fail");
        return;
    }
#if !CONFIG_EXAMPLE_HM0360_POWER_BENCH && CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
    s_hm_clip_cap = 0;
    for (unsigned i = 0; i < HM0360_CLIP_MAX_FRAMES; i++) {
        /* Leave at least 384 KB of PSRAM free for system/heap overhead. */
        if (heap_caps_get_free_size(MALLOC_CAP_SPIRAM) < cam_buffer_size + 384 * 1024) {
            break;
        }
        uint8_t *p = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
        if (p == NULL) {
            break;
        }
        s_hm_clip_pool[s_hm_clip_cap++] = p;
    }
    ESP_LOGI(TAG, "allocated %u clip buffers (%u KB each, %u KB PSRAM free)",
             s_hm_clip_cap, (unsigned)(cam_buffer_size / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
    if (s_hm_clip_cap == 0) {
        ESP_LOGE(TAG, "no PSRAM clip buffers available");
        return;
    }
#endif
    s_hm_frame_sem = xSemaphoreCreateBinary();
    if (s_hm_frame_sem == NULL) {
        ESP_LOGE(TAG, "frame semaphore alloc fail");
        return;
    }
#else
    void *cam_buffer = esp_cam_ctlr_alloc_buffer(cam_handle, cam_buffer_size, EXAMPLE_DVP_CAM_BUF_ALLOC_CAPS);
#endif

    //--------Camera Sensor and SCCB Init-----------//
    example_sensor_config_t cam_sensor_config = {
        .i2c_port_num = I2C_NUM_0,
        .i2c_sda_io_num = EXAMPLE_DVP_CAM_SCCB_SDA_IO,
        .i2c_scl_io_num = EXAMPLE_DVP_CAM_SCCB_SCL_IO,
        .port = ESP_CAM_SENSOR_DVP,
#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
        .format_name = NULL,
#else
        .format_name = EXAMPLE_CAM_FORMAT,
#endif
    };
    example_sensor_handle_t sensor_handle = {
        .sccb_handle = NULL,
        .i2c_bus_handle = NULL,
    };
    esp_err_t sensor_ret = example_sensor_init(&cam_sensor_config, &sensor_handle);
    if (sensor_ret != ESP_OK) {
        ESP_LOGE(TAG, "sensor init failed (%s), not starting DMA", esp_err_to_name(sensor_ret));
        return;
    }

    //--------Register Camera Callbacks----------//
    example_cam_context_t cam_ctx = {
        .panel_hdl = lcd_panel_hdl,
#if !CONFIG_EXAMPLE_ENABLE_LCD && !CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
        .cam_trans = {
            .buffer = cam_buffer,
            .buflen = cam_buffer_size,
        },
#endif
    };
#if CONFIG_EXAMPLE_ENABLE_LCD
    cam_ctx.bufs[0] = cam_buf0;
    cam_ctx.bufs[1] = cam_buf1;
    cam_ctx.next_buf = 0;
    cam_ctx.cam_trans.buflen = cam_buffer_size;

    s_lcd_frame_q = xQueueCreate(2, sizeof(example_lcd_frame_t));
    if (s_lcd_frame_q == NULL) {
        ESP_LOGE(TAG, "lcd frame queue alloc fail");
        return;
    }
    xTaskCreate(lcd_draw_task, "lcd_draw", 4096, NULL, 5, NULL);
#endif

    esp_cam_ctlr_evt_cbs_t cbs = {
        .on_get_new_trans = s_camera_get_new_vb,
        .on_trans_finished = s_camera_get_finished_trans,
    };
    if (esp_cam_ctlr_register_event_callbacks(cam_handle, &cbs, &cam_ctx) != ESP_OK) {
        ESP_LOGE(TAG, "ops register fail");
        return;
    }

    //--------Enable and start Camera Controller----------//
    ESP_ERROR_CHECK(esp_cam_ctlr_enable(cam_handle));

#if CONFIG_EXAMPLE_CAM_INPUT_FORMAT_YUV422 && !CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    ESP_LOGI(TAG, "Configure format conversion: YUV422 -> RGB565");
    // Configure format conversion
    const cam_ctlr_format_conv_config_t conv_cfg = {
        .src_format = CAM_CTLR_COLOR_YUV422,      // Source format: YUV422
        .dst_format = CAM_CTLR_COLOR_RGB565,      // Destination format: RGB565
        .conv_std = COLOR_CONV_STD_RGB_YUV_BT601,
        .data_width = 8,
        .input_range = COLOR_RANGE_LIMIT,
        .output_range = COLOR_RANGE_LIMIT,
    };
    ESP_ERROR_CHECK(esp_cam_ctlr_format_conversion(cam_handle, &conv_cfg));
#endif

    if (esp_cam_ctlr_start(cam_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Driver start fail");
        return;
    }

#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
#if CONFIG_EXAMPLE_HM0360_POWER_BENCH
    vTaskDelay(pdMS_TO_TICKS(500));
    hm0360_log_ae_status(sensor_handle.sccb_handle);
    hm0360_run_power_bench(sensor_handle.sccb_handle, cam_buffer_size);
#else
    if (xSemaphoreTake(s_hm_frame_sem, pdMS_TO_TICKS(15000)) != pdTRUE) {
        ESP_LOGE(TAG, "no HM0360 frame within 15s (check HVLD on GPIO7, VSYNC on GPIO6, PCLK)");
        return;
    }
    hm0360_log_ae_status(sensor_handle.sccb_handle);

    esp_err_t stop_err = esp_cam_ctlr_stop(cam_handle);
    if (stop_err != ESP_OK) {
        ESP_LOGW(TAG, "camera stop: %s", esp_err_to_name(stop_err));
    }
#if CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
    unsigned count = s_hm_clip_done;
    for (unsigned i = 0; i < count; i++) {
        if (esp_cache_msync(s_hm_clip_out[i], cam_buffer_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) {
            ESP_LOGW(TAG, "clip frame %u cache sync failed", i);
        }
    }
    hm0360_send_clip(count, cam_buffer_size);
#else
    uint8_t *kept = (uint8_t *)s_hm_kept;
    if (kept == NULL) {
        ESP_LOGE(TAG, "frame signal without a buffer");
        return;
    }
    if (esp_cache_msync(kept, cam_buffer_size, ESP_CACHE_MSYNC_FLAG_DIR_M2C) != ESP_OK) {
        ESP_LOGW(TAG, "frame cache sync failed");
    }
    hm0360_send_frame(kept, cam_buffer_size);
#endif
#endif
#endif

    while (1) {
        vTaskDelay(1000 / portTICK_PERIOD_MS);
    }
}

static bool s_camera_get_new_vb(esp_cam_ctlr_handle_t handle, esp_cam_ctlr_trans_t *trans, void *user_data)
{
    example_cam_context_t *ctx = (example_cam_context_t *)user_data;
#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    uint8_t *buf;
#if CONFIG_EXAMPLE_HM0360_POWER_BENCH
    buf = s_hm_buf[s_hm_next];
    s_hm_next ^= 1;
#elif CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
    if (s_hm_seen >= HM0360_SKIP_FRAMES && !s_hm_clip_finished && s_hm_clip_next < s_hm_clip_cap) {
        buf = s_hm_clip_pool[s_hm_clip_next++];
    } else {
        buf = s_hm_buf[s_hm_next];
        s_hm_next ^= 1;
    }
#else
    if (s_hm_kept != NULL) {
        buf = (s_hm_buf[0] == (uint8_t *)s_hm_kept) ? s_hm_buf[1] : s_hm_buf[0];
    } else {
        buf = s_hm_buf[s_hm_next];
        s_hm_next ^= 1;
    }
#endif
    ctx->cam_trans.buffer = buf;
    ctx->cam_trans.buflen = BUFFER_SIZE;
    *trans = ctx->cam_trans;
#elif CONFIG_EXAMPLE_ENABLE_LCD
    ctx->cam_trans.buffer = ctx->bufs[ctx->next_buf];
    ctx->cam_trans.buflen = BUFFER_SIZE;
    ctx->next_buf ^= 1;
    *trans = ctx->cam_trans;
#else
    *trans = ctx->cam_trans;
#endif
    (void)handle;
    return false;
}

static bool s_camera_get_finished_trans(esp_cam_ctlr_handle_t handle, esp_cam_ctlr_trans_t *trans, void *user_data)
{
    example_cam_context_t *ctx = (example_cam_context_t *)user_data;
#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    BaseType_t hpw = pdFALSE;
    s_hm_seen++;
    s_hm_last_buf = trans->buffer;
#if CONFIG_EXAMPLE_HM0360_POWER_BENCH
    (void)hpw;
#elif CONFIG_EXAMPLE_HM0360_CLIP_MS > 0
    if (!s_hm_clip_finished && trans->buffer != s_hm_buf[0] && trans->buffer != s_hm_buf[1]) {
        int64_t now = esp_timer_get_time();
        unsigned idx = s_hm_clip_done;
        if (idx < s_hm_clip_cap) {
            s_hm_clip_out[idx] = trans->buffer;
            s_hm_clip_ts_us[idx] = now;
            if (idx == 0) {
                s_hm_clip_t0_us = now;
            }
            s_hm_clip_done = idx + 1;
        }
        const int64_t target_us = (int64_t)CONFIG_EXAMPLE_HM0360_CLIP_MS * 1000LL;
        if (s_hm_clip_done >= s_hm_clip_cap ||
                (s_hm_clip_done > 1 && (now - s_hm_clip_t0_us) >= target_us)) {
            s_hm_clip_finished = true;
            if (s_hm_frame_sem) {
                xSemaphoreGiveFromISR(s_hm_frame_sem, &hpw);
            }
        }
    }
#else
    if (s_hm_kept == NULL && s_hm_seen > HM0360_SKIP_FRAMES) {
        s_hm_kept = trans->buffer;
        if (s_hm_frame_sem) {
            xSemaphoreGiveFromISR(s_hm_frame_sem, &hpw);
        }
    }
#endif
    (void)handle;
    (void)ctx;
    return hpw == pdTRUE;
#elif CONFIG_EXAMPLE_ENABLE_LCD
    BaseType_t hpw = pdFALSE;
    if (ctx->panel_hdl && s_lcd_frame_q) {
        example_lcd_frame_t frame = {
            .pix = trans->buffer,
            .panel = ctx->panel_hdl,
        };
        if (xQueueSendFromISR(s_lcd_frame_q, &frame, &hpw) != pdTRUE) {
            /* LCD slower than sensor: drop frame */
        }
    }
    (void)handle;
    return hpw == pdTRUE;
#else
    (void)handle;
    (void)trans;
    (void)ctx;
    return false;
#endif
}
