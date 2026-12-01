/*
 * SPDX-FileCopyrightText: 2024-2025 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "sdkconfig.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/i2c_master.h"
#include "esp_sccb_intf.h"
#include "esp_sccb_i2c.h"
#include "esp_cam_sensor_detect.h"
#include "example_sensor_init.h"
#include "example_sensor_init_config.h"
#include "hm0360.h"

static const char *TAG = "sensor_init";

#if CONFIG_EXAMPLE_CAM_I2C_PROBE && !CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
static void log_camera_bus_probe(i2c_master_bus_handle_t bus)
{
    static const uint8_t addrs[] = {
        0x30, /* OV2640, many sensors */
        0x36, /* OV5647 / others */
        0x3c, /* OV3660 / OV5640 default */
        0x3d, /* OV3660 alternate SID */
        0x21, /* GC0308 family */
        0x24, /* HM0360 default (I2C_SEL pulled down) */
        0x25, /* HM0360 I2C_SEL0 high */
        0x34, /* HM0360 I2C_SEL1 high */
        0x35, /* HM0360 both I2C_SEL high */
        0x48, /* MT9D111 */
    };
    ESP_LOGI(TAG, "SCCB probe (OV3660/OV5640 often 0x3c; OV3660 alt SID 0x3d):");
    for (unsigned i = 0; i < sizeof(addrs); i++) {
        esp_err_t e = i2c_master_probe(bus, addrs[i], 200);
        ESP_LOGI(TAG, "  7-bit 0x%02x -> %s", addrs[i], esp_err_to_name(e));
    }
}
#endif

esp_err_t example_sensor_init(example_sensor_config_t *sensor_config, example_sensor_handle_t *out_sensor_handle)
{
#if CONFIG_EXAMPLE_CAM_I2C_PROBE
    ESP_LOGI(TAG, "SCCB bus port=%d SDA=%d SCL=%d pullups=%d freq=%d Hz",
               sensor_config->i2c_port_num,
               sensor_config->i2c_sda_io_num,
               sensor_config->i2c_scl_io_num,
               CONFIG_EXAMPLE_CAM_I2C_PULLUP_INTERNAL,
               EXAMPLE_CAM_SCCB_FREQ);
#endif

    //---------------I2C Init------------------//
    i2c_master_bus_config_t i2c_bus_conf = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .sda_io_num = sensor_config->i2c_sda_io_num,
        .scl_io_num = sensor_config->i2c_scl_io_num,
        .i2c_port = sensor_config->i2c_port_num,
        .flags.enable_internal_pullup = CONFIG_EXAMPLE_CAM_I2C_PULLUP_INTERNAL,
    };
    i2c_master_bus_handle_t i2c_bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_conf, &i2c_bus_handle));

#if CONFIG_EXAMPLE_CAM_I2C_PROBE && !CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    log_camera_bus_probe(i2c_bus_handle);
#endif

#if CONFIG_EXAMPLE_CAMERA_SENSOR_HM0360
    static const uint8_t hm_addrs[] = {0x24, 0x25, 0x34, 0x35};
    uint8_t hm_ack[sizeof(hm_addrs)];
    unsigned hm_ack_count = 0;
    ESP_LOGI(TAG, "HM0360 SCCB probe:");
    for (unsigned i = 0; i < sizeof(hm_addrs); i++) {
        esp_err_t probe = i2c_master_probe(i2c_bus_handle, hm_addrs[i], 200);
        ESP_LOGI(TAG, "  7-bit 0x%02x -> %s", hm_addrs[i], esp_err_to_name(probe));
        if (probe == ESP_OK) {
            hm_ack[hm_ack_count++] = hm_addrs[i];
        }
    }

    esp_sccb_io_handle_t hm_io = NULL;
    for (unsigned i = 0; i < hm_ack_count && hm_io == NULL; i++) {
        sccb_i2c_config_t hm_i2c = {
            .scl_speed_hz = EXAMPLE_CAM_SCCB_FREQ,
            .device_address = hm_ack[i],
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        };
        esp_sccb_io_handle_t io = NULL;
        ESP_ERROR_CHECK(sccb_new_i2c_io(i2c_bus_handle, &hm_i2c, &io));

        uint16_t id = 0;
        esp_err_t id_err = hm0360_read_id(io, &id);
        if (id_err == ESP_OK && id == HM0360_CHIP_ID) {
            hm_io = io;
            ESP_LOGI(TAG, "HM0360 connected: addr 0x%02x id 0x%04x", hm_ack[i], id);
        } else {
            ESP_LOGW(TAG, "  addr 0x%02x id %s value 0x%04x (expected 0x%04x)",
                     hm_ack[i], esp_err_to_name(id_err), id, HM0360_CHIP_ID);
            ESP_ERROR_CHECK(esp_sccb_del_i2c_io(io));
        }
    }
    if (hm_io == NULL) {
        ESP_LOGE(TAG, "HM0360 not connected: no chip id 0x%04x on 0x24/0x25/0x34/0x35 "
                 "(check power, XSHUTDOWN, SDA, SCL)", HM0360_CHIP_ID);
        ESP_ERROR_CHECK(i2c_del_master_bus(i2c_bus_handle));
        return ESP_ERR_NOT_FOUND;
    }

#if CONFIG_EXAMPLE_HM0360_TEST_PATTERN
    const int test_pattern = CONFIG_EXAMPLE_HM0360_TEST_PATTERN_SEL;
#else
    const int test_pattern = -1;
#endif
#if CONFIG_EXAMPLE_HM0360_RES_VGA
    esp_err_t start = hm0360_start_bayer_vga(hm_io, test_pattern);
#else
    esp_err_t start = hm0360_start_bayer_qvga(hm_io, test_pattern);
#endif
    if (start != ESP_OK) {
        ESP_LOGE(TAG, "HM0360 start failed: %s", esp_err_to_name(start));
        ESP_ERROR_CHECK(esp_sccb_del_i2c_io(hm_io));
        ESP_ERROR_CHECK(i2c_del_master_bus(i2c_bus_handle));
        return start;
    }
    out_sensor_handle->i2c_bus_handle = i2c_bus_handle;
    out_sensor_handle->sccb_handle = hm_io;
    return ESP_OK;
#else
    esp_err_t ret = ESP_FAIL;

    //---------------SCCB Init------------------//
    esp_cam_sensor_config_t cam_config = {
        .reset_pin = -1,
        .pwdn_pin = -1,
        .xclk_pin = -1,
    };

    esp_cam_sensor_device_t *cam = NULL;
    for (esp_cam_sensor_detect_fn_t *p = &__esp_cam_sensor_detect_fn_array_start; p < &__esp_cam_sensor_detect_fn_array_end; ++p) {
        sccb_i2c_config_t i2c_config = {
            .scl_speed_hz = EXAMPLE_CAM_SCCB_FREQ,
            .device_address = p->sccb_addr,
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        };
        ESP_ERROR_CHECK(sccb_new_i2c_io(i2c_bus_handle, &i2c_config, &cam_config.sccb_handle));

        cam_config.sensor_port = p->port;

        cam = (*(p->detect))(&cam_config);
        if (cam) {
            if (p->port != sensor_config->port) {
                ESP_LOGE(TAG, "detect a camera sensor with mismatched interface");
                return ESP_FAIL;
            }
            break;
        }
        ESP_ERROR_CHECK(esp_sccb_del_i2c_io(cam_config.sccb_handle));
    }

    if (!cam) {
        ESP_LOGE(TAG, "failed to detect camera sensor");
        return ESP_FAIL;
    }

    esp_cam_sensor_format_array_t cam_fmt_array = {0};
    esp_cam_sensor_query_format(cam, &cam_fmt_array);
    const esp_cam_sensor_format_t *parray = cam_fmt_array.format_array;
    for (int i = 0; i < cam_fmt_array.count; i++) {
        ESP_LOGI(TAG, "fmt[%d].name:%s", i, parray[i].name);
    }

    esp_cam_sensor_format_t *cam_cur_fmt = NULL;
    for (int i = 0; i < cam_fmt_array.count; i++) {
        if (!strcmp(parray[i].name, sensor_config->format_name)) {
            cam_cur_fmt = (esp_cam_sensor_format_t *) & (parray[i]);
        }
    }
    if (!cam_cur_fmt) {
        ESP_LOGE(TAG, "Unsupported format");
        ESP_ERROR_CHECK(ESP_ERR_INVALID_ARG);
    }

    ret = esp_cam_sensor_set_format(cam, (const esp_cam_sensor_format_t *) cam_cur_fmt);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Format set fail");
    } else {
        ESP_LOGI(TAG, "Format in use:%s", cam_cur_fmt->name);
    }
    int enable_flag = 1;
    // Set sensor output stream
    ret = esp_cam_sensor_ioctl(cam, ESP_CAM_SENSOR_IOC_S_STREAM, &enable_flag);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Start stream fail");
    }
    ESP_ERROR_CHECK(ret);
    out_sensor_handle->i2c_bus_handle = i2c_bus_handle;
    out_sensor_handle->sccb_handle = cam_config.sccb_handle;
    return ESP_OK;
#endif
}

void example_sensor_deinit(example_sensor_handle_t sensor_handle)
{
    ESP_ERROR_CHECK(esp_sccb_del_i2c_io(sensor_handle.sccb_handle));
    ESP_ERROR_CHECK(i2c_del_master_bus(sensor_handle.i2c_bus_handle));
}
