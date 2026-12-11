idf_component_register(SRCS "dvp_spi_lcd_main.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_mm esp_driver_cam esp_driver_i2c esp_driver_i2s esp_driver_uart esp_driver_usb_serial_jtag vfs esp_lcd esp_timer esp_pm sensor_init hm0360
                       )
