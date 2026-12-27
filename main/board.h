/*
 * Waveshare ESP32-P4-Pico: camera connector and microSD slot.
 */
#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

/* The I2C bus is shared by the camera and the ES8311 audio codec. */
#define BOARD_I2C_PORT          0
#define BOARD_I2C_SCL_PIN       8
#define BOARD_I2C_SDA_PIN       7

#define BOARD_SD_MOUNT_POINT    "/sdmmc"
#define BOARD_SD_LOG_TAG        "board_sd"

/* Sets up the I2C bus and the video devices; the camera must be connected. */
esp_err_t board_camera_init(void);

/* Only valid after board_camera_init(). */
i2c_master_bus_handle_t board_get_i2c_bus(void);

/* ESP_FAIL means that there is a card, but no FAT filesystem on it. The card is never formatted. */
esp_err_t board_sd_mount(void);
esp_err_t board_sd_unmount(void);
