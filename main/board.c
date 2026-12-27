/*
 * SPDX-FileCopyrightText: 2025-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: ESPRESSIF MIT
 *
 * Reduced to the Waveshare ESP32-P4-Pico from the example_video_common component of esp_video.
 */

#include <stdio.h>
#include "driver/sdmmc_host.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "esp_video_init.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"
#include "board.h"

#define CAMERA_I2C_FREQ_HZ      100000

#define SD_CLK_PIN              43
#define SD_CMD_PIN              44
#define SD_D0_PIN               39
#define SD_D1_PIN               40
#define SD_D2_PIN               41
#define SD_D3_PIN               42
#define SD_LDO_CHANNEL          4       /* powers the card's IO pins */
#define SD_MAX_OPEN_FILES       5

static const char *TAG = "board";
static i2c_master_bus_handle_t s_i2c_bus;
static sd_pwr_ctrl_handle_t s_sd_power;
static sdmmc_card_t *s_sd_card;

esp_err_t board_camera_init(void)
{
    const i2c_master_bus_config_t bus_config = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = BOARD_I2C_SDA_PIN,
        .scl_io_num = BOARD_I2C_SCL_PIN,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &s_i2c_bus), TAG, "failed to initialize the I2C bus");

    /* The camera modules have their own clock, and their reset and power-down pins aren't connected. */
    const esp_video_init_csi_config_t csi_config = {
        .sccb_config = {
            .i2c_handle = s_i2c_bus,
            .freq = CAMERA_I2C_FREQ_HZ,
        },
        .reset_pin = -1,
        .pwdn_pin = -1,
    };
    const esp_video_init_config_t video_config = {
        .csi = &csi_config,
    };
    return esp_video_init(&video_config);
}

i2c_master_bus_handle_t board_get_i2c_bus(void)
{
    return s_i2c_bus;
}

esp_err_t board_sd_mount(void)
{
    ESP_RETURN_ON_FALSE(s_sd_card == NULL, ESP_ERR_INVALID_STATE, BOARD_SD_LOG_TAG, "already mounted");

    const sd_pwr_ctrl_ldo_config_t ldo_config = {
        .ldo_chan_id = SD_LDO_CHANNEL,
    };
    ESP_RETURN_ON_ERROR(sd_pwr_ctrl_new_on_chip_ldo(&ldo_config, &s_sd_power), BOARD_SD_LOG_TAG, "failed to power the card");

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
    host.pwr_ctrl_handle = s_sd_power;

    sdmmc_slot_config_t slot_config = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_config.width = 4;
    slot_config.clk = SD_CLK_PIN;
    slot_config.cmd = SD_CMD_PIN;
    slot_config.d0 = SD_D0_PIN;
    slot_config.d1 = SD_D1_PIN;
    slot_config.d2 = SD_D2_PIN;
    slot_config.d3 = SD_D3_PIN;
    slot_config.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    const esp_vfs_fat_mount_config_t mount_config = {
        .max_files = SD_MAX_OPEN_FILES,
        .format_if_mount_failed = false,
    };
    const esp_err_t err = esp_vfs_fat_sdmmc_mount(BOARD_SD_MOUNT_POINT, &host, &slot_config, &mount_config, &s_sd_card);
    if (err != ESP_OK) {
        s_sd_card = NULL;
        sd_pwr_ctrl_del_on_chip_ldo(s_sd_power);
        s_sd_power = NULL;
        return err;
    }

    sdmmc_card_print_info(stdout, s_sd_card);
    return ESP_OK;
}

esp_err_t board_sd_unmount(void)
{
    ESP_RETURN_ON_FALSE(s_sd_card != NULL, ESP_ERR_INVALID_STATE, BOARD_SD_LOG_TAG, "not mounted");
    ESP_RETURN_ON_ERROR(esp_vfs_fat_sdcard_unmount(BOARD_SD_MOUNT_POINT, s_sd_card), BOARD_SD_LOG_TAG, "failed to unmount the card");
    s_sd_card = NULL;
    ESP_RETURN_ON_ERROR(sd_pwr_ctrl_del_on_chip_ldo(s_sd_power), BOARD_SD_LOG_TAG, "failed to power the card off");
    s_sd_power = NULL;
    return ESP_OK;
}
