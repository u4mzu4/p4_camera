/*
 * SPDX-FileCopyrightText: 2024-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: ESPRESSIF MIT
 */

#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <inttypes.h>
#include <math.h>
#include <fcntl.h>
#include <dirent.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/errno.h>
#include <sys/param.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "linux/videodev2.h"
#include "esp_video_device.h"
#include "esp_video_ioctl.h"
#include "board.h"
#include "imx662.h"
#include "video_writer.h"

#if CONFIG_EXAMPLE_H264_MAX_QP <= CONFIG_EXAMPLE_H264_MIN_QP
#error "CONFIG_EXAMPLE_H264_MAX_QP should larger than CONFIG_EXAMPLE_H264_MIN_QP"
#endif

#define VIDEO_BUFFER_COUNT         2
/* One picture is being taken, one encoded, and one is spare for when the encoder is late. */
#define RECORDING_BUFFER_COUNT     3
#define MAX_VIDEO_BUFFER_COUNT     3
#define VIDEO_ENCODER_BUFFER_COUNT 1
#define SKIP_STARTUP_FRAME_COUNT   2
#define EXAMPLE_MAX_CHAR_SIZE      64
#define MOUNT_POINT                BOARD_SD_MOUNT_POINT
#define FILE_NAME_PREFIX           "rec_"

/* BOOT button on the ESP32-P4 (P4 uses a different strapping pin than classic ESP32/S2/S3/C3). */
#define BOOT_BUTTON_GPIO           GPIO_NUM_35
#define BUTTON_DEBOUNCE_MS         50
#define BUTTON_POLL_MS             20

/* Stop (or refuse to start) recording once free space on the card drops below this. */
#define MIN_FREE_SPACE_BYTES           (10ULL * 1024 * 1024)
#define FREE_SPACE_CHECK_FRAME_INTERVAL 30

/* How often to look for an SD card while none is mounted. */
#define SD_CARD_RETRY_MS               2000

/* OV5647 on-chip auto exposure (AE). The driver's 800x1280 mode caps the gain at about 2x and the
 * exposure at a fraction of the frame, which leaves indoor pictures almost black. */
#define OV5647_I2C_ADDR          0x36
#define OV5647_I2C_FREQ_HZ       100000
#define OV5647_CHIP_ID           0x5647
#define GAIN_1X                  0x10
#define OV5647_AE_MAX_GAIN       0xf8    /* 15.5x */
/* Average brightness of a well exposed picture, on a linear scale of 0-255 */
#define AE_TARGET_LUMA           0x50
/* A still picture needs no frame rate, so trade noisy gain for up to 30 frame times (1 s) of exposure. */
#define STILL_FRAME_STRETCH      30
#define STILL_SKIP_FRAME_COUNT   3
/* Average brightness in which the exposure is left alone during a series of pictures. */
#define SERIES_LUMA_MIN          0x3c
#define SERIES_LUMA_MAX          0x64

/* The IMX662 has no AE, so the program meters: how many corrections at most, and which brightness is close enough. */
#define IMX662_AE_MAX_STEPS      10
#define IMX662_AE_LUMA_MIN       0x48
#define IMX662_AE_LUMA_MAX       0x58

/* While recording, the exposure is corrected once the picture is this much too bright or dark (ratio), until it is this
 * close. Each frame only corrects a part of the error, because a new setting shows a few frames later. */
#define VIDEO_AE_START_RATIO     1.12f
#define VIDEO_AE_STOP_RATIO      1.03f
#define VIDEO_AE_SPEED           0.10f

/* The gamma_param of the tuning files */
#define PICTURE_GAMMA            0.72f

/* Metering is done when this many frames in a row have a similar exposure, or after the maximum. */
#define AE_STABLE_FRAME_COUNT    5
#define AE_MAX_FRAME_COUNT       60
/* White balance needs time to settle too; meter at least this long. */
#define AWB_MIN_FRAME_COUNT      30

/* ES8311 audio codec (Waveshare P4-Pico speaker), sharing the camera's I2C bus (SCL=8, SDA=7). */
#define AUDIO_I2S_PORT       I2S_NUM_0
#define AUDIO_I2S_MCLK_PIN   GPIO_NUM_13
#define AUDIO_I2S_BCLK_PIN   GPIO_NUM_12
#define AUDIO_I2S_WS_PIN     GPIO_NUM_10
#define AUDIO_I2S_DOUT_PIN   GPIO_NUM_9
#define AUDIO_PA_ENABLE_PIN  GPIO_NUM_53
#define AUDIO_SAMPLE_RATE    16000
#define AUDIO_OUT_VOLUME     70

/**
 * @brief SD card encoder image data format
 */
typedef enum {
    SD_IMG_FORMAT_JPEG,            /*!< JPEG format */
    SD_IMG_FORMAT_H264,            /*!< H264 format */
} sd_image_format_t;

/* SD Card framebuffer type */
typedef struct sd_card_fb {
    uint8_t *buf;
    size_t buf_bytesused;
    sd_image_format_t fmt;
    size_t width;               /*!< Width of the image frame in pixels */
    size_t height;              /*!< Height of the image frame in pixels */
    struct timeval timestamp;   /*!< Timestamp since boot of the frame */
} sd_card_fb_t;

typedef struct image_sd_card {
    int cap_fd;
    uint32_t format;
    bool capturing;
    uint32_t cap_width, cap_height, cap_format;
    uint32_t cap_buffer_count;
    uint8_t *cap_buffer[MAX_VIDEO_BUFFER_COUNT];

    int m2m_fd;
    uint8_t *m2m_cap_buffer;

    sd_card_fb_t sd_fb;

    uint32_t next_file_index;
} image_sd_card_t;

static const char *TAG = "example";
static esp_codec_dev_handle_t s_codec_dev;
static i2c_master_dev_handle_t s_ov5647_dev;
static uint16_t s_ov5647_frame_lines;
/* Settings of the IMX662 and the brightness of the last frame taken with it */
static uint32_t s_imx662_exposure = IMX662_FRAME_LINES / 2;
static uint32_t s_imx662_gain = GAIN_1X;
static uint32_t s_imx662_luma;
static uint32_t s_frame_rate = 30;
/* Set by a press, so that a short one is not missed while a picture is being taken or saved. */
static volatile bool s_button_pressed;

static void print_video_device_info(const struct v4l2_capability *capability)
{
    ESP_LOGI(TAG, "version: %d.%d.%d", (uint16_t)(capability->version >> 16),
             (uint8_t)(capability->version >> 8),
             (uint8_t)capability->version);
    ESP_LOGI(TAG, "driver:  %s", capability->driver);
    ESP_LOGI(TAG, "card:    %s", capability->card);
    ESP_LOGI(TAG, "bus:     %s", capability->bus_info);
    ESP_LOGI(TAG, "capabilities:");
    if (capability->capabilities & V4L2_CAP_VIDEO_CAPTURE) {
        ESP_LOGI(TAG, "\tVIDEO_CAPTURE");
    }
    if (capability->capabilities & V4L2_CAP_READWRITE) {
        ESP_LOGI(TAG, "\tREADWRITE");
    }
    if (capability->capabilities & V4L2_CAP_ASYNCIO) {
        ESP_LOGI(TAG, "\tASYNCIO");
    }
    if (capability->capabilities & V4L2_CAP_STREAMING) {
        ESP_LOGI(TAG, "\tSTREAMING");
    }
    if (capability->capabilities & V4L2_CAP_META_OUTPUT) {
        ESP_LOGI(TAG, "\tMETA_OUTPUT");
    }
    if (capability->capabilities & V4L2_CAP_DEVICE_CAPS) {
        ESP_LOGI(TAG, "device capabilities:");
        if (capability->device_caps & V4L2_CAP_VIDEO_CAPTURE) {
            ESP_LOGI(TAG, "\tVIDEO_CAPTURE");
        }
        if (capability->device_caps & V4L2_CAP_READWRITE) {
            ESP_LOGI(TAG, "\tREADWRITE");
        }
        if (capability->device_caps & V4L2_CAP_ASYNCIO) {
            ESP_LOGI(TAG, "\tASYNCIO");
        }
        if (capability->device_caps & V4L2_CAP_STREAMING) {
            ESP_LOGI(TAG, "\tSTREAMING");
        }
        if (capability->device_caps & V4L2_CAP_META_OUTPUT) {
            ESP_LOGI(TAG, "\tMETA_OUTPUT");
        }
    }
}

static esp_err_t init_capture_video(image_sd_card_t *sd)
{
    int fd;
    struct v4l2_capability capability;

    fd = open(ESP_VIDEO_MIPI_CSI_DEVICE_NAME, O_RDONLY);
    assert(fd >= 0);

    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QUERYCAP, &capability));
    print_video_device_info(&capability);

    struct v4l2_streamparm parm = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
    };
    if (ioctl(fd, VIDIOC_G_PARM, &parm) == 0 && parm.parm.capture.timeperframe.numerator > 0 &&
            parm.parm.capture.timeperframe.denominator > 0) {
        s_frame_rate = parm.parm.capture.timeperframe.denominator / parm.parm.capture.timeperframe.numerator;
    }

    sd->cap_fd = fd;

    return 0;
}

static esp_err_t set_codec_control(int fd, uint32_t ctrl_class, uint32_t id, int32_t value)
{
    struct v4l2_ext_controls controls;
    struct v4l2_ext_control control[1];

    controls.ctrl_class = ctrl_class;
    controls.count = 1;
    controls.controls = control;
    control[0].id = id;
    control[0].value = value;

    if (ioctl(fd, VIDIOC_S_EXT_CTRLS, &controls) != 0) {
        ESP_LOGW(TAG, "failed to set control: %" PRIu32, id);
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* The camera decides what the program does: the IMX662 records video, any other camera takes pictures. */
static bool camera_records_video(void)
{
    return imx662_is_present();
}

static esp_err_t init_codec_video(image_sd_card_t *sd)
{
    int fd;
    const bool video = camera_records_video();
    const char *devpath = video ? ESP_VIDEO_H264_DEVICE_NAME : ESP_VIDEO_JPEG_DEVICE_NAME;
    struct v4l2_capability capability;

    fd = open(devpath, O_RDONLY);
    assert(fd >= 0);

    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QUERYCAP, &capability));
    print_video_device_info(&capability);

    if (video) {
        /* The encoder takes the key frame period for the frame rate too; the bitrate is only right if they match. */
        set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, s_frame_rate);
        set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_BITRATE, CONFIG_EXAMPLE_H264_BITRATE);
        set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, CONFIG_EXAMPLE_H264_MIN_QP);
        set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, CONFIG_EXAMPLE_H264_MAX_QP);
    } else {
        set_codec_control(fd, V4L2_CID_JPEG_CLASS, V4L2_CID_JPEG_COMPRESSION_QUALITY, CONFIG_EXAMPLE_JPEG_COMPRESSION_QUALITY);
    }

    sd->format = video ? V4L2_PIX_FMT_H264 : V4L2_PIX_FMT_JPEG;
    sd->m2m_fd = fd;

    return 0;
}

static void boot_button_isr(void *arg)
{
    s_button_pressed = true;
}

static void init_boot_button(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << BOOT_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    ESP_ERROR_CHECK(gpio_isr_handler_add(BOOT_BUTTON_GPIO, boot_button_isr, NULL));
}

static inline bool is_button_pressed(void)
{
    return gpio_get_level(BOOT_BUTTON_GPIO) == 0;
}

/* Waits until a press is over, so that it doesn't count twice. */
static void wait_for_button_release(void)
{
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));
    while (is_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));
    s_button_pressed = false;
}

/* Blocks until the button has been pressed and released, with simple debounce. */
static void wait_for_button_toggle(void)
{
    while (!is_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    wait_for_button_release();
}

/* Scans existing "<prefix><N><suffix>" files or folders to resume numbering after a reboot instead of colliding/overwriting. */
static uint32_t find_next_file_index(const char *dir_path, const char *prefix, const char *suffix)
{
    DIR *dir = opendir(dir_path);
    if (dir == NULL) {
        return 1;
    }

    size_t prefix_len = strlen(prefix);
    size_t suffix_len = strlen(suffix);

    uint32_t max_index = 0;
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        const char *name = entry->d_name;
        size_t name_len = strlen(name);
        if (name_len <= prefix_len + suffix_len || strncmp(name, prefix, prefix_len) != 0 ||
                strcmp(name + name_len - suffix_len, suffix) != 0) {
            continue;
        }

        char *endptr = NULL;
        unsigned long index = strtoul(name + prefix_len, &endptr, 10);
        if (endptr != name + name_len - suffix_len) {
            continue;
        }
        if (index > max_index) {
            max_index = (uint32_t)index;
        }
    }
    closedir(dir);

    return max_index + 1;
}

static bool sd_card_low_on_space(void)
{
    uint64_t total_bytes, free_bytes;

    if (esp_vfs_fat_info(MOUNT_POINT, &total_bytes, &free_bytes) != ESP_OK) {
        ESP_LOGW(TAG, "Failed to query SD card free space");
        return false;
    }

    return free_bytes < MIN_FREE_SPACE_BYTES;
}

/* ES8311 codec sits on the same I2C bus as the camera, so this must run after board_camera_init(). */
static void init_audio_codec(void)
{
    i2s_chan_handle_t tx_handle;
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(AUDIO_I2S_PORT, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, &tx_handle, NULL));

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = AUDIO_I2S_MCLK_PIN,
            .bclk = AUDIO_I2S_BCLK_PIN,
            .ws   = AUDIO_I2S_WS_PIN,
            .dout = AUDIO_I2S_DOUT_PIN,
            .din  = I2S_GPIO_UNUSED,
        },
    };
    ESP_ERROR_CHECK(i2s_channel_init_std_mode(tx_handle, &std_cfg));

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = AUDIO_I2S_PORT,
        .tx_handle = tx_handle,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);

    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = BOARD_I2C_PORT,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = board_get_i2c_bus(),
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);

    es8311_codec_cfg_t codec_cfg = {
        .ctrl_if = ctrl_if,
        .gpio_if = audio_codec_new_gpio(),
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC,
        .pa_pin = AUDIO_PA_ENABLE_PIN,
        .master_mode = true,
        .use_mclk = true,
        .hw_gain = {
            .pa_voltage = 5.0,
            .codec_dac_voltage = 3.3,
        },
    };
    const audio_codec_if_t *codec_if = es8311_codec_new(&codec_cfg);

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_OUT,
        .codec_if = codec_if,
        .data_if = data_if,
    };
    s_codec_dev = esp_codec_dev_new(&dev_cfg);

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = 1,
        .sample_rate = AUDIO_SAMPLE_RATE,
    };
    if (esp_codec_dev_open(s_codec_dev, &fs) != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "Failed to open audio codec, recording indicator beep will be unavailable");
        s_codec_dev = NULL;
        return;
    }
    esp_codec_dev_set_out_vol(s_codec_dev, AUDIO_OUT_VOLUME);
    /* Keep the codec open and the PA continuously powered (its analog power-up ramp is what
     * caused inconsistent beep volume when toggled per-beep); mute it until a beep plays so
     * it's silent at idle. Muting/unmuting is a fast, consistent digital register write. */
    esp_codec_dev_set_out_mute(s_codec_dev, true);
}

#define BEEP_GAP_MS              60
#define BEEP_TRAILING_SILENCE_MS 100

/* Unmutes, writes a whole sequence of tones separated by silence gaps as a SINGLE buffer/write
 * (splitting it into multiple esp_codec_dev_write() calls produced audible glitches at the
 * boundaries), then mutes again. The codec/PA stay open and powered throughout. */
static void play_tone_sequence(const uint32_t *freqs_hz, const uint32_t *durations_ms,
                                const float *amplitudes, size_t count)
{
    if (s_codec_dev == NULL) {
        return;
    }

    esp_codec_dev_set_out_mute(s_codec_dev, false);

    size_t total_samples = (AUDIO_SAMPLE_RATE * BEEP_TRAILING_SILENCE_MS) / 1000;
    for (size_t i = 0; i < count; i++) {
        total_samples += (AUDIO_SAMPLE_RATE * durations_ms[i]) / 1000;
        if (i + 1 < count) {
            total_samples += (AUDIO_SAMPLE_RATE * BEEP_GAP_MS) / 1000;
        }
    }

    int16_t *samples = calloc(total_samples, sizeof(int16_t));
    if (samples != NULL) {
        size_t offset = 0;
        for (size_t i = 0; i < count; i++) {
            size_t n = (AUDIO_SAMPLE_RATE * durations_ms[i]) / 1000;
            for (size_t j = 0; j < n; j++) {
                samples[offset + j] = (int16_t)(amplitudes[i] * sinf(2.0f * (float)M_PI * freqs_hz[i] * j / AUDIO_SAMPLE_RATE));
            }
            offset += n;
            if (i + 1 < count) {
                /* Gap stays zero-filled (silence) courtesy of calloc. */
                offset += (AUDIO_SAMPLE_RATE * BEEP_GAP_MS) / 1000;
            }
        }
        /* Trailing silence flushes the I2S DMA ring with zeros so it doesn't loop the last
           tone's last (non-zero-crossing) samples forever once writes stop. */
        esp_codec_dev_write(s_codec_dev, samples, total_samples * sizeof(int16_t));
        free(samples);
    }

    esp_codec_dev_set_out_mute(s_codec_dev, true);
}

static void play_recording_started_beep(void)
{
    /* Same tone as the stop beep below (proven to sound clean, undistorted) - a single beep
       vs. a double beep is enough to tell start and stop apart. */
    static const uint32_t freqs[] = {800};
    static const uint32_t durations[] = {150};
    static const float amplitudes[] = {9000.0f};
    play_tone_sequence(freqs, durations, amplitudes, 1);
}

static void play_recording_stopped_beep(void)
{
    static const uint32_t freqs[] = {800, 800};
    static const uint32_t durations[] = {100, 100};
    static const float amplitudes[] = {9000.0f, 9000.0f};
    play_tone_sequence(freqs, durations, amplitudes, 2);
}

static esp_err_t example_write_file(FILE *f, const uint8_t *data, size_t len)
{
    if (fwrite(data, 1, len, f) != len || fflush(f) != 0) {
        ESP_LOGE(TAG, "Failed to write to SD card: %s", strerror(errno));
        return ESP_FAIL;
    }

    return ESP_OK;
}

static esp_err_t ov5647_read16(uint16_t reg, uint16_t *value)
{
    const uint8_t addr[2] = {reg >> 8, reg & 0xff};
    uint8_t data[2];

    esp_err_t err = i2c_master_transmit_receive(s_ov5647_dev, addr, sizeof(addr), data, sizeof(data), 100);
    if (err == ESP_OK) {
        *value = (data[0] << 8) | data[1];
    }
    return err;
}

static esp_err_t ov5647_write(uint16_t reg, uint8_t value)
{
    const uint8_t data[3] = {reg >> 8, reg & 0xff, value};

    return i2c_master_transmit(s_ov5647_dev, data, sizeof(data), 100);
}

static esp_err_t ov5647_write16(uint16_t reg, uint16_t value)
{
    const uint8_t data[4] = {reg >> 8, reg & 0xff, value >> 8, value & 0xff};

    return i2c_master_transmit(s_ov5647_dev, data, sizeof(data), 100);
}

/* Back to auto exposure at the normal frame rate; the longer manual exposures of pictures change both. */
static esp_err_t ov5647_start_auto_exposure(void)
{
    uint16_t value;

    if (s_ov5647_dev == NULL) {
        const i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = OV5647_I2C_ADDR,
            .scl_speed_hz = OV5647_I2C_FREQ_HZ,
        };
        ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(board_get_i2c_bus(), &dev_cfg, &s_ov5647_dev),
                            TAG, "failed to add OV5647 I2C device");
    }

    ESP_RETURN_ON_ERROR(ov5647_read16(0x300a, &value), TAG, "failed to read sensor ID");
    ESP_RETURN_ON_FALSE(value == OV5647_CHIP_ID, ESP_ERR_NOT_SUPPORTED, TAG, "sensor is not an OV5647");

    if (s_ov5647_frame_lines == 0) {
        ESP_RETURN_ON_ERROR(ov5647_read16(0x380e, &s_ov5647_frame_lines), TAG, "failed to read frame length");
        ESP_RETURN_ON_FALSE(s_ov5647_frame_lines > 4, ESP_ERR_INVALID_RESPONSE, TAG, "invalid frame length");
    }
    ESP_RETURN_ON_ERROR(ov5647_write16(0x380e, s_ov5647_frame_lines), TAG, "failed to set frame length");
    ESP_RETURN_ON_ERROR(ov5647_write16(0x3a02, s_ov5647_frame_lines - 4), TAG, "failed to set 60 Hz exposure limit");
    ESP_RETURN_ON_ERROR(ov5647_write16(0x3a14, s_ov5647_frame_lines - 4), TAG, "failed to set 50 Hz exposure limit");
    ESP_RETURN_ON_ERROR(ov5647_write16(0x3a18, OV5647_AE_MAX_GAIN), TAG, "failed to set gain limit");
    return ov5647_write(0x3503, 0x00);
}

/* What the AE is using now: exposure in lines, gain in 1/16 steps and the average picture brightness. */
static esp_err_t ov5647_get_exposure(uint32_t *exposure, uint32_t *gain, uint32_t *luma)
{
    uint16_t high, low, gain_reg, luma_reg;

    ESP_RETURN_ON_ERROR(ov5647_read16(0x3500, &high), TAG, "failed to read exposure");
    ESP_RETURN_ON_ERROR(ov5647_read16(0x3501, &low), TAG, "failed to read exposure");
    ESP_RETURN_ON_ERROR(ov5647_read16(0x350a, &gain_reg), TAG, "failed to read gain");
    ESP_RETURN_ON_ERROR(ov5647_read16(0x5693, &luma_reg), TAG, "failed to read brightness");
    /* 0x3500[3:0], 0x3501, 0x3502[7:4]; the low 4 bits of 0x3502 are fractions of a line. */
    *exposure = (((uint32_t)(high >> 8) & 0x0f) << 12) | (low >> 4);
    *gain = gain_reg & 0x3ff;
    *luma = luma_reg >> 8;
    return ESP_OK;
}

static uint32_t sensor_frame_lines(void)
{
    return imx662_is_present() ? IMX662_FRAME_LINES : s_ov5647_frame_lines;
}

static uint32_t sensor_max_gain(void)
{
    return imx662_is_present() ? IMX662_MAX_GAIN : OV5647_AE_MAX_GAIN;
}

/* Sets total = exposure lines * gain with the longest exposure and the lowest gain that fit in max_stretch frame times. */
static esp_err_t sensor_set_exposure(uint32_t total, uint32_t max_stretch)
{
    const uint32_t frame_lines = sensor_frame_lines();
    const uint32_t max_exposure = frame_lines * max_stretch - 8;
    /* 10 ms: one period of 50 Hz mains light */
    const uint32_t flicker_lines = frame_lines * s_frame_rate / 100;
    uint32_t exposure, gain;

    exposure = MIN(total / GAIN_1X, max_exposure);
    if (exposure > flicker_lines) {
        /* A whole number of periods, also if the last one lacks the few lines that a frame can't expose. */
        exposure = MIN((exposure + 8) / flicker_lines * flicker_lines, max_exposure);
    }
    exposure = MAX(exposure, 1);
    gain = MIN(MAX(total / exposure, GAIN_1X), sensor_max_gain());

    if (max_stretch > 1) {
        ESP_LOGI(TAG, "exposure: %" PRIu32 " ms, gain: %" PRIu32 "/16", exposure * 10 / flicker_lines, gain);
    }

    if (imx662_is_present()) {
        s_imx662_exposure = exposure;
        s_imx662_gain = gain;
        return imx662_set_exposure(exposure, gain);
    }

    /* Don't make the frames longer than the exposure needs. */
    const uint32_t frame_stretch = (exposure + 4 + frame_lines - 1) / frame_lines;

    ESP_RETURN_ON_ERROR(ov5647_write(0x3503, 0x03), TAG, "failed to select manual exposure");
    ESP_RETURN_ON_ERROR(ov5647_write16(0x380e, frame_lines * frame_stretch), TAG, "failed to set frame length");
    ESP_RETURN_ON_ERROR(ov5647_write(0x3500, exposure >> 12), TAG, "failed to set exposure");
    ESP_RETURN_ON_ERROR(ov5647_write16(0x3501, (exposure << 4) & 0xffff), TAG, "failed to set exposure");
    return ov5647_write16(0x350a, gain);
}

/* Back to the normal frame rate, with auto exposure if the sensor has it. */
static esp_err_t sensor_start_metering(void)
{
    if (!imx662_is_present()) {
        return ov5647_start_auto_exposure();
    }
    return sensor_set_exposure(s_imx662_exposure * s_imx662_gain, 1);
}

/* Measures the brightness of a frame for a sensor that doesn't do that itself. */
static void example_measure_frame(const image_sd_card_t *sd, uint32_t index)
{
    static uint8_t linear[256];
    uint32_t sum = 0, count = 0;

    if (!imx662_is_present() || sd->cap_format != V4L2_PIX_FMT_YUV420) {
        return;
    }
    if (linear[255] == 0) {
        for (int i = 0; i < 256; i++) {
            /* Video has black at 16 and white at 235. */
            const float value = MIN(MAX((i - 16) / 219.0f, 0), 1);
            linear[i] = lroundf(255.0f * powf(value, 1 / PICTURE_GAMMA));
        }
    }
    for (uint32_t y = 16; y < sd->cap_height; y += 32) {
        /* Two pixels take three bytes: a color value, then the brightness of both. */
        const uint8_t *line = sd->cap_buffer[index] + y * sd->cap_width * 3 / 2;
        for (uint32_t x = 16; x < sd->cap_width; x += 32) {
            sum += linear[line[x * 3 / 2 + 1]];
            count++;
        }
    }
    s_imx662_luma = sum / count;
}

static void example_skip_frame(image_sd_card_t *sd)
{
    struct v4l2_buffer buf = {
        .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
        .memory = V4L2_MEMORY_MMAP,
    };

    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_DQBUF, &buf));
    example_measure_frame(sd, buf.index);
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_QBUF, &buf));
}

/* Does the work of an AE: tries exposures until the brightness of the frames is right. */
static esp_err_t imx662_meter(image_sd_card_t *sd)
{
    const uint32_t max_total = IMX662_FRAME_LINES * IMX662_MAX_GAIN;
    uint32_t total = s_imx662_exposure * s_imx662_gain;
    int frames = 0;

    for (int i = 0; i < IMX662_AE_MAX_STEPS; i++) {
        ESP_RETURN_ON_ERROR(sensor_set_exposure(total, 1), TAG, "failed to set exposure");
        for (int j = 0; j < sd->cap_buffer_count + STILL_SKIP_FRAME_COUNT; j++, frames++) {
            example_skip_frame(sd);
        }
        if ((s_imx662_luma >= IMX662_AE_LUMA_MIN && s_imx662_luma <= IMX662_AE_LUMA_MAX) ||
                (s_imx662_luma < IMX662_AE_LUMA_MIN && total >= max_total)) {
            break;
        }
        /* At most 8x per step: the brightness of a clipped or black picture says little. */
        const uint32_t luma = MIN(MAX(s_imx662_luma, AE_TARGET_LUMA / 8), AE_TARGET_LUMA * 8);
        total = MIN(MAX(total * AE_TARGET_LUMA / luma, GAIN_1X), max_total);
    }
    for (; frames < AWB_MIN_FRAME_COUNT; frames++) {
        example_skip_frame(sd);
    }
    ESP_LOGI(TAG, "exposure: %" PRIu32 " ms, gain: %" PRIu32 "/16, brightness: %" PRIu32,
             s_imx662_exposure * 1000 / (IMX662_FRAME_LINES * s_frame_rate), s_imx662_gain, s_imx662_luma);
    return ESP_OK;
}

/* Follows the light while recording, in steps that are too small to see. Call it for every frame. */
static void imx662_follow_light(void)
{
    static bool correcting;
    static float total;
    const float max_total = IMX662_FRAME_LINES * IMX662_MAX_GAIN;
    const float ratio = (float)AE_TARGET_LUMA / MAX(s_imx662_luma, 1);
    const float error = MAX(ratio, 1 / ratio);

    if (!correcting) {
        if (error < VIDEO_AE_START_RATIO) {
            return;
        }
        correcting = true;
        total = s_imx662_exposure * s_imx662_gain;
    } else if (error < VIDEO_AE_STOP_RATIO) {
        correcting = false;
        return;
    }
    const float new_total = MIN(MAX(total * powf(MIN(MAX(ratio, 0.1f), 10.0f), VIDEO_AE_SPEED), GAIN_1X), max_total);
    if (new_total != total) {
        total = new_total;
        sensor_set_exposure(total, 1);
    }
}

typedef struct {
    TaskHandle_t task;
    SemaphoreHandle_t done;
    volatile bool stop;
} light_follower_t;

/* Writing the exposure to the sensor takes 5 ms. The encoder leaves less than that of a frame's 40 ms, so the
 * recording can't wait for it. */
static void light_follower_task(void *arg)
{
    light_follower_t *follower = arg;

    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (follower->stop) {
            break;
        }
        imx662_follow_light();
    }
    xSemaphoreGive(follower->done);
    vTaskDelete(NULL);
}

static esp_err_t start_light_follower(light_follower_t *follower)
{
    follower->stop = false;
    follower->done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(follower->done, ESP_ERR_NO_MEM, TAG, "no memory");
    if (xTaskCreatePinnedToCore(light_follower_task, "light", 4096, follower, 5, &follower->task, 1) != pdPASS) {
        vSemaphoreDelete(follower->done);
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static void stop_light_follower(light_follower_t *follower)
{
    follower->stop = true;
    xTaskNotifyGive(follower->task);
    xSemaphoreTake(follower->done, portMAX_DELAY);
    /* The task may still hold the semaphore's lock for a moment. */
    vTaskDelay(1);
    vSemaphoreDelete(follower->done);
}

/* Meters at the normal frame rate, then switches to a longer manual exposure of the same brightness. */
static esp_err_t example_expose_still(image_sd_card_t *sd)
{
    uint32_t exposure = 0, gain = 0, luma = 0, last_total = 0;
    int stable_frames = 0;

    for (int i = 0; i < AE_MAX_FRAME_COUNT && (i < AWB_MIN_FRAME_COUNT || stable_frames < AE_STABLE_FRAME_COUNT); i++) {
        example_skip_frame(sd);
        ESP_RETURN_ON_ERROR(ov5647_get_exposure(&exposure, &gain, &luma), TAG, "failed to read auto exposure");
        const uint32_t total = exposure * gain;
        const uint32_t diff = total > last_total ? total - last_total : last_total - total;
        stable_frames = diff <= total / 32 ? stable_frames + 1 : 0;
        last_total = total;
    }

    uint32_t total = exposure * gain;
    if (luma < AE_TARGET_LUMA && gain >= sensor_max_gain()) {
        /* The AE ran out of range before reaching its target: make up for the rest. */
        total = total * AE_TARGET_LUMA / MAX(luma, 1);
    }
    ESP_RETURN_ON_ERROR(sensor_set_exposure(total, STILL_FRAME_STRETCH), TAG, "failed to set still exposure");
    /* Drop the frames that were started with the old settings. */
    for (int i = 0; i < sd->cap_buffer_count + STILL_SKIP_FRAME_COUNT; i++) {
        example_skip_frame(sd);
    }
    return ESP_OK;
}

/* Prepares the camera for pictures in a format that the encoder understands. */
static esp_err_t example_capture_config(image_sd_card_t *sd)
{
    int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_buffer buf;
    struct v4l2_format format;
    struct v4l2_requestbuffers req;
    struct v4l2_format init_format;
    uint32_t capture_fmt = 0;
    uint32_t width, height;

    ESP_LOGD(TAG, "Video start");

    memset(&init_format, 0, sizeof(struct v4l2_format));
    init_format.type = type;
    if (ioctl(sd->cap_fd, VIDIOC_G_FMT, &init_format) != 0) {
        ESP_LOGE(TAG, "failed to get format");
        return ESP_FAIL;
    }
    /* Use default length and width, refer to the sensor format options in menuconfig. */
    width = init_format.fmt.pix.width;
    height = init_format.fmt.pix.height;

    ESP_LOGI(TAG, "video: %" PRIu32 "x%" PRIu32 ", %" PRIu32 " fps", width, height, s_frame_rate);

    if (sd->format == V4L2_PIX_FMT_JPEG) {
        const uint32_t jpeg_input_formats[] = {
            V4L2_PIX_FMT_UYVY,      /* 8 bits per channel; RGB565 adds visible color noise */
            V4L2_PIX_FMT_RGB565,
            V4L2_PIX_FMT_RGB24,
            V4L2_PIX_FMT_GREY
        };
        int jpeg_input_formats_num = sizeof(jpeg_input_formats) / sizeof(jpeg_input_formats[0]);

        for (int i = 0; i < jpeg_input_formats_num && !capture_fmt; i++) {
            struct v4l2_fmtdesc fmtdesc = {
                .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            };

            for (; ioctl(sd->cap_fd, VIDIOC_ENUM_FMT, &fmtdesc) == 0; fmtdesc.index++) {
                if (jpeg_input_formats[i] == fmtdesc.pixelformat) {
                    capture_fmt = jpeg_input_formats[i];
                    break;
                }
            }
        }

        if (!capture_fmt) {
            ESP_LOGI(TAG, "The camera sensor output pixel format is not supported by JPEG encoder");
            return ESP_ERR_NOT_SUPPORTED;
        }
    } else if (sd->format == V4L2_PIX_FMT_H264) {
        /* Todo, fix input format when h264 encoder supports other formats */
        capture_fmt = V4L2_PIX_FMT_YUV420;
    }

    /* Configure camera interface capture stream */

    memset(&format, 0, sizeof(format));
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = width;
    format.fmt.pix.height = height;
    format.fmt.pix.pixelformat = capture_fmt;
    if (sd->format == V4L2_PIX_FMT_H264) {
        /* What players expect of HD video */
        format.fmt.pix.quantization = V4L2_QUANTIZATION_LIM_RANGE;
        format.fmt.pix.ycbcr_enc = V4L2_YCBCR_ENC_709;
    }
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_S_FMT, &format));

    sd->cap_buffer_count = sd->format == V4L2_PIX_FMT_H264 ? RECORDING_BUFFER_COUNT : VIDEO_BUFFER_COUNT;
    memset(&req, 0, sizeof(req));
    req.count  = sd->cap_buffer_count;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_REQBUFS, &req));

    for (int i = 0; i < sd->cap_buffer_count; i++) {
        memset(&buf, 0, sizeof(buf));
        buf.type        = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory      = V4L2_MEMORY_MMAP;
        buf.index       = i;
        ESP_ERROR_CHECK (ioctl(sd->cap_fd, VIDIOC_QUERYBUF, &buf));

        sd->cap_buffer[i] = (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                            MAP_SHARED, sd->cap_fd, buf.m.offset);
        assert(sd->cap_buffer[i]);

        ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_QBUF, &buf));
    }

    sd->cap_width = width;
    sd->cap_height = height;
    sd->cap_format = capture_fmt;
    return ESP_OK;
}

/* Turns on auto exposure and drops the old pictures.
 *
 * The camera itself is started once and never stopped: restarting it now and then leaves the ISP stuck, with
 * either no more pictures or an endless "fifo overflow" interrupt that ends in a watchdog reset. */
static esp_err_t example_capture_start(image_sd_card_t *sd)
{
    if (!sd->capturing) {
        const int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

        ESP_RETURN_ON_ERROR(example_capture_config(sd), TAG, "failed to configure the camera");
        ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_STREAMON, &type));
        sd->capturing = true;
    }

    if (sensor_start_metering() != ESP_OK) {
        ESP_LOGW(TAG, "Exposure not adjusted, the picture may be dark");
    }

    /* The queue still holds pictures from the last use. */
    for (int i = 0; i < sd->cap_buffer_count + SKIP_STARTUP_FRAME_COUNT; i++) {
        example_skip_frame(sd);
    }
    return ESP_OK;
}

static esp_err_t example_video_start(image_sd_card_t *sd)
{
    int type;
    struct v4l2_buffer buf;
    struct v4l2_format format;
    struct v4l2_requestbuffers req;

    ESP_RETURN_ON_ERROR(example_capture_start(sd), TAG, "failed to start the camera");

    const uint32_t width = sd->cap_width;
    const uint32_t height = sd->cap_height;
    const uint32_t capture_fmt = sd->cap_format;

    /* Configure codec output stream */

    memset(&format, 0, sizeof(format));
    format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    format.fmt.pix.width = width;
    format.fmt.pix.height = height;
    format.fmt.pix.pixelformat = capture_fmt;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_S_FMT, &format));

    memset(&req, 0, sizeof(req));
    req.count  = VIDEO_ENCODER_BUFFER_COUNT;
    req.type   = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    req.memory = V4L2_MEMORY_USERPTR;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_REQBUFS, &req));

    /* Configure codec capture stream */

    memset(&format, 0, sizeof(format));
    format.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    format.fmt.pix.width = width;
    format.fmt.pix.height = height;
    format.fmt.pix.pixelformat = sd->format;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_S_FMT, &format));

    memset(&req, 0, sizeof(req));
    req.count  = 1;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_REQBUFS, &req));

    memset(&buf, 0, sizeof(buf));
    buf.type        = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    buf.memory      = V4L2_MEMORY_MMAP;
    buf.index       = 0;
    ESP_ERROR_CHECK (ioctl(sd->m2m_fd, VIDIOC_QUERYBUF, &buf));

    sd->m2m_cap_buffer = (uint8_t *)mmap(NULL, buf.length, PROT_READ | PROT_WRITE,
                                         MAP_SHARED, sd->m2m_fd, buf.m.offset);
    assert(sd->m2m_cap_buffer);

    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_QBUF, &buf));

    type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_STREAMON, &type));
    type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_STREAMON, &type));

    if ((camera_records_video() ? imx662_meter(sd) : example_expose_still(sd)) != ESP_OK) {
        ESP_LOGW(TAG, "Exposure not adjusted, the picture may be dark");
    }

    /* Init sd encoder frame buffer's basic info. */
    sd->sd_fb.width = width;
    sd->sd_fb.height = height;
    sd->sd_fb.fmt = sd->format == V4L2_PIX_FMT_JPEG ? SD_IMG_FORMAT_JPEG : SD_IMG_FORMAT_H264;

    return ESP_OK;
}

static void example_video_stop(image_sd_card_t *sd)
{
    int type;

    ESP_LOGD(TAG, "Video stop");

    sensor_start_metering();

    type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    ioctl(sd->m2m_fd, VIDIOC_STREAMOFF, &type);
    type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(sd->m2m_fd, VIDIOC_STREAMOFF, &type);
}

static sd_card_fb_t *example_video_fb_get(image_sd_card_t *sd)
{
    struct v4l2_buffer cap_buf;
    struct v4l2_buffer m2m_out_buf;
    struct v4l2_buffer m2m_cap_buf;
    int64_t us;

    ESP_LOGD(TAG, "Video get");
    /*
     * V4L2 M2M(Memory to Memory) Workflow:
     *
     **********************   RAW    ********       *************
     * Encoder            * <------- * V4L2 * <---- * Program   *
     * (e.g. jpeg, h.264) * -------> * M2M  * ----> *           *
     **********************  h264    ********       *************
     *
     *The process of obtaining the encoded data can be briefly described as follows:

     **********  DQBUF
     * cap_fd * -------------> Dequeue a filled (capturing) original image data buffer from the cap_fd’s receive queue.
     **********                                                                     |
     *                                                                              |
     *                                                                              v
     *                                                                      QBUF **********
     * Enqueue the original image buf to m2m_fd output buffer queue <----------- * m2m_fd *
     * |                                                                         **********
     * |
     * v
     **********  DQBUF
     * m2m_fd * -------> Dequeue a filled (capturing) buffer to get the encoded image data from m2m_fd's outgoing queue.
     **********
    */
    memset(&cap_buf, 0, sizeof(cap_buf));
    cap_buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    cap_buf.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_DQBUF, &cap_buf));
    us = esp_timer_get_time();
    example_measure_frame(sd, cap_buf.index);

    memset(&m2m_out_buf, 0, sizeof(m2m_out_buf));
    m2m_out_buf.index  = 0;
    m2m_out_buf.type   = V4L2_BUF_TYPE_VIDEO_OUTPUT;
    m2m_out_buf.memory = V4L2_MEMORY_USERPTR;
    m2m_out_buf.m.userptr = (unsigned long)sd->cap_buffer[cap_buf.index];
    m2m_out_buf.length = cap_buf.bytesused;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_QBUF, &m2m_out_buf));

    memset(&m2m_cap_buf, 0, sizeof(m2m_cap_buf));
    m2m_cap_buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    m2m_cap_buf.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_DQBUF, &m2m_cap_buf));

    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_QBUF, &cap_buf));
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_DQBUF, &m2m_out_buf));
    /* Notes: If multiple m2m buffers are used, 'm2m_cap_buf.index' can be used to get the actual address of buf.
    Here, only one m2m buffer is used, so the address of the m2m buffer is directly referenced.*/
    sd->sd_fb.buf = sd->m2m_cap_buffer;
    sd->sd_fb.buf_bytesused = m2m_cap_buf.bytesused;
    sd->sd_fb.timestamp.tv_sec = us / 1000000UL;;
    sd->sd_fb.timestamp.tv_usec = us % 1000000UL;

    return &sd->sd_fb;
}

static void example_video_fb_return(image_sd_card_t *sd)
{
    struct v4l2_buffer m2m_cap_buf;

    ESP_LOGD(TAG, "Video return");

    m2m_cap_buf.index  = 0;
    m2m_cap_buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    m2m_cap_buf.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->m2m_fd, VIDIOC_QBUF, &m2m_cap_buf));
}

/* Follows the light during a series. Returns true if the exposure has changed. */
static bool example_adjust_exposure(void)
{
    uint32_t exposure, gain, luma;

    if (ov5647_get_exposure(&exposure, &gain, &luma) != ESP_OK || (luma >= SERIES_LUMA_MIN && luma <= SERIES_LUMA_MAX)) {
        return false;
    }
    /* At most 4x per step: the brightness of a clipped or black picture says little. */
    luma = MIN(MAX(luma, AE_TARGET_LUMA / 4), AE_TARGET_LUMA * 4);
    const uint32_t old_total = exposure * gain;
    const uint32_t max_total = (sensor_frame_lines() * STILL_FRAME_STRETCH - 8) * sensor_max_gain();
    const uint32_t total = MIN(old_total * AE_TARGET_LUMA / luma, max_total);
    if (total <= old_total + old_total / 32 && total + old_total / 32 >= old_total) {
        return false;
    }
    return sensor_set_exposure(total, STILL_FRAME_STRETCH) == ESP_OK;
}

static esp_err_t save_picture(image_sd_card_t *sd, const char *path)
{
    const sd_card_fb_t *picture = example_video_fb_get(sd);
    esp_err_t err = ESP_FAIL;

    FILE *f = fopen(path, "wb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open %s: %s", path, strerror(errno));
    } else {
        err = example_write_file(f, picture->buf, picture->buf_bytesused);
        if (fclose(f) != 0) {
            err = ESP_FAIL;
        }
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "File written: %s, %u bytes", path, (unsigned)picture->buf_bytesused);
    } else {
        ESP_LOGE(TAG, "%s is incomplete", path);
    }
    example_video_fb_return(sd);
    return err;
}

/* Takes pictures one after the other, as fast as they can be exposed and saved, until BOOT is pressed again.
 * Each series goes to its own folder: the root folder of a FAT16 card only has room for about 250 pictures. */
static esp_err_t store_picture_series(image_sd_card_t *sd)
{
    char folder[64];
    char path[96];
    uint32_t count = 0;
    int settling_frames = 0;
    esp_err_t err = ESP_OK;

    if (sd_card_low_on_space()) {
        ESP_LOGE(TAG, "SD card free space below %" PRIu64 " MB, refusing to start a new series",
                 (uint64_t)(MIN_FREE_SPACE_BYTES / (1024 * 1024)));
        return ESP_ERR_NO_MEM;
    }

    snprintf(folder, sizeof(folder), "%s/%s%05" PRIu32, MOUNT_POINT, FILE_NAME_PREFIX, sd->next_file_index);
    if (mkdir(folder, 0775) != 0) {
        ESP_LOGE(TAG, "Failed to create %s: %s", folder, strerror(errno));
        return ESP_FAIL;
    }
    sd->next_file_index++;

    ESP_LOGI(TAG, "Taking pictures into %s, press BOOT again to stop", folder);
    play_recording_started_beep();
    ESP_ERROR_CHECK(example_video_start(sd));

    const int64_t start_us = esp_timer_get_time();
    do {
        if (count > 0 && (count % FREE_SPACE_CHECK_FRAME_INTERVAL) == 0 && sd_card_low_on_space()) {
            ESP_LOGW(TAG, "SD card almost full, stopping the series");
            break;
        }

        snprintf(path, sizeof(path), "%s/%05" PRIu32 ".jpg", folder, count + 1);
        err = save_picture(sd, path);
        if (err != ESP_OK) {
            break;
        }
        count++;

        /* A new exposure only shows a few pictures later; don't correct it again before that. */
        if (settling_frames > 0) {
            settling_frames--;
        } else if (example_adjust_exposure()) {
            settling_frames = VIDEO_BUFFER_COUNT + STILL_SKIP_FRAME_COUNT;
        }
    } while (!s_button_pressed);

    const uint32_t elapsed_ms = (esp_timer_get_time() - start_us) / 1000;
    example_video_stop(sd);
    ESP_LOGI(TAG, "Series finished: %" PRIu32 " pictures in %" PRIu32 " ms", count, elapsed_ms);
    if (err == ESP_OK) {
        play_recording_stopped_beep();
    }
    /* The press that stops this series must not start the next one. */
    wait_for_button_release();
    return err;
}
/* Records video until BOOT is pressed again. */
static esp_err_t record_video(image_sd_card_t *sd)
{
    video_writer_t *writer;
    video_writer_stats_t stats;
    light_follower_t follower;
    int64_t start_us = 0;
    uint32_t next_frame = 0, lost_frames = 0;
    esp_err_t err;

    play_recording_started_beep();
    ESP_ERROR_CHECK(example_video_start(sd));

    const video_writer_config_t config = {
        .mount_point = MOUNT_POINT,
        .file_prefix = FILE_NAME_PREFIX,
        .file_index = sd->next_file_index,
        .width = sd->cap_width,
        .height = sd->cap_height,
        .frame_rate = s_frame_rate,
    };
    err = video_writer_start(&config, &writer);
    if (err != ESP_OK) {
        example_video_stop(sd);
        wait_for_button_release();
        return err;
    }

    ESP_ERROR_CHECK(start_light_follower(&follower));

    ESP_LOGI(TAG, "Recording, press BOOT again to stop");
    do {
        const sd_card_fb_t *picture = example_video_fb_get(sd);
        const int64_t now_us = picture->timestamp.tv_sec * 1000000LL + picture->timestamp.tv_usec;
        if (next_frame == 0) {
            start_us = now_us;
        }
        /* Frames that were lost while the encoder was busy must not make the video run faster. */
        const uint32_t frame = MAX(next_frame, ((now_us - start_us) * s_frame_rate + 500000) / 1000000);
        lost_frames += frame - next_frame;
        next_frame = frame + 1;

        err = video_writer_put(writer, picture->buf, picture->buf_bytesused, frame);
        example_video_fb_return(sd);
        xTaskNotifyGive(follower.task);
    } while (err == ESP_OK && !s_button_pressed);

    stop_light_follower(&follower);

    example_video_stop(sd);
    const esp_err_t stop_err = video_writer_stop(writer, next_frame, &stats);
    err = err != ESP_OK ? err : stop_err;
    sd->next_file_index += stats.file_count;
    ESP_LOGI(TAG, "Recording finished: %" PRIu32 " frames in %" PRIu32 " file(s), %" PRIu64 " kB, %" PRIu32 " frames lost, at most %" PRIu32 " kB waited for the card",
             stats.frame_count, stats.file_count, stats.size / 1024, lost_frames, stats.max_queued / 1024);
    if (err == ESP_OK) {
        play_recording_stopped_beep();
    }
    /* The press that stops this recording must not start the next one. */
    wait_for_button_release();
    return err;
}

/* Blocks until an SD card is mounted. The card may be missing at boot or be inserted later, so
 * this must not abort: that would only put the board into a reboot loop. */
static void wait_for_sd_card(image_sd_card_t *sd)
{
    static const char *const noisy_tags[] = {"sdmmc_common", "vfs_fat_sdmmc", BOARD_SD_LOG_TAG};
    esp_err_t last_err = ESP_OK;
    esp_err_t err;

    while ((err = board_sd_mount()) != ESP_OK) {
        if (err != last_err) {
            if (err == ESP_FAIL) {
                ESP_LOGE(TAG, "SD card found but it has no readable FAT filesystem. Format it as FAT32 (exFAT is not supported)");
            } else {
                ESP_LOGE(TAG, "SD card not responding (%s). Is it inserted? Waiting for a card...", esp_err_to_name(err));
            }
            last_err = err;
        }
        /* The drivers log every failed attempt; the reason has already been reported above. */
        for (size_t i = 0; i < sizeof(noisy_tags) / sizeof(noisy_tags[0]); i++) {
            esp_log_level_set(noisy_tags[i], ESP_LOG_NONE);
        }
        vTaskDelay(pdMS_TO_TICKS(SD_CARD_RETRY_MS));
    }

    for (size_t i = 0; i < sizeof(noisy_tags) / sizeof(noisy_tags[0]); i++) {
        esp_log_level_set(noisy_tags[i], CONFIG_LOG_DEFAULT_LEVEL);
    }
    /* A recording is a file, a series of pictures has its own folder. */
    sd->next_file_index = MAX(find_next_file_index(MOUNT_POINT, FILE_NAME_PREFIX, VIDEO_FILE_SUFFIX),
                              find_next_file_index(MOUNT_POINT, FILE_NAME_PREFIX, ""));
    ESP_LOGI(TAG, "SD card mounted");
}

void app_main(void)
{
    image_sd_card_t *sdc = calloc(1, sizeof(image_sd_card_t));
    assert(sdc);

    ESP_ERROR_CHECK(board_camera_init());
    init_audio_codec();
    ESP_ERROR_CHECK(init_capture_video(sdc));
    ESP_ERROR_CHECK(init_codec_video(sdc));
    init_boot_button();
    wait_for_sd_card(sdc);

    while (1) {
        ESP_LOGI(TAG, "Press BOOT to start %s", camera_records_video() ? "recording" : "taking pictures");
        wait_for_button_toggle();

        esp_err_t err = camera_records_video() ? record_video(sdc) : store_picture_series(sdc);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Recording failed: %s", esp_err_to_name(err));
            if (err != ESP_ERR_NO_MEM) {
                /* The card was probably removed or replaced: mount it again. */
                board_sd_unmount();
                wait_for_sd_card(sdc);
            }
        }
    }
}
