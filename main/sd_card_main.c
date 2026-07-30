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
#include <sys/stat.h>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/i2s_std.h"
#include "esp_timer.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "example_video_common.h"

#if CONFIG_EXAMPLE_FORMAT_MJPEG
#define ENCODE_DEV_PATH        ESP_VIDEO_JPEG_DEVICE_NAME
#define ENCODE_OUTPUT_FORMAT   V4L2_PIX_FMT_JPEG
#define EXAMPLE_FILE_EXTENSION "jpg"
#elif CONFIG_EXAMPLE_FORMAT_H264
#if CONFIG_EXAMPLE_H264_MAX_QP <= CONFIG_EXAMPLE_H264_MIN_QP
#error "CONFIG_EXAMPLE_H264_MAX_QP should larger than CONFIG_EXAMPLE_H264_MIN_QP"
#endif

#define ENCODE_DEV_PATH        ESP_VIDEO_H264_DEVICE_NAME
#define ENCODE_OUTPUT_FORMAT   V4L2_PIX_FMT_H264
#define EXAMPLE_FILE_EXTENSION "bin"
#endif

#define VIDEO_BUFFER_COUNT         2
#define VIDEO_ENCODER_BUFFER_COUNT 1
#define SKIP_STARTUP_FRAME_COUNT   2
#define EXAMPLE_MAX_CHAR_SIZE      64
#define MOUNT_POINT                CONFIG_EXAMPLE_SDMMC_MOUNT_POINT
#define FILE_NAME_PREFIX           "rec_"

/* BOOT button on the ESP32-P4 (P4 uses a different strapping pin than classic ESP32/S2/S3/C3). */
#define BOOT_BUTTON_GPIO           GPIO_NUM_35
#define BUTTON_DEBOUNCE_MS         50
#define BUTTON_POLL_MS             20

/* Stop (or refuse to start) recording once free space on the card drops below this. */
#define MIN_FREE_SPACE_BYTES           (10ULL * 1024 * 1024)
#define FREE_SPACE_CHECK_FRAME_INTERVAL 30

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
    uint8_t *cap_buffer[VIDEO_BUFFER_COUNT];

    int m2m_fd;
    uint8_t *m2m_cap_buffer;

    sd_card_fb_t sd_fb;

    example_storage_handle_t fatfs;
    uint32_t next_file_index;
} image_sd_card_t;

static const char *TAG = "example";
static esp_codec_dev_handle_t s_codec_dev;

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

    fd = open(EXAMPLE_CAM_DEV_PATH, O_RDONLY);
    assert(fd >= 0);

    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QUERYCAP, &capability));
    print_video_device_info(&capability);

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

static esp_err_t init_codec_video(image_sd_card_t *sd)
{
    int fd;
    const char *devpath = ENCODE_DEV_PATH;
    struct v4l2_capability capability;

    fd = open(devpath, O_RDONLY);
    assert(fd >= 0);

    ESP_ERROR_CHECK(ioctl(fd, VIDIOC_QUERYCAP, &capability));
    print_video_device_info(&capability);

#if CONFIG_EXAMPLE_FORMAT_MJPEG
    set_codec_control(fd, V4L2_CID_JPEG_CLASS, V4L2_CID_JPEG_COMPRESSION_QUALITY, CONFIG_EXAMPLE_JPEG_COMPRESSION_QUALITY);
#elif CONFIG_EXAMPLE_FORMAT_H264
    set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, CONFIG_EXAMPLE_H264_I_PERIOD);
    set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_BITRATE, CONFIG_EXAMPLE_H264_BITRATE);
    set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_MIN_QP, CONFIG_EXAMPLE_H264_MIN_QP);
    set_codec_control(fd, V4L2_CID_CODEC_CLASS, V4L2_CID_MPEG_VIDEO_H264_MAX_QP, CONFIG_EXAMPLE_H264_MAX_QP);
#endif

    sd->format = ENCODE_OUTPUT_FORMAT;
    sd->m2m_fd = fd;

    return 0;
}

static void init_boot_button(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << BOOT_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io_conf));
}

static inline bool is_button_pressed(void)
{
    return gpio_get_level(BOOT_BUTTON_GPIO) == 0;
}

/* Blocks until the button has been pressed and released, with simple debounce. */
static void wait_for_button_toggle(void)
{
    while (!is_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));

    while (is_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));
}

/* Scans existing "<prefix><N>.<ext>" files to resume numbering after a reboot instead of colliding/overwriting. */
static uint32_t find_next_file_index(const char *dir_path, const char *prefix, const char *ext)
{
    DIR *dir = opendir(dir_path);
    if (dir == NULL) {
        return 1;
    }

    size_t prefix_len = strlen(prefix);
    char suffix[16];
    snprintf(suffix, sizeof(suffix), ".%s", ext);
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

/* ES8311 codec sits on the same I2C bus as the camera, so this must run after example_video_init(). */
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
        .port = EXAMPLE_MIPI_CSI_SCCB_I2C_PORT,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = example_video_get_i2c_bus_handle(),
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
    size_t written;

    do {
        written = fwrite(data, 1, len, f);
        len -= written;
        data += written;
    } while ( written && len );
    fflush(f);

    return ESP_OK;
}

static esp_err_t example_video_start(image_sd_card_t *sd)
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

    if (sd->format == V4L2_PIX_FMT_JPEG) {
        int fmt_index = 0;
        const uint32_t jpeg_input_formats[] = {
            V4L2_PIX_FMT_RGB565,
            V4L2_PIX_FMT_UYVY,
            V4L2_PIX_FMT_RGB24,
            V4L2_PIX_FMT_GREY
        };
        int jpeg_input_formats_num = sizeof(jpeg_input_formats) / sizeof(jpeg_input_formats[0]);

        while (!capture_fmt) {
            struct v4l2_fmtdesc fmtdesc = {
                .index = fmt_index++,
                .type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
            };

            if (ioctl(sd->cap_fd, VIDIOC_ENUM_FMT, &fmtdesc) != 0) {
                break;
            }

            for (int i = 0; i < jpeg_input_formats_num; i++) {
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
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_S_FMT, &format));

    memset(&req, 0, sizeof(req));
    req.count  = VIDEO_BUFFER_COUNT;
    req.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_REQBUFS, &req));

    for (int i = 0; i < VIDEO_BUFFER_COUNT; i++) {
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

    type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_STREAMON, &type));

    /* Skip the first few frames of the image to get a stable image. */
    for (int i = 0; i < SKIP_STARTUP_FRAME_COUNT; i++) {
        memset(&buf, 0, sizeof(buf));
        buf.type   = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_DQBUF, &buf));
        ESP_ERROR_CHECK(ioctl(sd->cap_fd, VIDIOC_QBUF, &buf));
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

    type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    ioctl(sd->cap_fd, VIDIOC_STREAMOFF, &type);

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
    us = esp_timer_get_time();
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

static esp_err_t store_image_to_sd_card(image_sd_card_t *sd)
{
    char file_name_str[128] = {0};
    sd_card_fb_t *image_fb = NULL;
    FILE *f = NULL;
    struct stat st;

    if (sd_card_low_on_space()) {
        ESP_LOGE(TAG, "SD card free space below %" PRIu64 " MB, refusing to start a new recording",
                 (uint64_t)(MIN_FREE_SPACE_BYTES / (1024 * 1024)));
        return ESP_ERR_NO_MEM;
    }

    int ret = snprintf(file_name_str, sizeof(file_name_str), "%s/%s%05" PRIu32 ".%s",
                        MOUNT_POINT, FILE_NAME_PREFIX, sd->next_file_index, EXAMPLE_FILE_EXTENSION);
    if (ret < 0 || ret >= sizeof(file_name_str)) {
        ESP_LOGE(TAG, "File path too long or formatting error");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "file name:%s", file_name_str);

    if (stat(file_name_str, &st) == 0) {
        /* Delete it if it exists */
        ESP_LOGW(TAG, "Delete original file %s", file_name_str);
        unlink(file_name_str);
    }

    ESP_ERROR_CHECK(example_video_start(sd));

#if CONFIG_EXAMPLE_FORMAT_MJPEG
    f = fopen(file_name_str, "wb");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open file for writing");
        example_video_stop(sd);
        return ESP_FAIL;
    }
    image_fb = example_video_fb_get(sd);
    example_write_file(f, image_fb->buf, image_fb->buf_bytesused);
    example_video_fb_return(sd);
    fclose(f);
    example_video_stop(sd);
    play_recording_started_beep();
#elif CONFIG_EXAMPLE_FORMAT_H264
    f = fopen(file_name_str, "ab");
    if (f == NULL) {
        ESP_LOGE(TAG, "Failed to open file for writing");
        example_video_stop(sd);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Recording... press BOOT again to stop");
    play_recording_started_beep();
    uint32_t frame_count = 0;
    while (!is_button_pressed()) {
        if ((frame_count % FREE_SPACE_CHECK_FRAME_INTERVAL) == 0 && sd_card_low_on_space()) {
            ESP_LOGW(TAG, "SD card almost full, stopping recording automatically");
            break;
        }
        image_fb = example_video_fb_get(sd);
        example_write_file(f, image_fb->buf, image_fb->buf_bytesused);
        example_video_fb_return(sd);
        frame_count++;
    }
    /* Debounce and wait for release so this same press doesn't immediately start the next recording. */
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));
    while (is_button_pressed()) {
        vTaskDelay(pdMS_TO_TICKS(BUTTON_POLL_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(BUTTON_DEBOUNCE_MS));
    fclose(f);
    example_video_stop(sd);
    play_recording_stopped_beep();
#endif
    ESP_LOGI(TAG, "File written");
    sd->next_file_index++;

    return ESP_OK;
}

static esp_err_t init_sd_card(image_sd_card_t *sd)
{
    return example_mount_fatfs_to_mmc(&sd->fatfs);
}

void app_main(void)
{
    image_sd_card_t *sdc = calloc(1, sizeof(image_sd_card_t));
    assert(sdc);

    ESP_ERROR_CHECK(example_video_init());
    init_audio_codec();
    ESP_ERROR_CHECK(init_capture_video(sdc));
    ESP_ERROR_CHECK(init_codec_video(sdc));
    ESP_ERROR_CHECK(init_sd_card(sdc));
    init_boot_button();
    sdc->next_file_index = find_next_file_index(MOUNT_POINT, FILE_NAME_PREFIX, EXAMPLE_FILE_EXTENSION);

    while (1) {
        ESP_LOGI(TAG, "Press BOOT to start recording");
        wait_for_button_toggle();

        esp_err_t err = store_image_to_sd_card(sdc);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Recording failed: %s", esp_err_to_name(err));
        }
    }
}
