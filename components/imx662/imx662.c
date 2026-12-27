/*
 * Sony IMX662 driver for esp_cam_sensor: 1920x1080 RAW10, 25 fps, 2 MIPI lanes, 24 MHz input clock.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_cam_sensor.h"
#include "esp_cam_sensor_detect.h"
#include "esp_sccb_intf.h"
#include "imx662.h"

/* Registers of more than 8 bits have their low byte first. */
#define REG_STANDBY         0x3000
#define REG_HOLD            0x3001
#define REG_XMSTA           0x3002
#define REG_VMAX            0x3028      /* 20 bits: lines per frame */
#define REG_FDG_SEL0        0x3030      /* 1: high conversion gain */
#define REG_SHR0            0x3050      /* 20 bits: exposure = VMAX - SHR0 lines */
#define REG_GAIN            0x3070      /* 0.3 dB steps */
#define REG_BLKLEVEL        0x30dc

#define BLKLEVEL_DEFAULT    0x32
/* The ISP of ESP32-P4 chips before v3 can't subtract a black level, and any offset tints dark areas purple. */
#define BLKLEVEL            0x00
#define SHR0_MIN            8
#define VMAX_MAX            0xffffe
#define HMAX                1980        /* line time in 74.25 MHz clocks */
#define LANE_BIT_RATE       891000000

/* High conversion gain lowers the read noise and counts as 15.3 dB, so use it from there on. */
#define HCG_STEPS           51

typedef struct {
    uint16_t reg;
    uint8_t val;
} imx662_reg_t;

static const char *TAG = "imx662";
static esp_cam_sensor_device_t *s_dev;

static const imx662_reg_t s_regs_1080p[] = {
    {REG_STANDBY, 0x01}, {REG_XMSTA, 0x01},
    {0x3014, 0x04},                     /* input clock: 24 MHz */
    {0x3015, 0x05},                     /* 891 Mbps per lane */
    {0x3040, 0x01},                     /* 2 lanes */
    {0x3018, 0x04},                     /* cut out a window */
    {0x303c, 0x08}, {0x303d, 0x00},     /* first column: 8 */
    {0x303e, 0x80}, {0x303f, 0x07},     /* 1920 columns */
    {0x3044, 0x08}, {0x3045, 0x00},     /* first line: 8 */
    {0x3046, 0x38}, {0x3047, 0x04},     /* 1080 lines */
    {0x301a, 0x00}, {0x301b, 0x00},     /* no HDR, no binning */
    {0x3020, 0x00}, {0x3021, 0x00},     /* no mirroring */
    {0x3022, 0x00}, {0x3023, 0x00},     /* 10-bit conversion and output */
    {0x3a50, 0x62}, {0x3a51, 0x01}, {0x3a52, 0x19}, /* go with the 10-bit conversion */
    {0x302c, HMAX & 0xff}, {0x302d, HMAX >> 8},
    {REG_VMAX, IMX662_FRAME_LINES & 0xff}, {REG_VMAX + 1, IMX662_FRAME_LINES >> 8}, {REG_VMAX + 2, 0x00},
    {REG_SHR0, SHR0_MIN}, {REG_SHR0 + 1, 0x00}, {REG_SHR0 + 2, 0x00},
    {REG_FDG_SEL0, 0x00}, {REG_GAIN, 0x00}, {REG_GAIN + 1, 0x00},
    {REG_BLKLEVEL, BLKLEVEL},
    /* Fixed settings the sensor needs */
    {0x301c, 0x00}, {0x301e, 0x01}, {0x306b, 0x00}, {0x3400, 0x01}, {0x3444, 0xac}, {0x3460, 0x21},
    {0x3492, 0x08}, {0x3b00, 0x39}, {0x3b23, 0x2d}, {0x3b45, 0x04}, {0x3c0a, 0x1f}, {0x3c0b, 0x1e},
    {0x3c38, 0x21}, {0x3c40, 0x06}, {0x3c44, 0x00}, {0x3cb6, 0xd8}, {0x3cc4, 0xda}, {0x3e24, 0x79},
    {0x3e2c, 0x15}, {0x3edc, 0x2d}, {0x4498, 0x05}, {0x449c, 0x19}, {0x449d, 0x00}, {0x449e, 0x32},
    {0x449f, 0x01}, {0x44a0, 0x92}, {0x44a2, 0x91}, {0x44a4, 0x8c}, {0x44a6, 0x87}, {0x44a8, 0x82},
    {0x44aa, 0x78}, {0x44ac, 0x6e}, {0x44ae, 0x69}, {0x44b0, 0x92}, {0x44b2, 0x91}, {0x44b4, 0x8c},
    {0x44b6, 0x87}, {0x44b8, 0x82}, {0x44ba, 0x78}, {0x44bc, 0x6e}, {0x44be, 0x69}, {0x44c1, 0x01},
    {0x44c2, 0x7f}, {0x44c3, 0x01}, {0x44c4, 0x7a}, {0x44c5, 0x01}, {0x44c6, 0x7a}, {0x44c7, 0x01},
    {0x44c8, 0x70}, {0x44c9, 0x01}, {0x44ca, 0x6b}, {0x44cb, 0x01}, {0x44cc, 0x6b}, {0x44cd, 0x01},
    {0x44ce, 0x5c}, {0x44cf, 0x01}, {0x44d0, 0x7f}, {0x44d1, 0x01}, {0x44d2, 0x7f}, {0x44d3, 0x01},
    {0x44d4, 0x7a}, {0x44d5, 0x01}, {0x44d6, 0x7a}, {0x44d7, 0x01}, {0x44d8, 0x70}, {0x44d9, 0x01},
    {0x44da, 0x6b}, {0x44db, 0x01}, {0x44dc, 0x6b}, {0x44dd, 0x01}, {0x44de, 0x5c}, {0x44df, 0x01},
    {0x4534, 0x1c}, {0x4535, 0x03}, {0x4538, 0x1c}, {0x4539, 0x1c}, {0x453a, 0x1c}, {0x453b, 0x1c},
    {0x453c, 0x1c}, {0x453d, 0x1c}, {0x453e, 0x1c}, {0x453f, 0x1c}, {0x4540, 0x1c}, {0x4541, 0x03},
    {0x4542, 0x03}, {0x4543, 0x03}, {0x4544, 0x03}, {0x4545, 0x03}, {0x4546, 0x03}, {0x4547, 0x03},
    {0x4548, 0x03}, {0x4549, 0x03},
};

static const esp_cam_sensor_isp_info_t s_isp_info = {
    .isp_v1_info = {
        .version = SENSOR_ISP_INFO_VERSION_DEFAULT,
        .pclk = 74250000,
        .hts = HMAX,
        .vts = IMX662_FRAME_LINES,
        .exp_def = IMX662_FRAME_LINES - SHR0_MIN,
        .gain_def = 0,
        .bayer_type = ESP_CAM_SENSOR_BAYER_RGGB,
    },
};

static const esp_cam_sensor_format_t s_formats[] = {
    {
        .name = "MIPI_2lane_24Minput_RAW10_1920x1080_25fps",
        .format = ESP_CAM_SENSOR_PIXFORMAT_RAW10,
        .port = ESP_CAM_SENSOR_MIPI_CSI,
        .xclk = 24000000,
        .width = 1920,
        .height = 1080,
        .regs = s_regs_1080p,
        .regs_size = sizeof(s_regs_1080p) / sizeof(s_regs_1080p[0]),
        .fps = 25,
        .isp_info = &s_isp_info,
        .mipi_info = {
            .mipi_clk = LANE_BIT_RATE,
            .lane_num = 2,
            .line_sync_en = false,
        },
    },
};

static esp_err_t write_reg(esp_cam_sensor_device_t *dev, uint16_t reg, uint32_t value, int bytes)
{
    for (int i = 0; i < bytes; i++) {
        ESP_RETURN_ON_ERROR(esp_sccb_transmit_reg_a16v8(dev->sccb_handle, reg + i, value >> (8 * i)),
                            TAG, "failed to write 0x%04x", reg + i);
    }
    return ESP_OK;
}

static esp_err_t set_stream(esp_cam_sensor_device_t *dev, int enable)
{
    if (enable) {
        ESP_RETURN_ON_ERROR(write_reg(dev, REG_STANDBY, 0, 1), TAG, "failed to leave standby");
        vTaskDelay(pdMS_TO_TICKS(30));
        ESP_RETURN_ON_ERROR(write_reg(dev, REG_XMSTA, 0, 1), TAG, "failed to start");
    } else {
        ESP_RETURN_ON_ERROR(write_reg(dev, REG_XMSTA, 1, 1), TAG, "failed to stop");
        ESP_RETURN_ON_ERROR(write_reg(dev, REG_STANDBY, 1, 1), TAG, "failed to enter standby");
    }
    dev->stream_status = enable;
    return ESP_OK;
}

bool imx662_is_present(void)
{
    return s_dev != NULL;
}

esp_err_t imx662_set_exposure(uint32_t lines, uint32_t gain)
{
    ESP_RETURN_ON_FALSE(s_dev, ESP_ERR_INVALID_STATE, TAG, "no sensor");

    /* The frame length and SHR0 have to be even. */
    lines = MIN(MAX(lines, 2), VMAX_MAX - SHR0_MIN) & ~1u;
    const uint32_t vmax = MAX(lines + SHR0_MIN, IMX662_FRAME_LINES);
    gain = MIN(MAX(gain, IMX662_GAIN_1X), IMX662_MAX_GAIN);

    int steps = lroundf(20.0f * log10f((float)gain / IMX662_GAIN_1X) / 0.3f);
    const bool hcg = steps >= HCG_STEPS;
    if (hcg) {
        steps -= HCG_STEPS;
    }

    /* Apply everything at the start of the same frame. */
    esp_err_t err = write_reg(s_dev, REG_HOLD, 1, 1);
    if (err == ESP_OK) {
        err = write_reg(s_dev, REG_VMAX, vmax, 3);
    }
    if (err == ESP_OK) {
        err = write_reg(s_dev, REG_SHR0, vmax - lines, 3);
    }
    if (err == ESP_OK) {
        err = write_reg(s_dev, REG_FDG_SEL0, hcg, 1);
    }
    if (err == ESP_OK) {
        err = write_reg(s_dev, REG_GAIN, steps, 2);
    }
    const esp_err_t release_err = write_reg(s_dev, REG_HOLD, 0, 1);
    return err != ESP_OK ? err : release_err;
}

/* Exposure and gain go through imx662_set_exposure(). */
static esp_err_t query_para_desc(esp_cam_sensor_device_t *dev, esp_cam_sensor_param_desc_t *desc)
{
    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t get_para_value(esp_cam_sensor_device_t *dev, uint32_t id, void *arg, size_t size)
{
    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t set_para_value(esp_cam_sensor_device_t *dev, uint32_t id, const void *arg, size_t size)
{
    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t query_support_formats(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_array_t *formats)
{
    formats->count = sizeof(s_formats) / sizeof(s_formats[0]);
    formats->format_array = s_formats;
    return ESP_OK;
}

static esp_err_t query_support_capability(esp_cam_sensor_device_t *dev, esp_cam_sensor_capability_t *cap)
{
    cap->fmt_raw = 1;
    return ESP_OK;
}

static esp_err_t set_format(esp_cam_sensor_device_t *dev, const esp_cam_sensor_format_t *format)
{
    if (format == NULL) {
        format = &s_formats[0];
    }

    const imx662_reg_t *regs = format->regs;
    for (int i = 0; i < format->regs_size; i++) {
        if (write_reg(dev, regs[i].reg, regs[i].val, 1) != ESP_OK) {
            return ESP_CAM_SENSOR_ERR_FAILED_SET_FORMAT;
        }
    }
    dev->cur_format = format;
    return ESP_OK;
}

static esp_err_t get_format(esp_cam_sensor_device_t *dev, esp_cam_sensor_format_t *format)
{
    if (dev->cur_format == NULL) {
        return ESP_FAIL;
    }
    memcpy(format, dev->cur_format, sizeof(*format));
    return ESP_OK;
}

static esp_err_t priv_ioctl(esp_cam_sensor_device_t *dev, uint32_t cmd, void *arg)
{
    esp_cam_sensor_reg_val_t *reg = arg;
    uint8_t value;
    esp_err_t err;

    switch (cmd) {
    case ESP_CAM_SENSOR_IOC_S_STREAM:
        return set_stream(dev, *(int *)arg);
    case ESP_CAM_SENSOR_IOC_S_REG:
        return write_reg(dev, reg->regaddr, reg->value, 1);
    case ESP_CAM_SENSOR_IOC_G_REG:
        err = esp_sccb_transmit_receive_reg_a16v8(dev->sccb_handle, reg->regaddr, &value);
        if (err == ESP_OK) {
            reg->value = value;
        }
        return err;
    case ESP_CAM_SENSOR_IOC_G_CHIP_ID:
        *(esp_cam_sensor_id_t *)arg = dev->id;
        return ESP_OK;
    default:
        return ESP_OK;
    }
}

static esp_err_t delete_dev(esp_cam_sensor_device_t *dev)
{
    if (dev == s_dev) {
        s_dev = NULL;
    }
    free(dev);
    return ESP_OK;
}

static const esp_cam_sensor_ops_t s_ops = {
    .query_para_desc = query_para_desc,
    .get_para_value = get_para_value,
    .set_para_value = set_para_value,
    .query_support_formats = query_support_formats,
    .query_support_capability = query_support_capability,
    .set_format = set_format,
    .get_format = get_format,
    .priv_ioctl = priv_ioctl,
    .del = delete_dev,
};

esp_cam_sensor_device_t *imx662_detect(esp_cam_sensor_config_t *config)
{
    uint8_t level = 0;

    if (config == NULL) {
        return NULL;
    }

    /* There is no ID register. Put the sensor in standby and check that the black level register works like one. */
    if (esp_sccb_transmit_reg_a16v8(config->sccb_handle, REG_STANDBY, 1) != ESP_OK ||
            esp_sccb_transmit_reg_a16v8(config->sccb_handle, REG_BLKLEVEL, BLKLEVEL_DEFAULT) != ESP_OK ||
            esp_sccb_transmit_receive_reg_a16v8(config->sccb_handle, REG_BLKLEVEL, &level) != ESP_OK ||
            level != BLKLEVEL_DEFAULT) {
        ESP_LOGE(TAG, "not found");
        return NULL;
    }

    esp_cam_sensor_device_t *dev = calloc(1, sizeof(*dev));
    if (dev == NULL) {
        return NULL;
    }
    dev->name = (char *)IMX662_SENSOR_NAME;
    dev->sccb_handle = config->sccb_handle;
    dev->xclk_pin = config->xclk_pin;
    dev->reset_pin = config->reset_pin;
    dev->pwdn_pin = config->pwdn_pin;
    dev->sensor_port = config->sensor_port;
    dev->id.pid = IMX662_PID;
    dev->cur_format = &s_formats[0];
    dev->ops = &s_ops;
    s_dev = dev;
    ESP_LOGI(TAG, "detected");
    return dev;
}

ESP_CAM_SENSOR_DETECT_FN(imx662_detect, ESP_CAM_SENSOR_MIPI_CSI, IMX662_SCCB_ADDR)
{
    ((esp_cam_sensor_config_t *)config)->sensor_port = ESP_CAM_SENSOR_MIPI_CSI;
    return imx662_detect(config);
}
