#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_cam_sensor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define IMX662_SCCB_ADDR    0x1a
#define IMX662_PID          0x0662      /* made up: the sensor has no ID register */
#define IMX662_SENSOR_NAME  "IMX662"

#define IMX662_FRAME_LINES  1500        /* lines per frame at 25 fps, which is what the H.264 encoder of the ESP32-P4 can keep up with */
#define IMX662_GAIN_1X      16
#define IMX662_MAX_GAIN     480         /* 30x */

esp_cam_sensor_device_t *imx662_detect(esp_cam_sensor_config_t *config);

/** True once an IMX662 has been detected. */
bool imx662_is_present(void);

/**
 * Sets the exposure time in lines (26.7 us each) and the gain in 1/16 steps. Exposures that don't fit in a frame
 * make the frames longer. The sensor has no auto exposure of its own.
 */
esp_err_t imx662_set_exposure(uint32_t lines, uint32_t gain);

#ifdef __cplusplus
}
#endif
