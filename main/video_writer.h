/*
 * Saves a stream of H.264 pictures to the SD card in the background, so that a slow card doesn't hold up the camera.
 *
 * A recording is one file, unless it gets too large for that; then it goes on in a new one. When the card is full, the
 * oldest videos make room. Other files are never deleted.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define VIDEO_FILE_SUFFIX ".mp4"

typedef struct video_writer video_writer_t;

typedef struct {
    const char *mount_point;
    const char *file_prefix;
    uint32_t file_index;            /* number of the first file */
    uint32_t width, height;
    uint32_t frame_rate;
} video_writer_config_t;

typedef struct {
    uint32_t file_count;
    uint32_t frame_count;
    uint64_t size;
    uint32_t max_queued;            /* the most data that was waiting for the card, in bytes */
} video_writer_stats_t;

/** Returns ESP_ERR_NO_MEM if there is too little room on the card even without the old videos. */
esp_err_t video_writer_start(const video_writer_config_t *config, video_writer_t **writer);

/**
 * Queues an encoded picture.
 *
 * @param data   picture in Annex B format; key frames come with their SPS and PPS
 * @param frame  when it was taken, in frame times
 * @return ESP_FAIL if saving has failed, which ends the recording
 */
esp_err_t video_writer_put(video_writer_t *writer, const uint8_t *data, size_t size, uint32_t frame);

/** Saves what is still queued and closes the file. */
esp_err_t video_writer_stop(video_writer_t *writer, uint32_t end_frame, video_writer_stats_t *stats);
