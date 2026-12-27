/*
 * Writes H.264 video into an MP4 file. The index is only written when the file is closed; without it the file doesn't play.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct mp4_writer mp4_writer_t;

typedef struct {
    uint32_t width, height;
    uint32_t frame_rate;
    const uint8_t *sps, *pps;       /* NAL units without start code */
    size_t sps_size, pps_size;
} mp4_video_t;

/** Creates the file. Returns NULL and sets errno on failure. */
mp4_writer_t *mp4_open(const char *path, const mp4_video_t *video);

/**
 * Adds a picture. The first one must be a key frame.
 *
 * @param nal    the slice of the picture, without start code
 * @param frame  when to show it, in frame times since the start of the file
 */
bool mp4_write(mp4_writer_t *mp4, const uint8_t *nal, size_t size, uint32_t frame, bool key);

/** Bytes written so far */
uint32_t mp4_size(const mp4_writer_t *mp4);

/**
 * Writes the index and closes the file, also after an error. Returns false if the file is incomplete.
 *
 * @param end_frame  when the last picture ends
 */
bool mp4_close(mp4_writer_t *mp4, uint32_t end_frame);
