#include <stdatomic.h>
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include <sys/stat.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "mp4_writer.h"
#include "video_writer.h"

/* About 6 s of video at 10 Mbit/s */
#define QUEUE_SIZE          (8 * 1024 * 1024)
#define QUEUE_TIMEOUT_MS    10000
#define MAX_HEADER_SIZE     64
/* Room for the pictures until the next key frame and the index of the file */
#define MIN_FREE_BYTES      (32ULL * 1024 * 1024)
#define MIN_USABLE_BYTES    (128ULL * 1024 * 1024)
/* FAT files end at 4 GB; leave room for the index. */
#define MAX_FILE_BYTES      (3900ULL * 1024 * 1024)
/* On a small card, start a new file early enough that overwriting the oldest one keeps half of the video. */
#define MIN_FILES_ON_CARD   2

typedef struct {
    uint32_t frame;
    bool key;
    bool last;                      /* no picture, but the end of the recording */
    uint8_t nal[];
} item_t;

struct video_writer {
    video_writer_config_t config;
    RingbufHandle_t queue;
    SemaphoreHandle_t done;
    volatile bool failed;
    atomic_uint queued;             /* bytes that wait for the card */
    uint64_t max_file_size;
    video_writer_stats_t stats;

    uint8_t sps[MAX_HEADER_SIZE], pps[MAX_HEADER_SIZE];
    size_t sps_size, pps_size;

    mp4_writer_t *mp4;
    char path[64];
    uint32_t file_index;
    uint32_t file_start_frame;
};

static const char *TAG = "video_writer";

static void get_path(const video_writer_t *w, uint32_t index, char *path, size_t size)
{
    snprintf(path, size, "%s/%s%05" PRIu32 VIDEO_FILE_SUFFIX, w->config.mount_point, w->config.file_prefix, index);
}

/* Finds the video with the lowest number and adds up the sizes of all. Only accepts names that this program makes. */
static bool find_oldest_video(const video_writer_t *w, uint32_t *oldest, uint64_t *total_size)
{
    bool found = false;
    struct dirent *entry;
    DIR *dir = opendir(w->config.mount_point);

    *total_size = 0;
    while (dir && (entry = readdir(dir)) != NULL) {
        const size_t prefix_len = strlen(w->config.file_prefix);
        char path[64];
        struct stat st;

        if (strncmp(entry->d_name, w->config.file_prefix, prefix_len) != 0) {
            continue;
        }
        const uint32_t index = strtoul(entry->d_name + prefix_len, NULL, 10);
        get_path(w, index, path, sizeof(path));
        if (strcmp(path + strlen(w->config.mount_point) + 1, entry->d_name) != 0 || stat(path, &st) != 0 || !S_ISREG(st.st_mode)) {
            continue;
        }
        *total_size += (uint32_t)st.st_size;    /* off_t is signed: files over 2 GB look negative */
        if ((w->mp4 == NULL || index != w->file_index) && (!found || index < *oldest)) {
            *oldest = index;
            found = true;
        }
    }
    if (dir) {
        closedir(dir);
    }
    return found;
}

static esp_err_t get_free_bytes(const video_writer_t *w, uint64_t *free_bytes)
{
    uint64_t total_bytes;
    return esp_vfs_fat_info(w->config.mount_point, &total_bytes, free_bytes);
}

/* Deletes the oldest videos until there is room for more. */
static esp_err_t make_room(const video_writer_t *w)
{
    while (true) {
        uint64_t free_bytes, videos_size;
        uint32_t oldest;
        char path[64];

        ESP_RETURN_ON_ERROR(get_free_bytes(w, &free_bytes), TAG, "failed to query the free space");
        if (free_bytes >= MIN_FREE_BYTES) {
            return ESP_OK;
        }
        if (!find_oldest_video(w, &oldest, &videos_size)) {
            ESP_LOGE(TAG, "The card is full and has no older video to overwrite");
            return ESP_ERR_NO_MEM;
        }
        get_path(w, oldest, path, sizeof(path));
        if (unlink(path) != 0) {
            ESP_LOGE(TAG, "Failed to delete %s: %s", path, strerror(errno));
            return ESP_FAIL;
        }
        ESP_LOGW(TAG, "Card full, deleted the oldest video: %s", path);
    }
}

static bool close_file(video_writer_t *w, uint32_t end_frame)
{
    if (w->mp4 == NULL) {
        return true;
    }
    const uint32_t size = mp4_size(w->mp4);
    const bool ok = mp4_close(w->mp4, end_frame - w->file_start_frame);
    w->mp4 = NULL;
    w->stats.size += size;
    if (ok) {
        ESP_LOGI(TAG, "File written: %s, %" PRIu32 " bytes", w->path, size);
    } else {
        ESP_LOGE(TAG, "%s is incomplete: %s", w->path, strerror(errno));
    }
    return ok;
}

static bool open_file(video_writer_t *w)
{
    const mp4_video_t video = {
        .width = w->config.width,
        .height = w->config.height,
        .frame_rate = w->config.frame_rate,
        .sps = w->sps,
        .sps_size = w->sps_size,
        .pps = w->pps,
        .pps_size = w->pps_size,
    };

    w->file_index = w->config.file_index + w->stats.file_count;
    get_path(w, w->file_index, w->path, sizeof(w->path));
    w->mp4 = mp4_open(w->path, &video);
    if (w->mp4 == NULL) {
        ESP_LOGE(TAG, "Failed to create %s: %s", w->path, strerror(errno));
        return false;
    }
    w->stats.file_count++;
    return true;
}

static bool write_picture(video_writer_t *w, const item_t *item, size_t size)
{
    /* Files can only start with a key frame, and that is often enough to look at the free space too. */
    if (item->key) {
        if (make_room(w) != ESP_OK) {
            return false;
        }
        if (w->mp4 && mp4_size(w->mp4) >= w->max_file_size && !close_file(w, item->frame)) {
            return false;
        }
        if (w->mp4 == NULL) {
            if (!open_file(w)) {
                return false;
            }
            w->file_start_frame = item->frame;
        }
    }
    if (!mp4_write(w->mp4, item->nal, size, item->frame - w->file_start_frame, item->key)) {
        ESP_LOGE(TAG, "Failed to write to SD card: %s", strerror(errno));
        return false;
    }
    w->stats.frame_count++;
    return true;
}

static void writer_task(void *arg)
{
    video_writer_t *w = arg;
    bool last = false;

    while (!last) {
        size_t item_size;
        item_t *item = xRingbufferReceive(w->queue, &item_size, portMAX_DELAY);
        last = item->last;

        /* After an error only empty the queue, so that nobody waits for it. */
        if (last) {
            if (!close_file(w, item->frame)) {
                w->failed = true;
            }
        } else if (!w->failed && !write_picture(w, item, item_size - sizeof(item_t))) {
            w->failed = true;
        }
        vRingbufferReturnItem(w->queue, item);
        if (!last) {
            atomic_fetch_sub(&w->queued, item_size);
        }
    }
    xSemaphoreGive(w->done);
    vTaskDelete(NULL);
}

static void free_writer(video_writer_t *w)
{
    if (w->queue) {
        vRingbufferDeleteWithCaps(w->queue);
    }
    if (w->done) {
        vSemaphoreDelete(w->done);
    }
    free(w);
}

esp_err_t video_writer_start(const video_writer_config_t *config, video_writer_t **writer)
{
    uint64_t free_bytes, videos_size;
    uint32_t oldest;
    esp_err_t ret = ESP_OK;
    video_writer_t *w = calloc(1, sizeof(*w));

    ESP_RETURN_ON_FALSE(w, ESP_ERR_INVALID_STATE, TAG, "no memory");
    w->config = *config;
    ESP_GOTO_ON_ERROR(get_free_bytes(w, &free_bytes), fail, TAG, "failed to query the free space");
    find_oldest_video(w, &oldest, &videos_size);
    ESP_GOTO_ON_FALSE(free_bytes + videos_size >= MIN_USABLE_BYTES, ESP_ERR_NO_MEM, fail, TAG, "SD card full, and there are no videos to overwrite");
    w->max_file_size = MIN(MAX_FILE_BYTES, (free_bytes + videos_size) / MIN_FILES_ON_CARD);

    w->queue = xRingbufferCreateWithCaps(QUEUE_SIZE, RINGBUF_TYPE_NOSPLIT, MALLOC_CAP_SPIRAM);
    w->done = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(w->queue && w->done, ESP_ERR_INVALID_STATE, fail, TAG, "no memory");
    ESP_GOTO_ON_FALSE(xTaskCreatePinnedToCore(writer_task, "video_writer", 6144, w, 5, NULL, 1) == pdPASS,
                      ESP_ERR_INVALID_STATE, fail, TAG, "failed to create the task");
    *writer = w;
    return ESP_OK;

fail:
    free_writer(w);
    return ret;
}

static const uint8_t *find_start_code(const uint8_t *from, const uint8_t *end)
{
    static const uint8_t start_code[] = {0, 0, 0, 1};
    for (; from + sizeof(start_code) <= end; from++) {
        if (memcmp(from, start_code, sizeof(start_code)) == 0) {
            return from;
        }
    }
    return NULL;
}

/* Copies the SPS or PPS in front of a key frame. Returns the start of the next NAL unit. */
static const uint8_t *take_header(const uint8_t *nal, const uint8_t *end, uint8_t *header, size_t *header_size)
{
    const uint8_t *next = find_start_code(nal, MIN(end, nal + MAX_HEADER_SIZE + 4));
    if (next == NULL) {
        return NULL;
    }
    if (*header_size == 0) {        /* the writer task reads them once there is a picture */
        memcpy(header, nal, next - nal);
        *header_size = next - nal;
    }
    return next + 4;
}

esp_err_t video_writer_put(video_writer_t *w, const uint8_t *data, size_t size, uint32_t frame)
{
    const uint8_t *const end = data + size;
    const uint8_t *nal = find_start_code(data, MIN(end, data + 4));
    item_t *item;

    if (w->failed) {
        return ESP_FAIL;
    }
    nal = nal ? nal + 4 : NULL;
    while (nal && nal < end && ((*nal & 0x1f) == 7 || (*nal & 0x1f) == 8)) {
        nal = (*nal & 0x1f) == 7 ? take_header(nal, end, w->sps, &w->sps_size) : take_header(nal, end, w->pps, &w->pps_size);
    }
    ESP_RETURN_ON_FALSE(nal && nal < end && w->sps_size && w->pps_size, ESP_FAIL, TAG, "unexpected data from the encoder");

    const size_t item_size = sizeof(item_t) + (end - nal);
    ESP_RETURN_ON_FALSE(xRingbufferSendAcquire(w->queue, (void **)&item, item_size, pdMS_TO_TICKS(QUEUE_TIMEOUT_MS)) == pdTRUE,
                        ESP_FAIL, TAG, "SD card too slow");
    item->frame = frame;
    item->key = (*nal & 0x1f) == 5;
    item->last = false;
    memcpy(item->nal, nal, end - nal);
    const uint32_t queued = atomic_fetch_add(&w->queued, item_size) + item_size;
    xRingbufferSendComplete(w->queue, item);

    w->stats.max_queued = MAX(w->stats.max_queued, queued);
    return ESP_OK;
}

esp_err_t video_writer_stop(video_writer_t *w, uint32_t end_frame, video_writer_stats_t *stats)
{
    const item_t end = {.frame = end_frame, .last = true};

    while (xRingbufferSend(w->queue, &end, sizeof(end), portMAX_DELAY) != pdTRUE) {
    }
    xSemaphoreTake(w->done, portMAX_DELAY);
    *stats = w->stats;
    const esp_err_t err = w->failed ? ESP_FAIL : ESP_OK;
    /* The task may still hold the queue's lock for a moment. */
    vTaskDelay(1);
    free_writer(w);
    return err;
}
