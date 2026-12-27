#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "mp4_writer.h"

#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
/* The SD card driver can only write straight from internal memory. */
#define OUT_ALLOC(size)         heap_caps_malloc(size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL)
#define BIG_REALLOC(ptr, size)  heap_caps_realloc(ptr, size, MALLOC_CAP_SPIRAM)
#else
#define OUT_ALLOC(size)         malloc(size)
#define BIG_REALLOC(ptr, size)  realloc(ptr, size)
#endif

/* Files are written in whole blocks of this size, also at both ends: writing a few bytes into a finished part of the file
 * damaged the 8 kB around them on the SD card that this was tested with. */
#define OUT_SIZE            (32 * 1024)
#define TICKS_PER_FRAME     1000
#define NAL_LENGTH_SIZE     4

typedef struct {
    uint8_t *data;
    size_t size, capacity;
    bool failed;
} buffer_t;

typedef struct {
    uint32_t offset, size, frame;
    bool key;
} index_entry_t;

struct mp4_writer {
    int fd;
    bool failed;
    uint8_t *out;
    uint8_t *first_block;           /* kept until the size of the video is known */
    size_t out_used;
    uint32_t written;               /* bytes in the file, without those in out */
    uint32_t mdat;                  /* offset of the box with the pictures */
    uint32_t end_frame;
    mp4_video_t video;
    uint8_t *headers;               /* copy of SPS and PPS */
    index_entry_t *index;
    size_t index_count, index_capacity;
};

/* ---- boxes ---- */

static void put(buffer_t *b, const void *data, size_t size)
{
    if (b->size + size > b->capacity) {
        const size_t capacity = (b->size + size) * 3 / 2 + 1024;
        uint8_t *grown = b->failed ? NULL : BIG_REALLOC(b->data, capacity);
        if (grown == NULL) {
            b->failed = true;
            return;
        }
        b->data = grown;
        b->capacity = capacity;
    }
    if (data) {
        memcpy(b->data + b->size, data, size);
    } else {
        memset(b->data + b->size, 0, size);
    }
    b->size += size;
}

static void put8(buffer_t *b, uint8_t value)
{
    put(b, &value, 1);
}

static void put16(buffer_t *b, uint16_t value)
{
    const uint8_t bytes[] = {value >> 8, value};
    put(b, bytes, sizeof(bytes));
}

static void store32(uint8_t *bytes, uint32_t value)
{
    bytes[0] = value >> 24;
    bytes[1] = value >> 16;
    bytes[2] = value >> 8;
    bytes[3] = value;
}

static void put32(buffer_t *b, uint32_t value)
{
    uint8_t bytes[4];
    store32(bytes, value);
    put(b, bytes, sizeof(bytes));
}

static void put_zeros(buffer_t *b, size_t size)
{
    put(b, NULL, size);
}

/* Returns where the box starts, for end_box(). */
static size_t begin_box(buffer_t *b, const char *type)
{
    const size_t start = b->size;
    put32(b, 0);
    put(b, type, 4);
    return start;
}

static size_t begin_full_box(buffer_t *b, const char *type, uint8_t version, uint32_t flags)
{
    const size_t start = begin_box(b, type);
    put32(b, (uint32_t)version << 24 | flags);
    return start;
}

static void end_box(buffer_t *b, size_t start)
{
    if (!b->failed) {
        store32(b->data + start, b->size - start);
    }
}

static void put_matrix(buffer_t *b)
{
    static const uint32_t matrix[] = {0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000};
    for (size_t i = 0; i < 9; i++) {
        put32(b, matrix[i]);
    }
}

static void put_sample_description(buffer_t *b, const mp4_video_t *video)
{
    const size_t stsd = begin_full_box(b, "stsd", 0, 0);
    put32(b, 1);
    const size_t avc1 = begin_box(b, "avc1");
    put_zeros(b, 6);
    put16(b, 1);                    /* data reference */
    put_zeros(b, 16);
    put16(b, video->width);
    put16(b, video->height);
    put32(b, 0x480000);             /* 72 dpi */
    put32(b, 0x480000);
    put32(b, 0);
    put16(b, 1);                    /* pictures per sample */
    put_zeros(b, 32);
    put16(b, 24);
    put16(b, 0xffff);

    const size_t avcc = begin_box(b, "avcC");
    put8(b, 1);
    put(b, video->sps + 1, 3);      /* profile, constraints, level */
    put8(b, 0xfc | (NAL_LENGTH_SIZE - 1));
    put8(b, 0xe0 | 1);
    put16(b, video->sps_size);
    put(b, video->sps, video->sps_size);
    put8(b, 1);
    put16(b, video->pps_size);
    put(b, video->pps, video->pps_size);
    end_box(b, avcc);

    const size_t colr = begin_box(b, "colr");
    put(b, "nclx", 4);
    put16(b, 1);                    /* BT.709 primaries, transfer and matrix, limited range */
    put16(b, 1);
    put16(b, 1);
    put8(b, 0);
    end_box(b, colr);

    end_box(b, avc1);
    end_box(b, stsd);
}

/* The tables that say where each picture is */
static void put_sample_tables(buffer_t *b, const mp4_writer_t *mp4)
{
    const size_t count = mp4->index_count;
    const index_entry_t *index = mp4->index;
    uint32_t entries = 0;
    size_t box, entries_at;

    box = begin_full_box(b, "stts", 0, 0);
    entries_at = b->size;
    put32(b, 0);
    for (size_t i = 0, run = 0; i < count; i++) {
        const uint32_t length = (i + 1 < count ? index[i + 1].frame : mp4->end_frame) - index[i].frame;
        const uint32_t next_length = i + 1 == count ? 0 : (i + 2 < count ? index[i + 2].frame : mp4->end_frame) - index[i + 1].frame;
        run++;
        if (length != next_length) {
            put32(b, run);
            put32(b, length * TICKS_PER_FRAME);
            entries++;
            run = 0;
        }
    }
    if (!b->failed) {
        store32(b->data + entries_at, entries);
    }
    end_box(b, box);

    entries = 0;
    box = begin_full_box(b, "stss", 0, 0);
    entries_at = b->size;
    put32(b, 0);
    for (size_t i = 0; i < count; i++) {
        if (index[i].key) {
            put32(b, i + 1);
            entries++;
        }
    }
    if (!b->failed) {
        store32(b->data + entries_at, entries);
    }
    end_box(b, box);

    box = begin_full_box(b, "stsc", 0, 0);
    put32(b, 1);
    put32(b, 1);                    /* every chunk has one sample */
    put32(b, 1);
    put32(b, 1);
    end_box(b, box);

    box = begin_full_box(b, "stsz", 0, 0);
    put32(b, 0);
    put32(b, count);
    for (size_t i = 0; i < count; i++) {
        put32(b, index[i].size);
    }
    end_box(b, box);

    box = begin_full_box(b, "stco", 0, 0);
    put32(b, count);
    for (size_t i = 0; i < count; i++) {
        put32(b, index[i].offset);
    }
    end_box(b, box);
}

static void put_moov(buffer_t *b, const mp4_writer_t *mp4)
{
    const mp4_video_t *video = &mp4->video;
    const uint32_t timescale = video->frame_rate * TICKS_PER_FRAME;
    const uint32_t duration = mp4->end_frame * TICKS_PER_FRAME;
    size_t box;

    const size_t moov = begin_box(b, "moov");
    box = begin_full_box(b, "mvhd", 0, 0);
    put_zeros(b, 8);
    put32(b, timescale);
    put32(b, duration);
    put32(b, 0x10000);              /* normal speed */
    put16(b, 0x100);
    put_zeros(b, 10);
    put_matrix(b);
    put_zeros(b, 24);
    put32(b, 2);                    /* next track ID */
    end_box(b, box);

    const size_t trak = begin_box(b, "trak");
    box = begin_full_box(b, "tkhd", 0, 3);
    put_zeros(b, 8);
    put32(b, 1);                    /* track ID */
    put32(b, 0);
    put32(b, duration);
    put_zeros(b, 16);
    put_matrix(b);
    put32(b, video->width << 16);
    put32(b, video->height << 16);
    end_box(b, box);

    const size_t mdia = begin_box(b, "mdia");
    box = begin_full_box(b, "mdhd", 0, 0);
    put_zeros(b, 8);
    put32(b, timescale);
    put32(b, duration);
    put16(b, 0x55c4);               /* undetermined language */
    put16(b, 0);
    end_box(b, box);
    box = begin_full_box(b, "hdlr", 0, 0);
    put32(b, 0);
    put(b, "vide", 4);
    put_zeros(b, 12);
    put(b, "Video", 6);
    end_box(b, box);

    const size_t minf = begin_box(b, "minf");
    box = begin_full_box(b, "vmhd", 0, 1);
    put_zeros(b, 8);
    end_box(b, box);
    const size_t dinf = begin_box(b, "dinf");
    const size_t dref = begin_full_box(b, "dref", 0, 0);
    put32(b, 1);
    box = begin_full_box(b, "url ", 0, 1);
    end_box(b, box);
    end_box(b, dref);
    end_box(b, dinf);
    const size_t stbl = begin_box(b, "stbl");
    put_sample_description(b, video);
    put_sample_tables(b, mp4);
    end_box(b, stbl);
    end_box(b, minf);
    end_box(b, mdia);
    end_box(b, trak);

    end_box(b, moov);
}

/* ---- file ---- */

static void flush_out(mp4_writer_t *mp4)
{
    if (!mp4->failed && mp4->out_used > 0) {
        if (mp4->written == 0) {
            memcpy(mp4->first_block, mp4->out, mp4->out_used);
        }
        if (write(mp4->fd, mp4->out, mp4->out_used) != (ssize_t)mp4->out_used) {
            mp4->failed = true;
        }
        mp4->written += mp4->out_used;
    }
    mp4->out_used = 0;
}

static void write_out(mp4_writer_t *mp4, const void *data, size_t size)
{
    const uint8_t *from = data;

    while (size > 0 && !mp4->failed) {
        const size_t room = OUT_SIZE - mp4->out_used;
        const size_t part = size < room ? size : room;
        memcpy(mp4->out + mp4->out_used, from, part);
        mp4->out_used += part;
        from += part;
        size -= part;
        if (part == room) {
            flush_out(mp4);
        }
    }
}

uint32_t mp4_size(const mp4_writer_t *mp4)
{
    return mp4->written + mp4->out_used;
}

static void free_writer(mp4_writer_t *mp4)
{
    free(mp4->out);
    free(mp4->first_block);
    free(mp4->headers);
    free(mp4->index);
    free(mp4);
}

mp4_writer_t *mp4_open(const char *path, const mp4_video_t *video)
{
    mp4_writer_t *mp4 = calloc(1, sizeof(*mp4));
    if (mp4 == NULL) {
        return NULL;
    }
    mp4->fd = -1;
    mp4->out = OUT_ALLOC(OUT_SIZE);
    mp4->first_block = BIG_REALLOC(NULL, OUT_SIZE);
    mp4->headers = malloc(video->sps_size + video->pps_size);
    if (mp4->out == NULL || mp4->first_block == NULL || mp4->headers == NULL) {
        free_writer(mp4);
        errno = ENOMEM;
        return NULL;
    }
    mp4->video = *video;
    memcpy(mp4->headers, video->sps, video->sps_size);
    memcpy(mp4->headers + video->sps_size, video->pps, video->pps_size);
    mp4->video.sps = mp4->headers;
    mp4->video.pps = mp4->headers + video->sps_size;

    mp4->fd = open(path, O_RDWR | O_CREAT | O_TRUNC, 0664);
    if (mp4->fd < 0) {
        const int open_errno = errno;
        free_writer(mp4);
        errno = open_errno;
        return NULL;
    }

    static const uint8_t header[] = {
        0, 0, 0, 28, 'f', 't', 'y', 'p', 'i', 's', 'o', 'm', 0, 0, 2, 0, 'i', 's', 'o', 'm', 'a', 'v', 'c', '1', 'm', 'p', '4', '1',
        /* Holds the pictures; mp4_close() fills in the 64 bit size. */
        0, 0, 0, 1, 'm', 'd', 'a', 't', 0, 0, 0, 0, 0, 0, 0, 0,
    };
    mp4->mdat = 28;
    write_out(mp4, header, sizeof(header));
    return mp4;
}

static bool add_to_index(mp4_writer_t *mp4, const index_entry_t *entry)
{
    if (mp4->index_count == mp4->index_capacity) {
        const size_t capacity = mp4->index_capacity ? mp4->index_capacity * 2 : 1024;
        index_entry_t *grown = BIG_REALLOC(mp4->index, capacity * sizeof(*grown));
        if (grown == NULL) {
            errno = ENOMEM;
            return false;
        }
        mp4->index = grown;
        mp4->index_capacity = capacity;
    }
    mp4->index[mp4->index_count++] = *entry;
    return true;
}

bool mp4_write(mp4_writer_t *mp4, const uint8_t *nal, size_t size, uint32_t frame, bool key)
{
    const index_entry_t entry = {.offset = mp4_size(mp4), .size = size + NAL_LENGTH_SIZE, .frame = frame, .key = key};
    uint8_t length[NAL_LENGTH_SIZE];

    if (mp4->failed || !add_to_index(mp4, &entry)) {
        mp4->failed = true;
        return false;
    }
    store32(length, size);
    write_out(mp4, length, sizeof(length));
    write_out(mp4, nal, size);
    return !mp4->failed;
}

static bool is_first_block_kept(mp4_writer_t *mp4)
{
    return fsync(mp4->fd) == 0 && lseek(mp4->fd, 0, SEEK_SET) == 0 && read(mp4->fd, mp4->out, OUT_SIZE) == OUT_SIZE &&
           memcmp(mp4->out, mp4->first_block, OUT_SIZE) == 0;
}

bool mp4_close(mp4_writer_t *mp4, uint32_t end_frame)
{
    if (!mp4->failed) {
        const uint32_t mdat_size = mp4_size(mp4) - mp4->mdat;
        buffer_t moov = {0};

        mp4->end_frame = end_frame;
        put_moov(&moov, mp4);
        /* An empty box fills the last block. */
        size_t padding = OUT_SIZE - (mp4_size(mp4) + moov.size) % OUT_SIZE;
        if (padding < 8) {
            padding += OUT_SIZE;
        }
        put32(&moov, padding);
        put(&moov, "free", 4);
        put_zeros(&moov, padding - 8);
        if (moov.failed) {
            mp4->failed = true;
            errno = ENOMEM;
        }
        write_out(mp4, moov.data, moov.size);
        free(moov.data);

        /* Worn out and counterfeit cards accept everything but lose it later. The oldest data of the file goes first. */
        if (!mp4->failed && !is_first_block_kept(mp4)) {
            mp4->failed = true;
            errno = EIO;
        }
        memcpy(mp4->out, mp4->first_block, OUT_SIZE);
        store32(mp4->out + mp4->mdat + 12, mdat_size);
        if (!mp4->failed && (lseek(mp4->fd, 0, SEEK_SET) != 0 || write(mp4->fd, mp4->out, OUT_SIZE) != OUT_SIZE)) {
            mp4->failed = true;
        }
    }
    if (close(mp4->fd) != 0) {
        mp4->failed = true;
    }
    const bool ok = !mp4->failed;
    free_writer(mp4);
    return ok;
}
