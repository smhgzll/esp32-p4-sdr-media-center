/*
 * Music file player - see media_file.h.
 *
 * One task owns everything below the API: the queue order, the decoder, the writes to net_audio and the map from
 * the frames heard back to the file and position (segments: a file starts at frame `at` of the stream written since
 * the last flush). The API functions post messages; the status is copied out under the lock.
 */
#include "media_file.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"

#include "dr_flac.h"
#include "minimp3.h"
#include "neaacdec.h"

#include "media_pcm.h"
#include "msglog.h"
#include "net_audio.h"
#include "sdcard.h"

static const char *TAG = "media_file";

#define IBUF (64 * 1024)
#define OUT_FRAMES 4096          /* stereo frames per decode call at most */
#define QUEUE_MAX 2000
#define POOL_BYTES (256 * 1024)
#define PREFILL_MS 700
#define ART_MAX (1024 * 1024)
#define TAG_MAX (2 * 1024 * 1024) /* larger ID3 tags are skipped unread */
#define MAX_SEGS 8
#define PREV_RESTART_S 3
#define RESUME_FILE "/sdcard/sdr7b/media_resume.txt"
#define RESUME_EVERY_US (30 * 1000000LL)
#define MP3_DECODER_DELAY 529

/* ------------------------------------------------------------------ input */

typedef struct {
    int fd;
    uint8_t *b; /* IBUF */
    int off, have;
    bool eof;
    int64_t pos; /* file offset of b[have] */
    int64_t size;
} in_t;

static bool in_open(in_t *in, const char *path)
{
    in->fd = open(path, O_RDONLY);
    if (in->fd < 0) {
        return false;
    }
    struct stat st;
    in->size = fstat(in->fd, &st) == 0 ? (int64_t)st.st_size : 0;
    in->off = in->have = 0;
    in->eof = false;
    in->pos = 0;
    return true;
}

static void in_close(in_t *in)
{
    if (in->fd >= 0) {
        close(in->fd);
        in->fd = -1;
    }
}

static int64_t in_tell(const in_t *in)
{
    return in->pos - (in->have - in->off);
}

static int in_avail(const in_t *in)
{
    return in->have - in->off;
}

/* at least `want` bytes buffered if the file has them; false = nothing left */
static bool in_fill(in_t *in, int want)
{
    if (want > IBUF) {
        want = IBUF;
    }
    if (in->have - in->off >= want) {
        return true;
    }
    if (in->off > 0) {
        memmove(in->b, in->b + in->off, (size_t)(in->have - in->off));
        in->have -= in->off;
        in->off = 0;
    }
    while (!in->eof && in->have < IBUF && in->have - in->off < want) {
        const ssize_t r = read(in->fd, in->b + in->have, (size_t)(IBUF - in->have));
        if (r <= 0) {
            in->eof = true;
            break;
        }
        in->have += (int)r;
        in->pos += r;
    }
    return in->have > in->off;
}

static bool in_seek(in_t *in, int64_t pos)
{
    const int64_t start = in->pos - in->have;
    if (pos >= start && pos <= in->pos) {
        in->off = (int)(pos - start);
        return true;
    }
    if (lseek(in->fd, (off_t)pos, SEEK_SET) < 0) {
        return false;
    }
    in->pos = pos;
    in->off = in->have = 0;
    in->eof = false;
    return true;
}

static size_t in_read(in_t *in, void *dst, size_t n)
{
    size_t got = 0;
    while (got < n) {
        if (in->have > in->off) {
            const size_t a = (size_t)(in->have - in->off);
            const size_t k = a < n - got ? a : n - got;
            memcpy((uint8_t *)dst + got, in->b + in->off, k);
            in->off += (int)k;
            got += k;
        } else if (n - got >= IBUF / 2) {
            /* large reads (tags, pictures) bypass the buffer */
            const ssize_t r = read(in->fd, (uint8_t *)dst + got, n - got);
            if (r <= 0) {
                in->eof = true;
                break;
            }
            in->pos += r;
            got += (size_t)r;
        } else if (!in_fill(in, (int)(n - got))) {
            break;
        }
    }
    return got;
}

/* ------------------------------------------------------------------ per-file text */

typedef struct {
    char path[256];
    char title[MT_TEXT], artist[MT_TEXT], album[MT_TEXT];
    int track, year;
    char codec[12];
    uint32_t rate, stream_rate;
    uint8_t bits, ch;
    uint32_t kbps;
    uint32_t len_ms;
    uint8_t *art; /* PSRAM, owned */
    size_t art_len;
} tmeta_t;

static void meta_free(tmeta_t *m)
{
    if (m) {
        heap_caps_free(m->art);
        heap_caps_free(m);
    }
}

static void set_art(tmeta_t *m, const uint8_t *p, size_t n)
{
    if (m->art || !n || n > ART_MAX) {
        return;
    }
    m->art = heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    if (m->art) {
        memcpy(m->art, p, n);
        m->art_len = n;
    }
}

static void tags_into(tmeta_t *m, const media_tags_t *t)
{
    if (!m->title[0] && t->title[0]) {
        snprintf(m->title, sizeof(m->title), "%s", t->title);
    }
    if (!m->artist[0] && t->artist[0]) {
        snprintf(m->artist, sizeof(m->artist), "%s", t->artist);
    }
    if (!m->album[0] && t->album[0]) {
        snprintf(m->album, sizeof(m->album), "%s", t->album);
    }
    if (!m->track) {
        m->track = t->track;
    }
    if (!m->year) {
        m->year = t->year;
    }
}

/* ------------------------------------------------------------------ decoder */

typedef struct {
    mf_kind_t kind;
    in_t in;
    uint32_t rate;
    int ch, bits;
    uint64_t total;      /* frames at the file's rate (0 = unknown) */
    uint64_t frame;      /* next frame produced */
    uint64_t trim_end;   /* MP3 gapless: produce no frame from here on (0 = no limit) */
    uint32_t skip;       /* frames to drop (MP3 encoder + decoder delay) */
    int64_t data_off, data_end;
    mp_pcm_info_t pcm;
    mp_mp3_info_t x;
    NeAACDecHandle aac;
    drflac *fl;
    int stages;          /* 2:1 decimator stages */
    mp_decim2_t dz[3];
    tmeta_t *meta;       /* given to the segment that plays it */
} dec_t;

static EXT_RAM_BSS_ATTR mp3dec_t s_mp3;
static int16_t *s_tmp; /* 2 * OUT_FRAMES: decoder output before stereo conversion */

static size_t fl_read(void *u, void *b, size_t n)
{
    return in_read(&((dec_t *)u)->in, b, n);
}

static drflac_bool32 fl_seek(void *u, int offset, drflac_seek_origin origin)
{
    in_t *in = &((dec_t *)u)->in;
    const int64_t base = origin == DRFLAC_SEEK_CUR ? in_tell(in) : origin == DRFLAC_SEEK_SET ? 0 : in->size;
    return in_seek(in, base + offset) ? DRFLAC_TRUE : DRFLAC_FALSE;
}

static drflac_bool32 fl_tell(void *u, drflac_int64 *pos)
{
    *pos = in_tell(&((dec_t *)u)->in);
    return DRFLAC_TRUE;
}

static void *fl_malloc(size_t sz, void *u)
{
    (void)u;
    return heap_caps_malloc(sz, MALLOC_CAP_SPIRAM);
}

static void *fl_realloc(void *p, size_t sz, void *u)
{
    (void)u;
    return heap_caps_realloc(p, sz, MALLOC_CAP_SPIRAM);
}

static void fl_free(void *p, void *u)
{
    (void)u;
    heap_caps_free(p);
}

static void fl_meta(void *u, drflac_metadata *md)
{
    dec_t *d = u;
    media_tags_t t;
    memset(&t, 0, sizeof(t));
    if (md->type == DRFLAC_METADATA_BLOCK_TYPE_VORBIS_COMMENT) {
        drflac_vorbis_comment_iterator it;
        drflac_init_vorbis_comment_iterator(&it, md->data.vorbis_comment.commentCount,
                                            md->data.vorbis_comment.pComments);
        drflac_uint32 len;
        const char *c;
        while ((c = drflac_next_vorbis_comment(&it, &len)) != NULL) {
            media_vorbis_comment(c, len, &t);
        }
        tags_into(d->meta, &t);
    } else if (md->type == DRFLAC_METADATA_BLOCK_TYPE_PICTURE && md->data.picture.pPictureData &&
               (md->data.picture.type == 3 || !d->meta->art)) {
        if (md->data.picture.type == 3 && d->meta->art) {
            heap_caps_free(d->meta->art); /* the front cover wins over an earlier picture */
            d->meta->art = NULL;
            d->meta->art_len = 0;
        }
        set_art(d->meta, md->data.picture.pPictureData, md->data.picture.pictureDataSize);
    }
}

static void dec_close(dec_t *d)
{
    if (d->fl) {
        drflac_close(d->fl);
        d->fl = NULL;
    }
    if (d->aac) {
        NeAACDecClose(d->aac);
        d->aac = NULL;
    }
    in_close(&d->in);
    meta_free(d->meta);
    d->meta = NULL;
    d->kind = MF_KIND_NONE;
}

/* ID3v2 at the current position: parsed (text, picture) and skipped */
static void read_id3(dec_t *d)
{
    while (in_fill(&d->in, 10) && in_avail(&d->in) >= 10) {
        const size_t sz = media_id3_size(d->in.b + d->in.off, (size_t)in_avail(&d->in));
        if (!sz) {
            return;
        }
        const int64_t end = in_tell(&d->in) + (int64_t)sz;
        media_tags_t t;
        memset(&t, 0, sizeof(t));
        if (sz <= TAG_MAX) {
            uint8_t *buf = heap_caps_malloc(sz, MALLOC_CAP_SPIRAM);
            if (buf && in_read(&d->in, buf, sz) == sz && media_id3_parse(buf, sz, &t)) {
                tags_into(d->meta, &t);
                if (t.pic_len) {
                    set_art(d->meta, buf + t.pic_off, t.pic_len);
                }
            }
            heap_caps_free(buf);
        }
        in_seek(&d->in, end);
    }
}

/* ID3v1 at the end: text if there is none yet; the audio ends before it */
static void read_id3v1(dec_t *d)
{
    if (d->in.size < 128 + 256) {
        return;
    }
    const int64_t here = in_tell(&d->in);
    uint8_t v1[128];
    if (in_seek(&d->in, d->in.size - 128) && in_read(&d->in, v1, 128) == 128 && !memcmp(v1, "TAG", 3)) {
        d->data_end = d->in.size - 128;
        if (!d->meta->title[0]) {
            media_text_8bit(v1 + 3, 30, d->meta->title, sizeof(d->meta->title));
        }
        if (!d->meta->artist[0]) {
            media_text_8bit(v1 + 33, 30, d->meta->artist, sizeof(d->meta->artist));
        }
        if (!d->meta->album[0]) {
            media_text_8bit(v1 + 63, 30, d->meta->album, sizeof(d->meta->album));
        }
        if (!d->meta->track && v1[125] == 0 && v1[126]) {
            d->meta->track = v1[126];
        }
    }
    in_seek(&d->in, here);
}

static bool open_mp3(dec_t *d, char *err, size_t ecap)
{
    read_id3(d);
    read_id3v1(d);
    /* the first frame whose successor is a frame too */
    int64_t first = -1;
    uint32_t rate = 0, spf = 0, fb = 0, kbps = 0;
    int ch = 0;
    for (int tries = 0; tries < 4 && first < 0; tries++) {
        in_fill(&d->in, IBUF);
        const uint8_t *p = d->in.b + d->in.off;
        const int n = in_avail(&d->in);
        for (int i = 0; i + 4 <= n; i++) {
            if (p[i] == 0xFF && mp_mp3_header(p + i, &rate, &spf, &fb, &ch, &kbps)) {
                uint32_t r2, s2, f2;
                int c2;
                if ((int)(i + fb + 4) > n || (mp_mp3_header(p + i + fb, &r2, &s2, &f2, &c2, NULL) && r2 == rate)) {
                    first = in_tell(&d->in) + i;
                    break;
                }
            }
        }
        if (first < 0) {
            if (d->in.eof) {
                break;
            }
            d->in.off = d->in.have > 3 ? d->in.have - 3 : d->in.off; /* keep 3 bytes, read on */
        }
    }
    if (first < 0) {
        snprintf(err, ecap, "no MPEG audio frames");
        return false;
    }
    in_seek(&d->in, first);
    in_fill(&d->in, 2048);
    d->data_off = first;
    d->rate = rate;
    d->ch = ch;
    d->bits = 16;
    const uint64_t audio = (uint64_t)((d->data_end > first ? d->data_end : d->in.size) - first);
    if (mp_mp3_xing(d->in.b + d->in.off, (size_t)in_avail(&d->in), &d->x)) {
        d->data_off = first + fb; /* the Info frame holds no audio */
        if (d->x.frames) {
            d->total = (uint64_t)d->x.frames * d->x.samples_per_frame;
            if (d->x.enc_delay || d->x.enc_padding) {
                const uint64_t cut = (uint64_t)d->x.enc_delay + d->x.enc_padding;
                d->total = d->total > cut ? d->total - cut : d->total;
                d->skip = d->x.enc_delay + MP3_DECODER_DELAY;
                d->trim_end = d->total;
            }
            if (d->total && d->x.bytes) {
                d->meta->kbps = (uint32_t)((uint64_t)d->x.bytes * 8u * rate / d->total / 1000u);
            }
        }
    }
    if (!d->total && kbps) {
        d->total = audio * 8u / kbps * rate / 1000u; /* constant bit rate estimate */
        d->meta->kbps = kbps;
    }
    in_seek(&d->in, d->data_off);
    mp3dec_init(&s_mp3);
    const int layer = 4 - ((d->in.b[d->in.off + 1] >> 1) & 3);
    snprintf(d->meta->codec, sizeof(d->meta->codec), "%s", layer == 3 ? "MP3" : layer == 2 ? "MP2" : "MP1");
    return true;
}

static int read_mp3(dec_t *d, int16_t *out)
{
    for (;;) {
        if (d->trim_end && d->frame >= d->trim_end) {
            return 0;
        }
        in_fill(&d->in, 16 * 1024);
        int n = in_avail(&d->in);
        const int64_t pos = in_tell(&d->in);
        if (d->data_end > 0 && pos + n > d->data_end) {
            n = d->data_end > pos ? (int)(d->data_end - pos) : 0;
        }
        if (n <= 0) {
            return 0;
        }
        mp3dec_frame_info_t fi;
        const int k = mp3dec_decode_frame(&s_mp3, d->in.b + d->in.off, n, s_tmp, &fi);
        if (fi.frame_bytes == 0) {
            if (d->in.eof || n < in_avail(&d->in)) {
                return 0;
            }
            if (n >= IBUF / 2) {
                d->in.off += n - 3; /* no frame in half a buffer: step over the garbage */
            }
            in_fill(&d->in, n + 4096);
            continue;
        }
        d->in.off += fi.frame_bytes;
        if (k <= 0) {
            continue;
        }
        int frames = k;
        if (fi.channels == 1) {
            for (int i = 0; i < frames; i++) {
                out[2 * i] = out[2 * i + 1] = s_tmp[i];
            }
        } else {
            memcpy(out, s_tmp, (size_t)frames * 4);
        }
        int from = 0;
        if (d->skip) {
            from = (int)(d->skip < (uint32_t)frames ? d->skip : (uint32_t)frames);
            d->skip -= (uint32_t)from;
        }
        frames -= from;
        if (frames <= 0) {
            continue;
        }
        if (from) {
            memmove(out, out + 2 * from, (size_t)frames * 4);
        }
        if (d->trim_end && d->frame + (uint64_t)frames > d->trim_end) {
            frames = (int)(d->trim_end - d->frame);
        }
        d->frame += (uint64_t)frames;
        return frames;
    }
}

static bool aac_sync(dec_t *d)
{
    for (int tries = 0; tries < 8; tries++) {
        in_fill(&d->in, 8192);
        const uint8_t *p = d->in.b + d->in.off;
        const int n = in_avail(&d->in);
        for (int i = 0; i + 7 <= n; i++) {
            uint32_t r, len;
            int ch;
            if (p[i] == 0xFF && mp_adts_header(p + i, &r, &ch, &len)) {
                uint32_t r2, l2;
                int c2;
                if ((int)(i + len + 7) > n || (mp_adts_header(p + i + len, &r2, &c2, &l2) && r2 == r)) {
                    d->in.off += i;
                    return true;
                }
            }
        }
        if (d->in.eof) {
            return false;
        }
        d->in.off = d->in.have > 6 ? d->in.have - 6 : d->in.off;
    }
    return false;
}

static bool open_aac(dec_t *d, char *err, size_t ecap)
{
    read_id3(d);
    read_id3v1(d);
    if (!aac_sync(d)) {
        snprintf(err, ecap, "no ADTS frames (M4A / MP4 is not supported)");
        return false;
    }
    d->data_off = in_tell(&d->in);
    /* length: the average frame size of the first frames */
    in_fill(&d->in, IBUF);
    const uint8_t *p = d->in.b + d->in.off;
    const int n = in_avail(&d->in);
    uint32_t core = 0, len = 0, frames = 0, bytes = 0;
    int ch = 0;
    for (int i = 0; i + 7 <= n && frames < 64;) {
        uint32_t r;
        if (!mp_adts_header(p + i, &r, &ch, &len)) {
            break;
        }
        core = core ? core : r;
        frames++;
        bytes += len;
        i += (int)len;
    }
    const int64_t audio = (d->data_end > 0 ? d->data_end : d->in.size) - d->data_off;
    if (frames && core) {
        d->total = (uint64_t)((double)audio / ((double)bytes / frames) * 1024.0); /* at the core rate */
        d->meta->kbps = (uint32_t)((uint64_t)bytes * 8u * core / (frames * 1024u) / 1000u);
    }
    d->aac = NeAACDecOpen();
    if (!d->aac) {
        snprintf(err, ecap, "no memory for the AAC decoder");
        return false;
    }
    NeAACDecConfigurationPtr c = NeAACDecGetCurrentConfiguration(d->aac);
    c->outputFormat = FAAD_FMT_16BIT;
    c->downMatrix = 1;
    NeAACDecSetConfiguration(d->aac, c);
    unsigned long rate = 0;
    unsigned char chans = 0;
    const long used = NeAACDecInit(d->aac, d->in.b + d->in.off, (unsigned long)in_avail(&d->in), &rate, &chans);
    if (used < 0 || !rate) {
        snprintf(err, ecap, "AAC: cannot start the decoder");
        return false;
    }
    d->in.off += (int)used;
    /* NeAACDecInit reports the core rate; HE-AAC doubles it on the first frame: the real rate is taken there */
    d->rate = (uint32_t)rate;
    d->ch = chans;
    d->bits = 16;
    if (core && d->rate != core) {
        d->total = d->total * d->rate / core;
    }
    snprintf(d->meta->codec, sizeof(d->meta->codec), "AAC");
    return true;
}

static int read_aac(dec_t *d, int16_t *out)
{
    for (int guard = 0; guard < 64; guard++) {
        in_fill(&d->in, 8192);
        int n = in_avail(&d->in);
        const int64_t pos = in_tell(&d->in);
        if (d->data_end > 0 && pos + n > d->data_end) {
            n = d->data_end > pos ? (int)(d->data_end - pos) : 0;
        }
        if (n < 8) {
            return 0;
        }
        NeAACDecFrameInfo fi;
        const int16_t *pcm = NeAACDecDecode(d->aac, &fi, d->in.b + d->in.off, (unsigned long)n);
        if (fi.error) {
            d->in.off += fi.bytesconsumed ? (int)fi.bytesconsumed : 1;
            if (!aac_sync(d)) {
                return 0;
            }
            continue;
        }
        d->in.off += (int)fi.bytesconsumed;
        const int chn = fi.channels ? fi.channels : 1;
        const int frames = (int)(fi.samples / (unsigned long)chn);
        if (!pcm || frames <= 0 || frames > OUT_FRAMES) {
            continue;
        }
        if (fi.samplerate && fi.samplerate != d->rate) {
            d->total = d->rate ? d->total * fi.samplerate / d->rate : d->total; /* SBR: twice the core rate */
            d->rate = (uint32_t)fi.samplerate;
            return -2; /* the caller restarts the stream at the new rate */
        }
        for (int i = 0; i < frames; i++) {
            out[2 * i] = pcm[i * chn];
            out[2 * i + 1] = pcm[i * chn + (chn > 1 ? 1 : 0)];
        }
        d->frame += (uint64_t)frames;
        return frames;
    }
    return 0;
}

static bool open_flac(dec_t *d, char *err, size_t ecap)
{
    const drflac_allocation_callbacks al = {NULL, fl_malloc, fl_realloc, fl_free};
    d->fl = drflac_open_with_metadata(fl_read, fl_seek, fl_tell, fl_meta, d, &al);
    if (!d->fl) {
        snprintf(err, ecap, "FLAC: cannot open");
        return false;
    }
    d->rate = d->fl->sampleRate;
    d->ch = d->fl->channels;
    d->bits = d->fl->bitsPerSample;
    d->total = d->fl->totalPCMFrameCount;
    if (d->total && d->rate && d->in.size) {
        d->meta->kbps = (uint32_t)((uint64_t)d->in.size * 8u * d->rate / d->total / 1000u);
    }
    snprintf(d->meta->codec, sizeof(d->meta->codec), "FLAC");
    return true;
}

static int read_flac(dec_t *d, int16_t *out)
{
    if (d->ch <= 2) {
        const drflac_uint64 n = drflac_read_pcm_frames_s16(d->fl, 1024, s_tmp);
        if (d->ch == 1) {
            for (drflac_uint64 i = 0; i < n; i++) {
                out[2 * i] = out[2 * i + 1] = s_tmp[i];
            }
        } else {
            memcpy(out, s_tmp, (size_t)n * 4);
        }
        d->frame += n;
        return (int)n;
    }
    /* more channels: the front pair */
    const int per = OUT_FRAMES * 2 / d->ch;
    const drflac_uint64 n = drflac_read_pcm_frames_s16(d->fl, (drflac_uint64)(per < 1024 ? per : 1024), s_tmp);
    for (drflac_uint64 i = 0; i < n; i++) {
        out[2 * i] = s_tmp[i * d->ch];
        out[2 * i + 1] = s_tmp[i * d->ch + 1];
    }
    d->frame += n;
    return (int)n;
}

static bool open_pcm(dec_t *d, bool wav, char *err, size_t ecap)
{
    in_fill(&d->in, IBUF);
    const uint8_t *p = d->in.b + d->in.off;
    const size_t n = (size_t)in_avail(&d->in);
    if (!(wav ? mp_wav_parse(p, n, &d->pcm) : mp_aiff_parse(p, n, &d->pcm))) {
        snprintf(err, ecap, "%s: unsupported format", wav ? "WAV" : "AIFF");
        return false;
    }
    mp_pcm_info_t *f = &d->pcm;
    const int64_t end = d->in.size;
    if (f->data_len == UINT64_MAX || (int64_t)(f->data_off + f->data_len) > end) {
        f->data_len = (uint64_t)(end - (int64_t)f->data_off);
    }
    f->data_len -= f->data_len % (uint64_t)f->block_align;
    d->data_off = (int64_t)f->data_off;
    d->data_end = (int64_t)(f->data_off + f->data_len);
    d->rate = f->rate;
    d->ch = f->channels;
    d->bits = f->bits;
    d->total = f->data_len / (uint64_t)f->block_align;
    d->meta->kbps = (uint32_t)((uint64_t)f->rate * (uint64_t)f->block_align * 8u / 1000u);
    snprintf(d->meta->codec, sizeof(d->meta->codec), "%s%s", wav ? "WAV" : "AIFF",
             f->fmt == MP_FMT_FLOAT ? " float" : "");
    /* tags: LIST/INFO and "id3 " before or after the samples */
    if (wav && d->data_end + 8 <= end && end - d->data_end <= TAG_MAX) {
        const size_t tail = (size_t)(end - d->data_end);
        uint8_t *buf = heap_caps_malloc(tail, MALLOC_CAP_SPIRAM);
        if (buf && in_seek(&d->in, d->data_end) && in_read(&d->in, buf, tail) == tail) {
            mp_wav_tail_parse(buf, tail, (uint64_t)d->data_end, f);
        }
        heap_caps_free(buf);
    }
    if (f->id3_off && f->id3_len && f->id3_len <= TAG_MAX) {
        uint8_t *buf = heap_caps_malloc(f->id3_len, MALLOC_CAP_SPIRAM);
        media_tags_t t;
        memset(&t, 0, sizeof(t));
        if (buf && in_seek(&d->in, (int64_t)f->id3_off) && in_read(&d->in, buf, f->id3_len) == f->id3_len &&
            media_id3_parse(buf, f->id3_len, &t)) {
            tags_into(d->meta, &t);
            if (t.pic_len) {
                set_art(d->meta, buf + t.pic_off, t.pic_len);
            }
        }
        heap_caps_free(buf);
    }
    if (f->info_off && f->info_len && f->info_len <= 65536) {
        uint8_t *buf = heap_caps_malloc(f->info_len, MALLOC_CAP_SPIRAM);
        if (buf && in_seek(&d->in, (int64_t)f->info_off) && in_read(&d->in, buf, f->info_len) == f->info_len) {
            mp_wav_info_tags(buf, f->info_len, d->meta->title, d->meta->artist, d->meta->album,
                             sizeof(d->meta->title), &d->meta->track, &d->meta->year);
        }
        heap_caps_free(buf);
    }
    return in_seek(&d->in, d->data_off);
}

static int read_pcm(dec_t *d, int16_t *out)
{
    const int ba = d->pcm.block_align;
    const int64_t pos = in_tell(&d->in);
    if (pos >= d->data_end) {
        return 0;
    }
    int frames = (IBUF / 2) / ba;
    if (frames > OUT_FRAMES) {
        frames = OUT_FRAMES;
    }
    if ((int64_t)frames * ba > d->data_end - pos) {
        frames = (int)((d->data_end - pos) / ba);
    }
    if (!in_fill(&d->in, frames * ba)) {
        return 0;
    }
    if (in_avail(&d->in) < frames * ba) {
        frames = in_avail(&d->in) / ba;
    }
    mp_to_s16_stereo(&d->pcm, d->in.b + d->in.off, (uint32_t)frames, out);
    d->in.off += frames * ba;
    d->frame += (uint64_t)frames;
    return frames;
}

static mf_kind_t sniff(const uint8_t *p, int n, const char *path)
{
    if (n >= 12 && !memcmp(p, "RIFF", 4) && !memcmp(p + 8, "WAVE", 4)) {
        return MF_KIND_WAV;
    }
    if (n >= 12 && !memcmp(p, "FORM", 4) && (!memcmp(p + 8, "AIFF", 4) || !memcmp(p + 8, "AIFC", 4))) {
        return MF_KIND_AIFF;
    }
    if (n >= 4 && !memcmp(p, "fLaC", 4)) {
        return MF_KIND_FLAC;
    }
    if (n >= 8 && !memcmp(p + 4, "ftyp", 4)) {
        return MF_KIND_UNSUPPORTED_AUDIO; /* MP4 / M4A */
    }
    if (n >= 4 && !memcmp(p, "OggS", 4)) {
        return MF_KIND_UNSUPPORTED_AUDIO;
    }
    const mf_kind_t ext = media_kind(path);
    if (n >= 7 && p[0] == 0xFF && (p[1] & 0xF6) == 0xF0 && ext != MF_KIND_MP3) {
        return MF_KIND_AAC;
    }
    return ext;
}

static void stream_setup(dec_t *d)
{
    d->stages = 0;
    uint32_t r = d->rate;
    while (r > 48000 && d->stages < 3) {
        r /= 2;
        d->stages++;
    }
    for (int i = 0; i < d->stages; i++) {
        mp_decim2_reset(&d->dz[i]);
    }
    d->meta->rate = d->rate;
    d->meta->stream_rate = r;
    d->meta->bits = (uint8_t)d->bits;
    d->meta->ch = (uint8_t)d->ch;
    d->meta->len_ms = d->rate ? (uint32_t)(d->total * 1000u / d->rate) : 0;
}

static bool dec_open(dec_t *d, const char *path, uint8_t *ibuf, char *err, size_t ecap)
{
    memset(d, 0, sizeof(*d));
    d->in.fd = -1;
    d->in.b = ibuf;
    d->meta = heap_caps_calloc(1, sizeof(tmeta_t), MALLOC_CAP_SPIRAM);
    if (!d->meta) {
        snprintf(err, ecap, "out of memory");
        return false;
    }
    snprintf(d->meta->path, sizeof(d->meta->path), "%s", path);
    return true;
}

/* ------------------------------------------------------------------ player state */

typedef struct {
    int qi;          /* queue index */
    uint64_t at;     /* stream frame where it starts */
    uint32_t base_ms;
    uint32_t rate;   /* stream rate */
    tmeta_t *meta;
} seg_t;

typedef enum { M_PLAY, M_CMD, M_SHUFFLE, M_REPEAT, M_LOST, M_RELEASE } msg_id_t;
typedef struct {
    msg_id_t id;
    int a, b;
    char *path; /* M_PLAY: PSRAM copy, freed by the task */
} msg_t;

static struct {
    SemaphoreHandle_t lock;
    QueueHandle_t q;
    TaskHandle_t task;
    uint8_t *ibuf;
    /* queue: built by the task (bn entries, bused bytes) while count = 0, then published under the lock */
    char *pool;
    uint32_t bused;
    uint32_t *offs;
    int bn;
    int count;
    uint16_t *order;
    char qname[64];
    bool shuffle;
    mf_repeat_t repeat;
    /* playback (task) */
    mf_state_t state;
    char error[96];
    volatile bool owner;
    dec_t dec;
    bool dec_on;     /* a file is open in dec */
    int dec_qi;
    bool dec_done;   /* nothing more to decode */
    uint32_t stream_rate;
    uint64_t written;
    bool drain;      /* a rate change waits until the buffer has played out */
    seg_t segs[MAX_SEGS];
    int nsegs;
    int16_t *out;
    int out_n, out_off;
    /* heard (task writes, lock for readers) */
    int heard_qi;
    uint32_t pos_ms;
    tmeta_t heard;   /* copy without the art */
    bool heard_art;
    uint32_t files_ok, files_failed;
    uint32_t gen;
    int64_t resume_at;
    /* folder art cache */
    char art_dir[256];
    uint8_t *dir_art;
    size_t dir_art_len;
} F EXT_RAM_BSS_ATTR; /* PSRAM (internal RAM is short); defaults set in media_file_init() */

#define LOCK() xSemaphoreTake(F.lock, portMAX_DELAY)
#define UNLOCK() xSemaphoreGive(F.lock)

static const char *qpath(int qi)
{
    return F.pool + F.offs[qi];
}

const char *media_file_state_name(mf_state_t s)
{
    static const char *const n[MF_ST_COUNT] = {"idle", "playing", "paused", "stopped", "error"};
    return (unsigned)s < MF_ST_COUNT ? n[s] : "?";
}

static void set_state(mf_state_t s, const char *err)
{
    LOCK();
    F.state = s;
    if (err) {
        snprintf(F.error, sizeof(F.error), "%s", err);
    }
    F.gen++;
    UNLOCK();
}

static void post(msg_id_t id, int a, int b, char *path)
{
    const msg_t m = {.id = id, .a = a, .b = b, .path = path};
    if (!F.q || xQueueSend(F.q, &m, pdMS_TO_TICKS(100)) != pdTRUE) {
        heap_caps_free(path);
    }
}

/* ------------------------------------------------------------------ cover art next to the files */

static void folder_art(tmeta_t *m)
{
    if (m->art) {
        return;
    }
    char dir[256];
    snprintf(dir, sizeof(dir), "%s", m->path);
    char *slash = strrchr(dir, '/');
    if (!slash) {
        return;
    }
    *slash = 0;
    if (strcmp(dir, F.art_dir)) {
        snprintf(F.art_dir, sizeof(F.art_dir), "%s", dir);
        heap_caps_free(F.dir_art);
        F.dir_art = NULL;
        F.dir_art_len = 0;
        static const char *const names[] = {"cover.jpg", "folder.jpg", "front.jpg", "albumart.jpg", "cover.png",
                                            "folder.png"};
        for (size_t i = 0; i < sizeof(names) / sizeof(names[0]) && !F.dir_art; i++) {
            char p[300];
            snprintf(p, sizeof(p), "%s/%s", dir, names[i]); /* FatFs matches names without case */
            struct stat st;
            if (stat(p, &st) != 0 || st.st_size <= 0 || st.st_size > ART_MAX) {
                continue;
            }
            FILE *f = fopen(p, "rb");
            if (!f) {
                continue;
            }
            F.dir_art = heap_caps_malloc((size_t)st.st_size, MALLOC_CAP_SPIRAM);
            if (F.dir_art && fread(F.dir_art, 1, (size_t)st.st_size, f) == (size_t)st.st_size) {
                F.dir_art_len = (size_t)st.st_size;
            } else {
                heap_caps_free(F.dir_art);
                F.dir_art = NULL;
            }
            fclose(f);
        }
    }
    if (F.dir_art) {
        set_art(m, F.dir_art, F.dir_art_len);
    }
}

/* ------------------------------------------------------------------ opening files */

static bool open_file(int qi, char *err, size_t ecap)
{
    dec_t *d = &F.dec;
    if (!dec_open(d, qpath(qi), F.ibuf, err, ecap)) {
        return false;
    }
    if (!in_open(&d->in, qpath(qi))) {
        snprintf(err, ecap, "cannot open (%s)", strerror(errno));
        meta_free(d->meta);
        d->meta = NULL;
        return false;
    }
    in_fill(&d->in, 64);
    d->kind = sniff(d->in.b, in_avail(&d->in), qpath(qi));
    if (d->kind == MF_KIND_NONE && in_avail(&d->in) >= 3 && !memcmp(d->in.b, "ID3", 3)) {
        d->kind = MF_KIND_MP3;
    }
    bool ok = false;
    switch (d->kind) {
    case MF_KIND_MP3:
        ok = open_mp3(d, err, ecap);
        break;
    case MF_KIND_AAC:
        ok = open_aac(d, err, ecap);
        break;
    case MF_KIND_FLAC:
        ok = open_flac(d, err, ecap);
        break;
    case MF_KIND_WAV:
    case MF_KIND_AIFF:
        ok = open_pcm(d, d->kind == MF_KIND_WAV, err, ecap);
        break;
    default:
        snprintf(err, ecap, "format not supported");
        break;
    }
    if (ok && (d->rate < 4000 || d->rate > 384000)) {
        snprintf(err, ecap, "unsupported rate %u Hz", (unsigned)d->rate);
        ok = false;
    }
    if (!ok) {
        dec_close(d);
        return false;
    }
    stream_setup(d);
    media_tags_t t;
    memset(&t, 0, sizeof(t));
    snprintf(t.title, sizeof(t.title), "%s", d->meta->title);
    snprintf(t.artist, sizeof(t.artist), "%s", d->meta->artist);
    t.track = d->meta->track;
    media_tags_from_name(qpath(qi), &t);
    tags_into(d->meta, &t);
    folder_art(d->meta);
    ESP_LOGI(TAG, "%s: %s %u Hz %d bit %d ch, %u s%s", qpath(qi), d->meta->codec, (unsigned)d->rate, d->bits, d->ch,
             (unsigned)(d->meta->len_ms / 1000), d->stages ? " (halved)" : "");
    return true;
}

static bool dec_seek_ms(dec_t *d, uint32_t ms)
{
    const uint64_t target = (uint64_t)ms * d->rate / 1000u;
    d->skip = 0;
    d->trim_end = 0; /* after a seek the frame count is an estimate: never cut the end */
    switch (d->kind) {
    case MF_KIND_FLAC:
        if (!drflac_seek_to_pcm_frame(d->fl, target)) {
            return false;
        }
        break;
    case MF_KIND_WAV:
    case MF_KIND_AIFF: {
        const uint64_t f = target < d->total ? target : d->total;
        if (!in_seek(&d->in, d->data_off + (int64_t)(f * (uint64_t)d->pcm.block_align))) {
            return false;
        }
        break;
    }
    case MF_KIND_MP3:
    case MF_KIND_AAC: {
        const int64_t end = d->data_end > 0 ? d->data_end : d->in.size;
        const double frac = d->total ? (double)target / (double)d->total : 0.0;
        const uint64_t off = d->kind == MF_KIND_MP3 ? mp_mp3_seek_offset(&d->x, (uint64_t)(end - d->data_off), frac)
                                                    : (uint64_t)(frac * (double)(end - d->data_off));
        if (!in_seek(&d->in, d->data_off + (int64_t)off)) {
            return false;
        }
        if (d->kind == MF_KIND_MP3) {
            mp3dec_init(&s_mp3);
        } else {
            if (!aac_sync(d)) {
                return false;
            }
            NeAACDecPostSeekReset(d->aac, -1);
        }
        break;
    }
    default:
        return false;
    }
    d->frame = target;
    for (int i = 0; i < d->stages; i++) {
        mp_decim2_reset(&d->dz[i]);
    }
    return true;
}

/* frames at the stream rate in out; 0 = end of file, -1 = error, -2 = rate changed (AAC SBR) */
static int dec_read(dec_t *d, int16_t *out)
{
    int n;
    switch (d->kind) {
    case MF_KIND_MP3:
        n = read_mp3(d, out);
        break;
    case MF_KIND_AAC:
        n = read_aac(d, out);
        break;
    case MF_KIND_FLAC:
        n = read_flac(d, out);
        break;
    case MF_KIND_WAV:
    case MF_KIND_AIFF:
        n = read_pcm(d, out);
        break;
    default:
        return -1;
    }
    for (int i = 0; i < d->stages && n > 0; i++) {
        n = (int)mp_decim2_run(&d->dz[i], out, (uint32_t)n, out);
    }
    return n;
}

/* ------------------------------------------------------------------ queue */

static void queue_clear(void)
{
    LOCK();
    F.count = 0;
    F.qname[0] = 0;
    F.heard_qi = -1;
    F.gen++;
    UNLOCK();
    F.bn = 0;
    F.bused = 0;
}

static bool queue_add(const char *path)
{
    const size_t n = strlen(path) + 1;
    if (F.bn >= QUEUE_MAX || F.bused + n > POOL_BYTES) {
        return false;
    }
    memcpy(F.pool + F.bused, path, n);
    F.offs[F.bn++] = F.bused;
    F.bused += (uint32_t)n;
    return true;
}

static int dirent_cmp(const void *a, const void *b)
{
    const media_dirent_t *x = a, *y = b;
    if (x->dir != y->dir) {
        return x->dir ? -1 : 1;
    }
    return media_name_cmp(x->name, y->name);
}

int media_file_list_dir(const char *dir, media_dirent_t *out, int max, bool *truncated)
{
    if (truncated) {
        *truncated = false;
    }
    DIR *dp = opendir(dir);
    if (!dp) {
        return -1;
    }
    int n = 0;
    struct dirent *e;
    while ((e = readdir(dp)) != NULL) {
        if (e->d_name[0] == '.') {
            continue; /* hidden files, "System Volume Information" style dot folders, macOS "._" files */
        }
        const bool is_dir = e->d_type == DT_DIR;
        const mf_kind_t k = is_dir ? MF_KIND_NONE : media_kind(e->d_name);
        if (!is_dir && !media_kind_playable(k) && k != MF_KIND_M3U && k != MF_KIND_UNSUPPORTED_AUDIO) {
            continue;
        }
        if (is_dir && !strcasecmp(e->d_name, "System Volume Information")) {
            continue;
        }
        if (n >= max) {
            if (truncated) {
                *truncated = true;
            }
            break;
        }
        media_dirent_t *o = &out[n++];
        snprintf(o->name, sizeof(o->name), "%s", e->d_name);
        o->dir = is_dir;
        o->kind = k;
    }
    closedir(dp);
    qsort(out, (size_t)n, sizeof(out[0]), dirent_cmp);
    return n;
}

/* the folder's playable files (natural order), then, with recurse, those of its subfolders, depth first in natural
 * order: "play the whole disc / stick" as one queue */
#define SCAN_DIRS_MAX 400
static void queue_folder(const char *dir, bool recurse)
{
    media_dirent_t *ents = heap_caps_malloc(sizeof(media_dirent_t) * QUEUE_MAX, MALLOC_CAP_SPIRAM);
    char(*stack)[256] = recurse ? heap_caps_malloc(256 * SCAN_DIRS_MAX, MALLOC_CAP_SPIRAM) : NULL;
    if (!ents || (recurse && !stack)) {
        heap_caps_free(ents);
        heap_caps_free(stack);
        return;
    }
    int sp = 0, scanned = 0;
    char cur[256], p[300];
    snprintf(cur, sizeof(cur), "%s", dir);
    for (;;) {
        const int n = media_file_list_dir(cur, ents, QUEUE_MAX, NULL);
        bool full = false;
        for (int i = 0; i < n && !full; i++) {
            if (!ents[i].dir && media_kind_playable(ents[i].kind)) {
                snprintf(p, sizeof(p), "%s/%s", cur, ents[i].name);
                full = !queue_add(p);
            }
        }
        if (full || !recurse || ++scanned >= SCAN_DIRS_MAX) {
            break;
        }
        /* subfolders onto the stack, last first, so the first one is scanned next */
        for (int i = n - 1; i >= 0; i--) {
            if (ents[i].dir && sp < SCAN_DIRS_MAX && strlen(cur) + 1 + strlen(ents[i].name) < sizeof(stack[0])) {
                snprintf(stack[sp++], sizeof(stack[0]), "%s/%s", cur, ents[i].name);
            }
        }
        if (sp == 0) {
            break;
        }
        snprintf(cur, sizeof(cur), "%s", stack[--sp]);
    }
    heap_caps_free(stack);
    heap_caps_free(ents);
}

static void queue_m3u(const char *path)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        return;
    }
    char dir[256];
    snprintf(dir, sizeof(dir), "%s", path);
    char *s = strrchr(dir, '/');
    if (s) {
        *s = 0;
    }
    /* the mount point of the playlist ("/sdcard"): absolute entries are taken relative to it */
    char root[32] = "";
    const char *r2 = strchr(path + 1, '/');
    if (r2 && (size_t)(r2 - path) < sizeof(root)) {
        memcpy(root, path, (size_t)(r2 - path));
        root[r2 - path] = 0;
    }
    char line[512], name[300], p[600];
    while (fgets(line, sizeof(line), f)) {
        size_t n = strlen(line);
        while (n && (line[n - 1] == '\n' || line[n - 1] == '\r' || line[n - 1] == ' ')) {
            line[--n] = 0;
        }
        const char *l = line;
        if (!memcmp(l, "\xEF\xBB\xBF", 3)) {
            l += 3; /* UTF-8 byte order mark */
        }
        if (!*l || *l == '#' || strstr(l, "://")) {
            continue; /* comments, extended info, stream URLs */
        }
        media_text_8bit((const uint8_t *)l, strlen(l), name, sizeof(name));
        for (char *c = name; *c; c++) {
            if (*c == '\\') {
                *c = '/';
            }
        }
        const char *nm = name;
        if (nm[0] && nm[1] == ':') {
            nm += 2; /* "C:/Music/..." from a PC: try it on this card */
        }
        if (nm[0] == '/') {
            if (!strncmp(nm, "/sdcard/", 8) || !strncmp(nm, "/usb/", 5) || !strncmp(nm, "/cd/", 4)) {
                snprintf(p, sizeof(p), "%s", nm);
            } else {
                snprintf(p, sizeof(p), "%s%s", root, nm);
            }
        } else {
            snprintf(p, sizeof(p), "%s/%s", dir, nm);
        }
        if (media_kind_playable(media_kind(p)) && !queue_add(p)) {
            break;
        }
    }
    fclose(f);
}

static void order_build(int first_qi)
{
    for (int i = 0; i < F.count; i++) {
        F.order[i] = (uint16_t)i;
    }
    if (F.shuffle && F.count > 1) {
        for (int i = F.count - 1; i > 0; i--) {
            const int j = (int)(esp_random() % (uint32_t)(i + 1));
            const uint16_t t = F.order[i];
            F.order[i] = F.order[j];
            F.order[j] = t;
        }
        if (first_qi >= 0) {
            for (int i = 0; i < F.count; i++) {
                if (F.order[i] == first_qi) {
                    F.order[i] = F.order[0];
                    F.order[0] = (uint16_t)first_qi;
                    break;
                }
            }
        }
    }
}

static int order_pos(int qi)
{
    for (int i = 0; i < F.count; i++) {
        if (F.order[i] == qi) {
            return i;
        }
    }
    return -1;
}

/* the file after qi in play order; user = a NEXT press (repeat-one moves on) */
static int order_next(int qi, bool user)
{
    if (F.count == 0) {
        return -1;
    }
    if (!user && F.repeat == MF_REPEAT_ONE && qi >= 0) {
        return qi;
    }
    const int p = order_pos(qi);
    if (p + 1 < F.count) {
        return F.order[p + 1];
    }
    return F.repeat != MF_REPEAT_OFF ? F.order[0] : -1;
}

static int order_prev(int qi)
{
    const int p = order_pos(qi);
    if (p > 0) {
        return F.order[p - 1];
    }
    return F.repeat != MF_REPEAT_OFF && F.count ? F.order[F.count - 1] : qi;
}

/* ------------------------------------------------------------------ output */

static void lost_cb(void)
{
    F.owner = false;
    post(M_LOST, 0, 0, NULL);
}

static void segs_clear(void)
{
    for (int i = 0; i < F.nsegs; i++) {
        meta_free(F.segs[i].meta);
    }
    F.nsegs = 0;
}

static void push_meta(const tmeta_t *m)
{
    if (!F.owner || !m) {
        return;
    }
    net_audio_set_meta(NET_SRC_FILE, m->title, m->artist, m->album);
    net_audio_set_format(NET_SRC_FILE, m->codec, m->bits, m->ch);
    net_audio_set_art(NET_SRC_FILE, m->art, m->art_len);
}

/* begin (or restart at a new rate) the stream; a flush otherwise */
static bool output_for(uint32_t rate)
{
    if (F.owner && net_audio_active(NET_SRC_FILE) && rate == F.stream_rate) {
        net_audio_flush_sync(NET_SRC_FILE, 300);
    } else {
        char client[48];
        snprintf(client, sizeof(client), "%s", F.qname[0] ? F.qname : "Music");
        if (!net_audio_begin(NET_SRC_FILE, rate, PREFILL_MS, client, lost_cb)) {
            return false;
        }
        F.owner = true;
        F.stream_rate = rate;
    }
    net_audio_pause(NET_SRC_FILE, false);
    F.written = 0;
    F.out_n = F.out_off = 0;
    F.drain = false;
    segs_clear();
    return true;
}

static void release_output(void)
{
    if (F.owner) {
        F.owner = false;
        net_audio_end(NET_SRC_FILE);
    }
}

static void close_decoder(void)
{
    if (F.dec_on) {
        dec_close(&F.dec);
        F.dec_on = false;
    }
    F.dec_qi = -1;
}

/* open qi (or the next files that can be opened) for decoding: false = none */
static bool open_from(int qi, bool user_skip)
{
    char err[96];
    for (int tries = 0; qi >= 0 && tries < F.count; tries++) {
        if (open_file(qi, err, sizeof(err))) {
            F.dec_on = true;
            F.dec_qi = qi;
            F.files_ok++;
            return true;
        }
        F.files_failed++;
        ESP_LOGW(TAG, "%s: %s", qpath(qi), err);
        msglog_add(MSG_SYS, "Music: %s: %s", strrchr(qpath(qi), '/') ? strrchr(qpath(qi), '/') + 1 : qpath(qi), err);
        LOCK();
        snprintf(F.error, sizeof(F.error), "%s", err);
        UNLOCK();
        const int nxt = order_next(qi, true);
        if (nxt == qi || (!user_skip && F.repeat == MF_REPEAT_ONE)) {
            return false;
        }
        qi = nxt;
    }
    return false;
}

static void save_resume(void);

/* play queue entry qi from ms (user action: flushes what is buffered) */
static void start_at(int qi, uint32_t ms)
{
    close_decoder();
    F.dec_done = false;
    if (!open_from(qi, true)) {
        set_state(MF_ST_ERROR, NULL);
        return;
    }
    if (ms && !dec_seek_ms(&F.dec, ms)) {
        ms = 0;
        dec_seek_ms(&F.dec, 0);
    }
    if (!output_for(F.dec.meta->stream_rate)) {
        close_decoder();
        set_state(MF_ST_ERROR, "no memory for the audio buffer");
        return;
    }
    F.segs[0] = (seg_t){.qi = F.dec_qi, .at = 0, .base_ms = ms, .rate = F.stream_rate, .meta = NULL};
    F.nsegs = 1;
    LOCK();
    F.heard_qi = -1; /* pushes the new file's text on the next bookkeeping */
    F.error[0] = 0;
    UNLOCK();
    set_state(MF_ST_PLAYING, NULL);
}

/* ------------------------------------------------------------------ the task */

static void bookkeeping(void)
{
    static uint32_t last_s = UINT32_MAX;
    if (!F.owner || F.nsegs == 0 || (F.state != MF_ST_PLAYING && F.state != MF_ST_PAUSED)) {
        return;
    }
    const uint64_t played = net_audio_played(NET_SRC_FILE);
    int k = 0;
    while (k + 1 < F.nsegs && played >= F.segs[k + 1].at) {
        k++;
    }
    /* segments heard to the end are dropped */
    if (k > 0) {
        for (int i = 0; i < k; i++) {
            meta_free(F.segs[i].meta);
        }
        memmove(&F.segs[0], &F.segs[k], sizeof(seg_t) * (size_t)(F.nsegs - k));
        F.nsegs -= k;
    }
    seg_t *s = &F.segs[0];
    const tmeta_t *m = s->meta ? s->meta : (F.dec_on && F.dec_qi == s->qi ? F.dec.meta : NULL);
    if (!m) {
        return;
    }
    const uint32_t pos = s->base_ms + (uint32_t)((played > s->at ? played - s->at : 0) * 1000u / s->rate);
    bool changed = false;
    LOCK();
    if (F.heard_qi != s->qi || strcmp(F.heard.path, m->path)) {
        F.heard_qi = s->qi;
        F.heard = *m;
        F.heard.art = NULL;
        F.heard_art = m->art_len > 0;
        F.gen++;
        changed = true;
    }
    F.pos_ms = pos;
    const uint32_t len_ms = F.heard.len_ms;
    UNLOCK();
    if (changed) {
        push_meta(m);
        last_s = UINT32_MAX;
        save_resume();
    }
    if (pos / 1000 != last_s) {
        last_s = pos / 1000;
        net_audio_set_progress(NET_SRC_FILE, pos / 1000, len_ms / 1000);
    }
    /* the end of the queue */
    if (F.state == MF_ST_PLAYING && F.dec_done && !F.dec_on && F.nsegs == 1 && F.written > 0 && played >= F.written) {
        ESP_LOGI(TAG, "end of the queue");
        LOCK();
        F.pos_ms = 0;
        UNLOCK();
        set_state(MF_ST_STOPPED, NULL);
        unlink(RESUME_FILE);
    }
    if (F.state == MF_ST_PLAYING && esp_timer_get_time() - F.resume_at > RESUME_EVERY_US) {
        save_resume();
    }
}

static void save_resume(void)
{
    F.resume_at = esp_timer_get_time();
    if (F.heard_qi < 0 || F.heard_qi >= F.count) {
        return;
    }
    const char *p = qpath(F.heard_qi);
    if (strncmp(p, "/sdcard/", 8) && strncmp(p, "/usb/", 5)) {
        return;
    }
    if (!sdcard_mount()) {
        return;
    }
    char dir[64];
    snprintf(dir, sizeof(dir), "%s/sdr7b", sdcard_root());
    mkdir(dir, 0777);
    FILE *f = fopen(RESUME_FILE, "w");
    if (f) {
        fprintf(f, "%s\n%u\n", p, (unsigned)(F.pos_ms / 1000));
        fclose(f);
    }
}

/* the decoder's next block into the media buffer */
static void decode_step(void)
{
    if (F.out_off < F.out_n) {
        const uint32_t k = net_audio_write(NET_SRC_FILE, F.out + 2 * F.out_off, (uint32_t)(F.out_n - F.out_off), 0);
        F.out_off += (int)k;
        F.written += k;
        return;
    }
    if (!F.dec_on) {
        if (F.dec_done) {
            return;
        }
        /* the next file, gapless */
        const int prev = F.nsegs ? F.segs[F.nsegs - 1].qi : -1;
        const int nxt = order_next(prev, false);
        if (nxt < 0 || F.nsegs >= MAX_SEGS || !open_from(nxt, false)) {
            F.dec_done = nxt < 0 || F.nsegs < MAX_SEGS; /* segment map full: try again when one was heard */
            if (F.dec_done) {
                net_audio_end_of_stream(NET_SRC_FILE);
            }
            return;
        }
        if (F.dec.meta->stream_rate != F.stream_rate) {
            F.drain = true; /* written when the buffer has played out */
            net_audio_end_of_stream(NET_SRC_FILE);
            return;
        }
        F.segs[F.nsegs++] = (seg_t){.qi = F.dec_qi, .at = F.written, .base_ms = 0, .rate = F.stream_rate};
        return;
    }
    if (F.drain) {
        if (net_audio_played(NET_SRC_FILE) < F.written) {
            return;
        }
        /* everything heard: restart the stream at the new rate */
        tmeta_t *keep = F.dec.meta;
        const int qi = F.dec_qi;
        if (!output_for(keep->stream_rate)) {
            close_decoder();
            set_state(MF_ST_ERROR, "no memory for the audio buffer");
            return;
        }
        F.segs[0] = (seg_t){.qi = qi, .at = 0, .base_ms = 0, .rate = F.stream_rate};
        F.nsegs = 1;
        LOCK();
        F.heard_qi = -1;
        UNLOCK();
        return;
    }
    const int n = dec_read(&F.dec, F.out);
    if (n == -2) {
        /* AAC with SBR: the rate is known after the first frame - restart this file at the real rate */
        stream_setup(&F.dec);
        if (F.written == 0 || F.nsegs <= 1) {
            const int qi = F.dec_qi;
            const uint32_t base = F.nsegs ? F.segs[0].base_ms : 0;
            if (output_for(F.dec.meta->stream_rate)) {
                F.segs[0] = (seg_t){.qi = qi, .at = 0, .base_ms = base, .rate = F.stream_rate};
                F.nsegs = 1;
                LOCK();
                F.heard_qi = -1;
                UNLOCK();
            }
        } else {
            F.nsegs--; /* not started yet: wait for the buffer to play out */
            F.drain = true;
            net_audio_end_of_stream(NET_SRC_FILE);
        }
        return;
    }
    if (n <= 0) {
        /* end of this file: its text goes to its segment, the decoder moves on */
        for (int i = F.nsegs - 1; i >= 0; i--) {
            if (F.segs[i].qi == F.dec_qi && !F.segs[i].meta) {
                F.segs[i].meta = F.dec.meta;
                F.dec.meta = NULL;
                break;
            }
        }
        if (n < 0) {
            F.files_failed++;
        }
        close_decoder();
        return;
    }
    F.out_n = n;
    F.out_off = 0;
}

static void do_cmd(mf_cmd_t cmd, int arg)
{
    const int heard = F.heard_qi >= 0 ? F.heard_qi : (F.nsegs ? F.segs[0].qi : -1);
    const uint32_t pos_s = F.pos_ms / 1000;
    if (F.count == 0) {
        return;
    }
    switch (cmd) {
    case MF_CMD_PLAY_PAUSE:
        do_cmd(F.state == MF_ST_PLAYING ? MF_CMD_PAUSE : MF_CMD_PLAY, 0);
        break;
    case MF_CMD_PLAY:
        if (F.state == MF_ST_PAUSED && F.owner) {
            net_audio_pause(NET_SRC_FILE, false);
            set_state(MF_ST_PLAYING, NULL);
        } else if (F.state != MF_ST_PLAYING) {
            start_at(heard >= 0 ? heard : F.order[0], F.state == MF_ST_PAUSED ? F.pos_ms : 0);
        }
        break;
    case MF_CMD_PAUSE:
        if (F.state == MF_ST_PLAYING) {
            net_audio_pause(NET_SRC_FILE, true);
            set_state(MF_ST_PAUSED, NULL);
            save_resume();
        }
        break;
    case MF_CMD_STOP:
        if (F.state == MF_ST_PLAYING || F.state == MF_ST_PAUSED) {
            save_resume();
            close_decoder();
            if (F.owner) {
                net_audio_flush_sync(NET_SRC_FILE, 300);
                net_audio_pause(NET_SRC_FILE, false);
            }
            segs_clear();
            F.written = 0;
            F.out_n = F.out_off = 0;
            LOCK();
            F.pos_ms = 0;
            UNLOCK();
            set_state(MF_ST_STOPPED, NULL);
        }
        break;
    case MF_CMD_NEXT: {
        const int n = order_next(heard, true);
        if (n >= 0) {
            start_at(n, 0);
        }
        break;
    }
    case MF_CMD_PREV:
        start_at(pos_s >= PREV_RESTART_S || heard < 0 ? (heard >= 0 ? heard : F.order[0]) : order_prev(heard), 0);
        break;
    case MF_CMD_INDEX:
        if (arg >= 0 && arg < F.count) {
            start_at(arg, 0);
        }
        break;
    case MF_CMD_SEEK:
    case MF_CMD_SEEK_REL: {
        if (heard < 0) {
            break;
        }
        int64_t s = cmd == MF_CMD_SEEK ? arg : (int64_t)pos_s + arg;
        const int64_t len = F.heard.len_ms / 1000;
        if (s < 0) {
            s = 0;
        }
        if (len > 0 && s > len - 1) {
            s = len > 1 ? len - 1 : 0;
        }
        const bool paused = F.state == MF_ST_PAUSED;
        start_at(heard, (uint32_t)s * 1000u);
        if (paused && F.state == MF_ST_PLAYING) {
            net_audio_pause(NET_SRC_FILE, true);
            set_state(MF_ST_PAUSED, NULL);
        }
        break;
    }
    }
}

/* Queue name: the folder's name, or what the medium is for the top folder of a mount ("cd" reads badly). */
static void root_name(const char *dir, const char *name, char *out, size_t cap)
{
    snprintf(out, cap, "%s", !strcmp(dir, "/cd")      ? "Data CD"
                             : !strcmp(dir, "/usb")    ? "USB stick"
                             : !strcmp(dir, "/sdcard") ? "SD card"
                                                       : name);
}

static void do_play(char *path, uint32_t start_s)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        set_state(MF_ST_ERROR, "not found");
        return;
    }
    close_decoder();
    queue_clear();
    char qname[64];
    int first = 0;
    const char *base = strrchr(path, '/');
    if (S_ISDIR(st.st_mode)) {
        queue_folder(path, true); /* with its subfolders */
        root_name(path, base ? base + 1 : path, qname, sizeof(qname));
    } else if (media_kind(path) == MF_KIND_M3U) {
        queue_m3u(path);
        snprintf(qname, sizeof(qname), "%s", base ? base + 1 : path);
    } else {
        char dir[256];
        snprintf(dir, sizeof(dir), "%s", path);
        char *s = strrchr(dir, '/');
        if (s) {
            *s = 0;
        }
        queue_folder(dir, false); /* a file: the rest of its folder */
        const char *dn = strrchr(dir, '/');
        root_name(dir, dn ? dn + 1 : dir, qname, sizeof(qname));
        first = -1;
        for (int i = 0; i < F.bn; i++) {
            if (!strcmp(qpath(i), path)) {
                first = i;
                break;
            }
        }
        if (first < 0) {
            /* not a playable kind by its name: queue it alone and let the decoder decide */
            F.bn = 0;
            F.bused = 0;
            queue_add(path);
            first = 0;
        }
    }
    LOCK();
    F.count = F.bn;
    snprintf(F.qname, sizeof(F.qname), "%s", qname);
    order_build(first);
    F.gen++;
    const int count = F.count;
    UNLOCK();
    if (count == 0) {
        set_state(MF_ST_ERROR, "no playable files");
        return;
    }
    ESP_LOGI(TAG, "queue: %d files from %s", count, path);
    start_at(F.shuffle ? F.order[0] : first, start_s * 1000u);
}

static void media_task(void *arg)
{
    (void)arg;
    for (;;) {
        const bool busy = F.state == MF_ST_PLAYING || (F.state == MF_ST_PAUSED && F.owner);
        bool can_write = false;
        if (busy && F.owner) {
            const bool pending = F.out_off < F.out_n;
            const bool more = F.dec_on || (!F.dec_done && !F.drain && F.nsegs < MAX_SEGS);
            can_write = (pending || more) && net_audio_room(NET_SRC_FILE) >= (pending ? 1 : OUT_FRAMES);
            if (F.drain) {
                can_write = net_audio_played(NET_SRC_FILE) >= F.written;
            }
        }
        msg_t m;
        if (xQueueReceive(F.q, &m, can_write ? 0 : pdMS_TO_TICKS(busy ? 40 : 250)) == pdTRUE) {
            switch (m.id) {
            case M_PLAY:
                do_play(m.path, (uint32_t)m.a);
                heap_caps_free(m.path);
                break;
            case M_CMD:
                do_cmd((mf_cmd_t)m.a, m.b);
                break;
            case M_SHUFFLE:
                LOCK();
                F.shuffle = m.a != 0;
                order_build(F.heard_qi);
                F.gen++;
                UNLOCK();
                if (F.dec_on && F.dec_qi != F.heard_qi && F.heard_qi >= 0 && F.state == MF_ST_PLAYING) {
                    start_at(F.heard_qi, F.pos_ms); /* the next file was decoded already: in the new order now */
                }
                break;
            case M_REPEAT:
                LOCK();
                F.repeat = (mf_repeat_t)m.a;
                F.gen++;
                UNLOCK();
                if (F.dec_done && (F.state == MF_ST_PLAYING || F.state == MF_ST_PAUSED)) {
                    F.dec_done = false; /* repeat switched on near the end */
                }
                break;
            case M_LOST:
                if (F.state == MF_ST_PLAYING || F.state == MF_ST_PAUSED) {
                    save_resume();
                    close_decoder();
                    segs_clear();
                    set_state(MF_ST_STOPPED, NULL);
                }
                break;
            case M_RELEASE:
                if (F.state != MF_ST_PLAYING && F.state != MF_ST_PAUSED) {
                    release_output();
                }
                break;
            }
            continue;
        }
        if (busy && F.owner && can_write) {
            decode_step();
        }
        bookkeeping();
        if (F.state == MF_ST_PLAYING && !F.owner) {
            set_state(MF_ST_STOPPED, NULL);
        }
    }
}

/* ------------------------------------------------------------------ API */

void media_file_init(void)
{
    if (F.task) {
        return;
    }
    F.heard_qi = -1;
    F.dec_qi = -1;
    F.lock = xSemaphoreCreateMutex();
    F.q = xQueueCreate(8, sizeof(msg_t));
    F.ibuf = heap_caps_aligned_alloc(64, IBUF, MALLOC_CAP_SPIRAM);
    F.pool = heap_caps_malloc(POOL_BYTES, MALLOC_CAP_SPIRAM);
    F.offs = heap_caps_malloc(sizeof(uint32_t) * QUEUE_MAX, MALLOC_CAP_SPIRAM);
    F.order = heap_caps_malloc(sizeof(uint16_t) * QUEUE_MAX, MALLOC_CAP_SPIRAM);
    F.out = heap_caps_malloc(sizeof(int16_t) * 2 * OUT_FRAMES, MALLOC_CAP_SPIRAM);
    s_tmp = heap_caps_malloc(sizeof(int16_t) * 2 * OUT_FRAMES, MALLOC_CAP_SPIRAM);
    if (!F.lock || !F.q || !F.ibuf || !F.pool || !F.offs || !F.order || !F.out || !s_tmp) {
        ESP_LOGE(TAG, "out of memory - no music player");
        return;
    }
    F.dec.in.fd = -1;
    /* minimp3 keeps ~16 KB of scratch on the stack; FAAD2's HE-AAC v2 path ~60 KB more (see dlna.c) */
    if (xTaskCreatePinnedToCoreWithCaps(media_task, "media_file", 96 * 1024, NULL, 6, &F.task, 0,
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
        ESP_LOGE(TAG, "no task - no music player");
        F.task = NULL;
    }
}

bool media_file_play(const char *path, uint32_t start_s)
{
    if (!F.task || !path || !*path) {
        return false;
    }
    const size_t n = strlen(path) + 1;
    char *copy = heap_caps_malloc(n, MALLOC_CAP_SPIRAM);
    if (!copy) {
        return false;
    }
    memcpy(copy, path, n);
    post(M_PLAY, (int)start_s, 0, copy);
    return true;
}

void media_file_cmd(mf_cmd_t cmd, int arg)
{
    if (F.task) {
        post(M_CMD, (int)cmd, arg, NULL);
    }
}

void media_file_set_shuffle(bool on)
{
    if (F.task) {
        post(M_SHUFFLE, on, 0, NULL);
    }
}

void media_file_set_repeat(mf_repeat_t r)
{
    if (F.task && (unsigned)r <= MF_REPEAT_ONE) {
        post(M_REPEAT, (int)r, 0, NULL);
    }
}

bool media_file_resume(void)
{
    if (!sdcard_mount()) {
        return false;
    }
    FILE *f = fopen(RESUME_FILE, "r");
    if (!f) {
        return false;
    }
    char path[300] = "", num[16] = "";
    const bool ok = fgets(path, sizeof(path), f) && fgets(num, sizeof(num), f);
    fclose(f);
    if (!ok) {
        return false;
    }
    path[strcspn(path, "\r\n")] = 0;
    return media_file_play(path, (uint32_t)strtoul(num, NULL, 10));
}

void media_file_get_status(media_file_status_t *o)
{
    memset(o, 0, sizeof(*o));
    o->index = -1;
    if (!F.lock) {
        return;
    }
    LOCK();
    o->state = F.state;
    o->owner = F.owner;
    if (F.heard_qi >= 0) {
        snprintf(o->path, sizeof(o->path), "%s", F.heard.path);
        memcpy(o->title, F.heard.title, sizeof(o->title));
        memcpy(o->artist, F.heard.artist, sizeof(o->artist));
        memcpy(o->album, F.heard.album, sizeof(o->album));
        o->track = F.heard.track;
        o->year = F.heard.year;
        memcpy(o->codec, F.heard.codec, sizeof(o->codec));
        o->rate = F.heard.rate;
        o->stream_rate = F.heard.stream_rate;
        o->bits = F.heard.bits;
        o->channels = F.heard.ch;
        o->kbps = F.heard.kbps;
        o->len_s = F.heard.len_ms / 1000;
        o->pos_s = F.pos_ms / 1000;
        o->has_art = F.heard_art;
    }
    o->index = F.heard_qi;
    o->count = F.count;
    snprintf(o->queue_name, sizeof(o->queue_name), "%s", F.qname);
    o->shuffle = F.shuffle;
    o->repeat = F.repeat;
    snprintf(o->error, sizeof(o->error), "%s", F.error);
    o->files_ok = F.files_ok;
    o->files_failed = F.files_failed;
    o->gen = F.gen;
    UNLOCK();
    if (o->owner && o->stream_rate) {
        o->buffer_ms = (uint32_t)((uint64_t)net_audio_buffered(NET_SRC_FILE) * 1000u / o->stream_rate);
    }
}

bool media_file_queue_name(int i, char *out, size_t cap)
{
    if (!F.lock || !cap) {
        return false;
    }
    bool ok = false;
    LOCK();
    if (i >= 0 && i < F.count) {
        const char *p = qpath(i);
        const char *b = strrchr(p, '/');
        snprintf(out, cap, "%s", b ? b + 1 : p);
        ok = true;
    }
    UNLOCK();
    return ok;
}

bool media_file_queue_path(int i, char *out, size_t cap)
{
    if (!F.lock || !cap) {
        return false;
    }
    bool ok = false;
    LOCK();
    if (i >= 0 && i < F.count) {
        snprintf(out, cap, "%s", qpath(i));
        ok = true;
    }
    UNLOCK();
    return ok;
}

void media_file_release_if_idle(void)
{
    if (F.owner) {
        post(M_RELEASE, 0, 0, NULL);
    }
}

void media_file_print(const char *what)
{
    media_file_status_t s;
    media_file_get_status(&s);
    if (what && !strcmp(what, "queue")) {
        printf("queue \"%s\": %d files%s\n", s.queue_name, s.count, s.shuffle ? " (shuffled)" : "");
        char name[128];
        for (int i = 0; i < s.count && i < 200; i++) {
            if (media_file_queue_name(i, name, sizeof(name))) {
                printf(" %c%4d  %s\n", i == s.index ? '>' : ' ', i + 1, name);
            }
        }
        if (s.count > 200) {
            printf("  ... %d more\n", s.count - 200);
        }
        return;
    }
    static const char *const rep[] = {"off", "all", "one"};
    printf("music: %s%s\n", media_file_state_name(s.state), s.owner ? " (holds the output)" : "");
    if (s.index >= 0) {
        printf("  file   %s\n", s.path);
        printf("  title  %s\n  artist %s\n  album  %s\n", s.title, s.artist, s.album);
        printf("  format %s, %u Hz%s, %u bit, %u ch, %u kbit/s\n", s.codec, (unsigned)s.rate,
               s.stream_rate != s.rate ? " (halved before resampling)" : "", s.bits, s.channels, (unsigned)s.kbps);
        printf("  time   %u:%02u / %u:%02u, buffer %u ms, cover %s\n", (unsigned)(s.pos_s / 60),
               (unsigned)(s.pos_s % 60), (unsigned)(s.len_s / 60), (unsigned)(s.len_s % 60), (unsigned)s.buffer_ms,
               s.has_art ? "yes" : "no");
    }
    printf("  queue  \"%s\" %d / %d, shuffle %s, repeat %s\n", s.queue_name, s.index + 1, s.count,
           s.shuffle ? "on" : "off", rep[s.repeat]);
    printf("  files  %u opened, %u failed%s%s\n", (unsigned)s.files_ok, (unsigned)s.files_failed,
           s.error[0] ? ", last error: " : "", s.error);
}
