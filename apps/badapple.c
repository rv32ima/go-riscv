/*
 * badapple - Full RV64GC Linux /dev/dom0 (virtio-dom) Bad Apple!! player
 *
 * 100% guest-decoded video (320x240@30fps 1-bit BAPP RLE) AND 100% guest-decoded
 * audio (22050Hz mono 4-bit block-aligned IMA-ADPCM) streamed to the browser
 * over /dev/dom0 binary frames ("VDB\x01"):
 *   - kind 1: 2D Canvas draw-list bytecode (BLIT_1BIT + live PCM oscilloscope)
 *   - kind 2: Raw s16le PCM audio chunks into browser WebAudio ring scheduler
 *   - kind 3: Audio stream control (flush/stop on pause, seek, exit)
 *
 * Also drives a resizable Preact VDOM player chrome with clickable scrub bar,
 * palette switcher, oscilloscope toggle, pixel/smooth scaling, and live window
 * resize events back into Linux via poll(/dev/dom0).
 */

#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#define VIDEO_PATH "/usr/share/badapple/badapple.bin"
#define AUDIO_PATH "/usr/share/badapple/badapple.adpcm"
#define CANVAS_ID  "ba-screen"

#define VDB_KIND_CANVAS     1
#define VDB_KIND_AUDIO_PCM  2
#define VDB_KIND_AUDIO_CTRL 3

#define CV_OP_CLEAR        0x01
#define CV_OP_FILL_STYLE   0x02
#define CV_OP_STROKE_STYLE 0x03
#define CV_OP_FILL_RECT    0x04
#define CV_OP_STROKE_RECT  0x05
#define CV_OP_LINE         0x06
#define CV_OP_ARC          0x07
#define CV_OP_TEXT         0x08
#define CV_OP_BLIT_1BIT    0x10

#define AUDIO_PREROLL_BLOCKS 4 /* ~133ms WebAudio jitter cushion */

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void wr16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

static void write_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    while (len > 0) {
        ssize_t n = write(fd, p, len);
        if (n < 0) {
            if (errno == EINTR) continue;
            return;
        }
        p += (size_t)n;
        len -= (size_t)n;
    }
}

/* ==================== Minimal JSON Field Readers ==================== */

static bool json_get_str(const char *json, const char *key, char *out, size_t cap) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    size_t n = 0;
    while (*p && *p != '"' && n + 1 < cap) {
        if (*p == '\\' && p[1]) {
            p++;
            out[n++] = *p++;
        } else {
            out[n++] = *p++;
        }
    }
    out[n] = '\0';
    return true;
}

static bool json_get_int(const char *json, const char *key, int *out) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '-' && (*p < '0' || *p > '9')) return false;
    *out = (int)strtol(p, NULL, 10);
    return true;
}

/* ==================== BAPP Video Reader ==================== */

typedef struct {
    const uint8_t *data;
    size_t size;
    uint16_t width;
    uint16_t height;
    uint16_t fps;
    uint32_t num_frames;
    uint32_t *offs;
    uint32_t *lens;
} video_t;

static uint8_t *load_file_bytes(const char *path, size_t *out_size) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) return NULL;
    struct stat st;
    if (fstat(fd, &st) < 0 || st.st_size < 16) {
        close(fd);
        return NULL;
    }
    size_t sz = (size_t)st.st_size;
    void *m = mmap(NULL, sz, PROT_READ, MAP_PRIVATE, fd, 0);
    if (m != MAP_FAILED) {
        close(fd);
        *out_size = sz;
        return (uint8_t *)m;
    }
    uint8_t *buf = (uint8_t *)malloc(sz);
    if (!buf) {
        close(fd);
        return NULL;
    }
    size_t got = 0;
    while (got < sz) {
        ssize_t r = read(fd, buf + got, sz - got);
        if (r < 0) {
            if (errno == EINTR) continue;
            free(buf);
            close(fd);
            return NULL;
        }
        if (r == 0) break;
        got += (size_t)r;
    }
    close(fd);
    if (got < sz) {
        free(buf);
        return NULL;
    }
    *out_size = sz;
    return buf;
}

static bool video_open(video_t *v, const char *path) {
    memset(v, 0, sizeof(*v));
    size_t sz = 0;
    const uint8_t *m = load_file_bytes(path, &sz);
    if (!m) return false;

    v->data = m;
    v->size = sz;
    if (memcmp(v->data, "BAPP", 4) != 0) return false;
    v->width = rd16(v->data + 4);
    v->height = rd16(v->data + 6);
    v->fps = rd16(v->data + 8);
    if (v->fps == 0) v->fps = 30;
    v->num_frames = rd32(v->data + 12);

    v->offs = (uint32_t *)malloc(v->num_frames * sizeof(uint32_t));
    v->lens = (uint32_t *)malloc(v->num_frames * sizeof(uint32_t));
    if (!v->offs || !v->lens) return false;

    size_t pos = 16;
    uint32_t count = 0;
    for (uint32_t i = 0; i < v->num_frames; i++) {
        if (pos + 4 > v->size) break;
        uint32_t flen = rd32(v->data + pos);
        pos += 4;
        if (pos + flen > v->size) break;
        v->offs[i] = (uint32_t)pos;
        v->lens[i] = flen;
        pos += flen;
        count++;
    }
    v->num_frames = count;
    return count > 0;
}

/* Decode RLE frame directly into MSB-first packed 1-bit bitmap (size = ceil(w*h/8)) */
static void video_decode_1bit(const video_t *v, uint32_t frame_idx, uint8_t *bits) {
    uint32_t total_px = (uint32_t)v->width * (uint32_t)v->height;
    uint32_t bit_bytes = (total_px + 7) >> 3;
    memset(bits, 0, bit_bytes);
    if (frame_idx >= v->num_frames) return;

    const uint8_t *p = v->data + v->offs[frame_idx];
    const uint8_t *end = p + v->lens[frame_idx];
    uint32_t px = 0;
    uint8_t color = 0;

    while (p < end && px < total_px) {
        uint32_t run = *p++;
        if (run == 255) {
            if (p + 2 > end) break;
            run = rd16(p);
            p += 2;
        }
        if (run > total_px - px) run = total_px - px;

        if (color && run > 0) {
            uint32_t cur = px;
            uint32_t rem = run;
            /* Leading unaligned bits */
            uint32_t bit_off = cur & 7;
            if (bit_off != 0) {
                uint32_t take = 8 - bit_off;
                if (take > rem) take = rem;
                uint8_t mask = (uint8_t)(((1U << take) - 1U) << (8 - bit_off - take));
                bits[cur >> 3] |= mask;
                cur += take;
                rem -= take;
            }
            /* Full bytes */
            if (rem >= 8) {
                uint32_t full = rem >> 3;
                memset(bits + (cur >> 3), 0xff, full);
                cur += full << 3;
                rem &= 7;
            }
            /* Trailing bits */
            if (rem > 0) {
                uint8_t mask = (uint8_t)(0xffU << (8 - rem));
                bits[cur >> 3] |= mask;
            }
        }
        px += run;
        color ^= 1;
    }
}

/* ==================== Block-Aligned IMA-ADPCM Audio Reader ==================== */

static const int8_t IMA_INDEX_TABLE[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8,
};

static const int16_t IMA_STEP_TABLE[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
    19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279, 307,
    337, 371, 408, 449, 494, 544, 598, 658, 724, 796,
    876, 963, 1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066,
    2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358,
    5894, 6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899,
    15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794, 32767,
};

typedef struct {
    const uint8_t *data;
    size_t size;
    uint32_t sample_rate;
    uint32_t spb;
    uint32_t num_blocks;
    uint32_t block_bytes;
} adpcm_t;

static bool adpcm_open(adpcm_t *a, const char *path) {
    memset(a, 0, sizeof(*a));
    size_t sz = 0;
    const uint8_t *m = load_file_bytes(path, &sz);
    if (!m) return false;

    a->data = m;
    a->size = sz;
    if (memcmp(a->data, "IADP", 4) != 0) return false;
    a->sample_rate = rd32(a->data + 4);
    a->spb = rd32(a->data + 8);
    a->num_blocks = rd32(a->data + 12);
    a->block_bytes = 4 + ((a->spb) / 2);
    if (a->spb < 2 || a->spb > 4096) return false;
    if (16 + (size_t)a->num_blocks * a->block_bytes > a->size) {
        a->num_blocks = (uint32_t)((a->size - 16) / a->block_bytes);
    }
    return a->num_blocks > 0;
}

static uint32_t adpcm_decode_block(const adpcm_t *a, uint32_t blk_idx, int16_t *out) {
    if (!a->data || blk_idx >= a->num_blocks) return 0;
    const uint8_t *p = a->data + 16 + (size_t)blk_idx * a->block_bytes;
    int32_t pred = (int16_t)rd16(p);
    int32_t idx = p[2];
    if (idx > 88) idx = 88;
    out[0] = (int16_t)pred;

    const uint8_t *nibs = p + 4;
    for (uint32_t i = 1; i < a->spb; i++) {
        uint32_t k = i - 1;
        uint8_t byte = nibs[k >> 1];
        uint8_t nib = (k & 1) ? (byte >> 4) : (byte & 0x0f);
        int32_t step = IMA_STEP_TABLE[idx];
        int32_t diff = step >> 3;
        if (nib & 1) diff += step >> 2;
        if (nib & 2) diff += step >> 1;
        if (nib & 4) diff += step;
        if (nib & 8) pred -= diff;
        else pred += diff;
        if (pred > 32767) pred = 32767;
        else if (pred < -32768) pred = -32768;
        idx += IMA_INDEX_TABLE[nib];
        if (idx < 0) idx = 0;
        else if (idx > 88) idx = 88;
        out[i] = (int16_t)pred;
    }
    return a->spb;
}

/* ==================== Binary VDOM Packet Senders ==================== */

typedef struct {
    const char *name;
    uint8_t fg[4];
    uint8_t bg[4];
    uint8_t scope[4];
    const char *bg_hex;
    const char *accent_hex;
} palette_t;

static const palette_t PALETTES[] = {
    { "B&W",      {245, 245, 250, 255}, {  8,   8,  12, 255}, {245, 169, 184, 235}, "#08080c", "#f5a9b8" },
    { "catmod",   {245, 169, 184, 255}, { 11,   9,  16, 255}, { 91, 206, 250, 240}, "#0b0910", "#f5a9b8" },
    { "phosphor", { 80, 250, 123, 255}, {  4,  13,   7, 255}, {139, 233, 253, 235}, "#040d07", "#50fa7b" },
    { "cyber",    { 91, 206, 250, 255}, { 10,   6,  18, 255}, {245, 169, 184, 235}, "#0a0612", "#5bcefa" },
    { "invert",   { 12,  12,  18, 255}, {242, 242, 248, 255}, {255,  42,  85, 235}, "#f2f2f8", "#ff2a55" },
};
static const int NUM_PALETTES = (int)(sizeof(PALETTES) / sizeof(PALETTES[0]));

static uint8_t g_pkt[32768];
static uint8_t g_bits[16384];
static int16_t g_pcm[4096];
static int16_t g_scope_pcm[4096];
static uint32_t g_scope_len = 0;

static void send_audio_ctrl(int fd, uint8_t cmd) {
    uint8_t buf[9] = { 'V', 'D', 'B', 1, VDB_KIND_AUDIO_CTRL, 0, 0, 0, cmd };
    write_all(fd, buf, sizeof(buf));
}

static void send_audio_pcm(int fd, const int16_t *samples, uint32_t count, uint32_t rate, uint32_t seq) {
    if (count == 0) return;
    size_t bytes = 16 + (size_t)count * 2;
    if (bytes > sizeof(g_pkt)) return;
    g_pkt[0] = 'V'; g_pkt[1] = 'D'; g_pkt[2] = 'B'; g_pkt[3] = 1;
    g_pkt[4] = VDB_KIND_AUDIO_PCM;
    g_pkt[5] = 0;
    wr16(g_pkt + 6, 0);
    wr16(g_pkt + 8, (uint16_t)rate);
    g_pkt[10] = 1; /* mono */
    g_pkt[11] = 0; /* s16le */
    wr32(g_pkt + 12, seq);
    memcpy(g_pkt + 16, samples, (size_t)count * 2);
    write_all(fd, g_pkt, bytes);
}

static void send_video_drawlist(
    int fd,
    const video_t *v,
    const uint8_t *bits,
    const palette_t *pal,
    bool show_scope,
    const int16_t *pcm,
    uint32_t pcm_len
) {
    size_t pos = 0;
    const size_t id_len = strlen(CANVAS_ID);
    uint32_t bit_bytes = ((uint32_t)v->width * (uint32_t)v->height + 7) >> 3;

    g_pkt[pos++] = 'V'; g_pkt[pos++] = 'D'; g_pkt[pos++] = 'B'; g_pkt[pos++] = 1;
    g_pkt[pos++] = VDB_KIND_CANVAS;
    g_pkt[pos++] = 0;
    wr16(g_pkt + pos, 0); pos += 2;
    g_pkt[pos++] = (uint8_t)id_len;
    memcpy(g_pkt + pos, CANVAS_ID, id_len); pos += id_len;

    /* Opcode 0x10: BLIT_1BIT full video frame */
    g_pkt[pos++] = CV_OP_BLIT_1BIT;
    wr16(g_pkt + pos, 0); pos += 2;
    wr16(g_pkt + pos, 0); pos += 2;
    wr16(g_pkt + pos, v->width); pos += 2;
    wr16(g_pkt + pos, v->height); pos += 2;
    memcpy(g_pkt + pos, pal->fg, 4); pos += 4;
    memcpy(g_pkt + pos, pal->bg, 4); pos += 4;
    memcpy(g_pkt + pos, bits, bit_bytes); pos += bit_bytes;

    /* Optional real-time guest-decoded PCM oscilloscope via vector draw-list opcodes! */
    if (show_scope && pcm && pcm_len >= 64) {
        int16_t bar_y = (int16_t)(v->height - 40);
        int16_t mid_y = (int16_t)(v->height - 20);

        /* Translucent dark backdrop strip */
        g_pkt[pos++] = CV_OP_FILL_STYLE;
        g_pkt[pos++] = 8; g_pkt[pos++] = 8; g_pkt[pos++] = 14; g_pkt[pos++] = 178;
        g_pkt[pos++] = CV_OP_FILL_RECT;
        wr16(g_pkt + pos, 0); pos += 2;
        wr16(g_pkt + pos, (uint16_t)bar_y); pos += 2;
        wr16(g_pkt + pos, v->width); pos += 2;
        wr16(g_pkt + pos, 40); pos += 2;

        /* Center baseline */
        g_pkt[pos++] = CV_OP_STROKE_STYLE;
        g_pkt[pos++] = pal->scope[0]; g_pkt[pos++] = pal->scope[1];
        g_pkt[pos++] = pal->scope[2]; g_pkt[pos++] = 70;
        wr16(g_pkt + pos, 256); pos += 2; /* 1.0px */
        g_pkt[pos++] = CV_OP_LINE;
        wr16(g_pkt + pos, 0); pos += 2;
        wr16(g_pkt + pos, (uint16_t)mid_y); pos += 2;
        wr16(g_pkt + pos, v->width); pos += 2;
        wr16(g_pkt + pos, (uint16_t)mid_y); pos += 2;

        /* 64-segment live PCM waveform */
        g_pkt[pos++] = CV_OP_STROKE_STYLE;
        memcpy(g_pkt + pos, pal->scope, 4); pos += 4;
        wr16(g_pkt + pos, 384); pos += 2; /* 1.5px */

        int16_t prev_x = 0;
        int16_t prev_y = (int16_t)(mid_y - ((int32_t)pcm[0] * 17) / 32768);
        for (int i = 1; i < 64; i++) {
            uint32_t s_idx = ((uint32_t)i * (pcm_len - 1)) / 63;
            int16_t nx = (int16_t)((i * (int)v->width) / 63);
            int16_t ny = (int16_t)(mid_y - ((int32_t)pcm[s_idx] * 17) / 32768);
            g_pkt[pos++] = CV_OP_LINE;
            wr16(g_pkt + pos, (uint16_t)prev_x); pos += 2;
            wr16(g_pkt + pos, (uint16_t)prev_y); pos += 2;
            wr16(g_pkt + pos, (uint16_t)nx); pos += 2;
            wr16(g_pkt + pos, (uint16_t)ny); pos += 2;
            prev_x = nx;
            prev_y = ny;
        }
    }

    write_all(fd, g_pkt, pos);
}

/* ==================== VDOM Chrome Renderer ==================== */

typedef struct {
    video_t vid;
    adpcm_t aud;
    bool has_audio;

    bool playing;
    bool muted;
    bool show_scope;
    bool pixelated;
    int pal_idx;

    uint32_t cur_frame;
    uint32_t audio_next_blk;
    uint32_t audio_seq;
    uint64_t anchor_ms;
    uint32_t anchor_frame;

    int win_w;
    int win_h;
    double live_fps;
    uint64_t fps_t0;
    uint32_t fps_frames;
} player_t;

static char g_json[16384];

static void fmt_mmss(uint32_t frame, uint16_t fps, char *out, size_t cap) {
    uint32_t sec = fps ? (frame / fps) : 0;
    snprintf(out, cap, "%02u:%02u", sec / 60, sec % 60);
}

static void render_chrome(int fd, const player_t *p, bool include_geom) {
    const palette_t *pal = &PALETTES[p->pal_idx];
    double pct = p->vid.num_frames > 1
        ? (100.0 * (double)p->cur_frame / (double)(p->vid.num_frames - 1))
        : 0.0;
    char t_cur[16], t_tot[16];
    fmt_mmss(p->cur_frame, p->vid.fps, t_cur, sizeof(t_cur));
    fmt_mmss(p->vid.num_frames, p->vid.fps, t_tot, sizeof(t_tot));

    static const char *CSS =
        ".ba-root{display:flex;flex-direction:column;height:100%;min-height:0;background:#09090e;color:#e4e6f0;font-size:0.71rem;user-select:none;overflow:hidden}"
        ".ba-stage{flex:1;min-height:0;display:flex;align-items:center;justify-content:center;overflow:hidden;cursor:pointer;position:relative}"
        ".ba-cv{width:100%;height:100%;object-fit:contain;display:block}"
        ".ba-scrub{height:14px;background:#11111a;border-top:1px solid #262636;border-bottom:1px solid #262636;cursor:pointer;position:relative;flex-shrink:0}"
        ".ba-fill{height:100%;pointer-events:none}"
        ".ba-ctl{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:5px;padding:6px 8px;background:#111118;flex-shrink:0}"
        ".ba-btns{display:flex;flex-wrap:wrap;gap:4px;align-items:center}"
        ".ba-btn{background:#181824;border:1px solid #303044;color:#dce0ec;padding:2px 7px;font-family:inherit;font-size:0.68rem;cursor:pointer}"
        ".ba-btn:hover{border-color:#f5a9b8;color:#fff}"
        ".ba-btn-on{border-color:#f5a9b8;color:#f5a9b8;background:#241520}"
        ".ba-meta{font-size:0.65rem;color:#8e93a8;white-space:nowrap;font-variant-numeric:tabular-nums}"
        ".ba-meta b{color:#dce0ec;font-weight:600}";

    int n = 0;
    n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
        "{\"op\":\"mount\",\"id\":\"badapple\",\"flush\":true,\"resizable\":true,"
        "\"minWidth\":320,\"minHeight\":280,"
        "\"title\":\"badapple (%ux%u@%u)\"",
        p->vid.width, p->vid.height, p->vid.fps);
    if (include_geom) {
        n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
            ",\"width\":%d,\"height\":%d", p->win_w, p->win_h);
    }
    n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
        ",\"borderColor\":\"%s\",\"background\":\"#09090e\","
        "\"css\":\"%s\",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"ba-root\"},\"c\":["
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-stage\",\"onClick\":\"ba:toggle\",\"style\":{\"background\":\"%s\"}},\"c\":["
        "{\"t\":\"canvas\",\"k\":\"ba-cv\",\"p\":{\"data-canvas-id\":\"%s\",\"width\":%u,\"height\":%u,\"className\":\"ba-cv\",\"style\":{\"imageRendering\":\"%s\"}}}"
        "]},"
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-scrub\",\"onClick\":\"ba:seek\",\"title\":\"click to seek\"},\"c\":["
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-fill\",\"style\":{\"width\":\"%.2f%%\",\"background\":\"%s\"}}}"
        "]},"
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-ctl\"},\"c\":["
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-btns\"},\"c\":["
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn%s\",\"onClick\":\"ba:toggle\"},\"c\":[\"%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn%s\",\"onClick\":\"ba:mute\"},\"c\":[\"%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn\",\"onClick\":\"ba:pal\"},\"c\":[\"pal:%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn%s\",\"onClick\":\"ba:scope\"},\"c\":[\"scope:%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn\",\"onClick\":\"ba:pixel\"},\"c\":[\"%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ba-btn\",\"onClick\":\"ba:restart\"},\"c\":[\"00:00\"]}"
        "]},"
        "{\"t\":\"div\",\"p\":{\"className\":\"ba-meta\"},\"c\":["
        "{\"t\":\"b\",\"c\":[\"%s\"]},\" / %s · f%u · %.1ffps · %dx%d · %s\""
        "]}"
        "]}]}}\n",
        pal->accent_hex,
        CSS,
        pal->bg_hex,
        CANVAS_ID, p->vid.width, p->vid.height,
        p->pixelated ? "pixelated" : "auto",
        pct, pal->accent_hex,
        p->playing ? " ba-btn-on" : "", p->playing ? "pause" : "play",
        p->muted ? "" : " ba-btn-on", p->muted ? "muted" : "audio",
        pal->name,
        p->show_scope ? " ba-btn-on" : "", p->show_scope ? "on" : "off",
        p->pixelated ? "pixel" : "smooth",
        t_cur, t_tot, p->cur_frame, p->live_fps, p->win_w, p->win_h,
        p->has_audio ? "adpcm 22kHz" : "silent");

    if (n > 0 && (size_t)n < sizeof(g_json)) {
        write_all(fd, g_json, (size_t)n);
    }
}

/* ==================== Frame & Audio Pumping ==================== */

static void pump_audio(int fd, player_t *p) {
    if (!p->has_audio || !p->playing || p->muted) return;
    uint32_t target = p->cur_frame + AUDIO_PREROLL_BLOCKS;
    if (target > p->aud.num_blocks) target = p->aud.num_blocks;
    /* Guard against huge catch-up burst after a stall */
    if (p->audio_next_blk + 8 < p->cur_frame) {
        send_audio_ctrl(fd, 0);
        p->audio_next_blk = p->cur_frame;
    }
    while (p->audio_next_blk < target) {
        uint32_t n = adpcm_decode_block(&p->aud, p->audio_next_blk, g_pcm);
        if (n == 0) break;
        send_audio_pcm(fd, g_pcm, n, p->aud.sample_rate, p->audio_seq++);
        if (p->audio_next_blk == p->cur_frame || g_scope_len == 0) {
            memcpy(g_scope_pcm, g_pcm, n * sizeof(int16_t));
            g_scope_len = n;
        }
        p->audio_next_blk++;
    }
}

static void draw_current_frame(int fd, player_t *p) {
    if (p->has_audio && p->show_scope && p->cur_frame < p->aud.num_blocks) {
        uint32_t n = adpcm_decode_block(&p->aud, p->cur_frame, g_scope_pcm);
        g_scope_len = n;
    }
    video_decode_1bit(&p->vid, p->cur_frame, g_bits);
    send_video_drawlist(fd, &p->vid, g_bits, &PALETTES[p->pal_idx], p->show_scope, g_scope_pcm, g_scope_len);
}

static void seek_to_frame(int fd, player_t *p, uint32_t frame) {
    if (frame >= p->vid.num_frames) frame = p->vid.num_frames - 1;
    p->cur_frame = frame;
    p->anchor_frame = frame;
    p->anchor_ms = now_ms();
    p->audio_next_blk = frame;
    send_audio_ctrl(fd, 0);
    if (p->playing) {
        pump_audio(fd, p);
    }
    draw_current_frame(fd, p);
    render_chrome(fd, p, false);
}

/* ==================== Event Dispatch ==================== */

static void handle_event(int fd, player_t *p, const char *line) {
    char ev[32] = {0}, id[64] = {0}, surf[64] = {0};
    json_get_str(line, "event", ev, sizeof(ev));
    json_get_str(line, "id", id, sizeof(id));
    json_get_str(line, "surfaceId", surf, sizeof(surf));

    if (strcmp(ev, "close") == 0) {
        g_stop = 1;
        return;
    }

    if (strcmp(ev, "resize") == 0) {
        int w = 0, h = 0;
        if (json_get_int(line, "width", &w) && w > 100) p->win_w = w;
        if (json_get_int(line, "height", &h) && h > 100) p->win_h = h;
        render_chrome(fd, p, false);
        return;
    }

    if (strcmp(ev, "click") == 0) {
        if (strcmp(id, "ba:toggle") == 0) {
            p->playing = !p->playing;
            if (p->playing) {
                if (p->cur_frame + 1 >= p->vid.num_frames) p->cur_frame = 0;
                p->anchor_frame = p->cur_frame;
                p->anchor_ms = now_ms();
                p->audio_next_blk = p->cur_frame;
                p->fps_t0 = p->anchor_ms;
                p->fps_frames = 0;
                send_audio_ctrl(fd, 0);
                pump_audio(fd, p);
                draw_current_frame(fd, p);
            } else {
                send_audio_ctrl(fd, 0);
                p->live_fps = 0.0;
            }
            render_chrome(fd, p, false);
            return;
        }
        if (strcmp(id, "ba:mute") == 0) {
            p->muted = !p->muted;
            if (p->muted) {
                send_audio_ctrl(fd, 0);
            } else if (p->playing) {
                p->audio_next_blk = p->cur_frame;
                send_audio_ctrl(fd, 0);
                pump_audio(fd, p);
            }
            render_chrome(fd, p, false);
            return;
        }
        if (strcmp(id, "ba:pal") == 0) {
            p->pal_idx = (p->pal_idx + 1) % NUM_PALETTES;
            draw_current_frame(fd, p);
            render_chrome(fd, p, false);
            return;
        }
        if (strcmp(id, "ba:scope") == 0) {
            p->show_scope = !p->show_scope;
            draw_current_frame(fd, p);
            render_chrome(fd, p, false);
            return;
        }
        if (strcmp(id, "ba:pixel") == 0) {
            p->pixelated = !p->pixelated;
            render_chrome(fd, p, false);
            return;
        }
        if (strcmp(id, "ba:restart") == 0) {
            p->playing = true;
            seek_to_frame(fd, p, 0);
            return;
        }
        if (strcmp(id, "ba:seek") == 0) {
            int cx = 0, cw = 0;
            json_get_int(line, "x", &cx);
            if (!json_get_int(line, "w", &cw) || cw <= 0) cw = p->win_w;
            if (cx < 0) cx = 0;
            if (cx > cw) cx = cw;
            uint32_t target = (uint32_t)(((uint64_t)cx * (p->vid.num_frames - 1)) / (uint64_t)cw);
            seek_to_frame(fd, p, target);
            return;
        }
    }
}

static bool ensure_asset(int vdom_fd, const char *local_path, const char *asset_name, char *resolved, size_t cap) {
    if (access(local_path, R_OK) == 0) {
        snprintf(resolved, cap, "%s", local_path);
        return true;
    }
    char dom_path[128];
    snprintf(dom_path, sizeof(dom_path), "/dom/assets/%s", asset_name);
    if (access(dom_path, R_OK) == 0) {
        snprintf(resolved, cap, "%s", dom_path);
        return true;
    }
    printf("badapple: fetching %s...\n", asset_name);
    fflush(stdout);
    char req[160];
    int rn = snprintf(req, sizeof(req), "{\"op\":\"fetch_asset\",\"name\":\"%s\"}\n", asset_name);
    write_all(vdom_fd, req, (size_t)rn);

    char buf[2048];
    size_t blen = 0;
    uint64_t deadline = now_ms() + 60000ULL;
    while (!g_stop && now_ms() < deadline) {
        struct pollfd pfd = { .fd = vdom_fd, .events = POLLIN, .revents = 0 };
        int pr = poll(&pfd, 1, 200);
        if (pr <= 0 || !(pfd.revents & POLLIN)) continue;
        ssize_t r = read(vdom_fd, buf + blen, sizeof(buf) - 1 - blen);
        if (r <= 0) break;
        blen += (size_t)r;
        buf[blen] = '\0';
        char *start = buf, *nl;
        while ((nl = strchr(start, '\n')) != NULL) {
            *nl = '\0';
            char ev[32] = {0}, nm[64] = {0};
            if (json_get_str(start, "event", ev, sizeof(ev)) && strcmp(ev, "asset") == 0 &&
                json_get_str(start, "name", nm, sizeof(nm)) && strcmp(nm, asset_name) == 0) {
                if (strstr(start, "\"ok\":true") != NULL) {
                    snprintf(resolved, cap, "%s", dom_path);
                    return access(dom_path, R_OK) == 0;
                }
                return false;
            }
            start = nl + 1;
        }
        size_t rem = (size_t)((buf + blen) - start);
        if (rem > 0 && start != buf) memmove(buf, start, rem);
        blen = rem;
    }
    return false;
}

int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    int fd = open("/dev/dom0", O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "badapple: cannot open /dev/dom0: %s\n", strerror(errno));
        return 1;
    }

    player_t p;
    memset(&p, 0, sizeof(p));
    p.playing = true;
    p.muted = false;
    p.show_scope = true;
    p.pixelated = true;
    p.pal_idx = 1; /* catmod pink-on-void default! */
    p.win_w = 500;
    p.win_h = 446;

    char vid_path[160] = {0};
    char aud_path[160] = {0};
    if (!ensure_asset(fd, VIDEO_PATH, "badapple.bin", vid_path, sizeof(vid_path)) ||
        !video_open(&p.vid, vid_path)) {
        fprintf(stderr, "badapple: failed to load badapple.bin\n");
        close(fd);
        return 1;
    }
    if (ensure_asset(fd, AUDIO_PATH, "badapple.adpcm", aud_path, sizeof(aud_path))) {
        p.has_audio = adpcm_open(&p.aud, aud_path);
    }

    printf("badapple: %ux%u@%u + %s -> /dev/dom0 (ctrl-c to quit)\n",
           p.vid.width, p.vid.height, p.vid.fps,
           p.has_audio ? "22050hz adpcm" : "silent");
    fflush(stdout);

    p.anchor_ms = now_ms();
    p.anchor_frame = 0;
    p.fps_t0 = p.anchor_ms;
    p.live_fps = (double)p.vid.fps;

    render_chrome(fd, &p, true);
    pump_audio(fd, &p);
    draw_current_frame(fd, &p);

    char rxbuf[4096];
    size_t rxlen = 0;
    uint32_t last_drawn = 0;
    uint32_t last_chrome_frame = 0;

    while (!g_stop) {
        int timeout_ms = -1;
        if (p.playing) {
            uint64_t now = now_ms();
            uint32_t next_f = p.cur_frame + 1;
            uint64_t next_ms = p.anchor_ms + ((uint64_t)(next_f - p.anchor_frame) * 1000ULL) / p.vid.fps;
            if (next_ms <= now) timeout_ms = 0;
            else {
                uint64_t diff = next_ms - now;
                timeout_ms = diff > 200 ? 200 : (int)diff;
            }
        }

        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        int pr = poll(&pfd, 1, timeout_ms);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }

        if (pr > 0 && (pfd.revents & POLLIN)) {
            ssize_t r = read(fd, rxbuf + rxlen, sizeof(rxbuf) - 1 - rxlen);
            if (r > 0) {
                rxlen += (size_t)r;
                rxbuf[rxlen] = '\0';
                char *start = rxbuf;
                char *nl;
                while ((nl = strchr(start, '\n')) != NULL) {
                    *nl = '\0';
                    if (nl > start) handle_event(fd, &p, start);
                    start = nl + 1;
                }
                size_t rem = (size_t)((rxbuf + rxlen) - start);
                if (rem > 0 && start != rxbuf) memmove(rxbuf, start, rem);
                rxlen = rem;
            } else if (r == 0) {
                break;
            }
        }

        if (g_stop) break;

        if (p.playing) {
            uint64_t now = now_ms();
            uint64_t elapsed = now >= p.anchor_ms ? (now - p.anchor_ms) : 0;
            uint32_t target_f = p.anchor_frame + (uint32_t)((elapsed * p.vid.fps) / 1000ULL);
            if (target_f >= p.vid.num_frames) {
                /* Loop cleanly! */
                p.cur_frame = 0;
                p.anchor_frame = 0;
                p.anchor_ms = now;
                p.audio_next_blk = 0;
                last_drawn = UINT32_MAX;
                last_chrome_frame = 0;
                send_audio_ctrl(fd, 0);
                target_f = 0;
            }

            if (target_f != last_drawn) {
                p.cur_frame = target_f;
                pump_audio(fd, &p);
                draw_current_frame(fd, &p);
                last_drawn = target_f;
                p.fps_frames++;

                if (now - p.fps_t0 >= 500) {
                    p.live_fps = (double)p.fps_frames * 1000.0 / (double)(now - p.fps_t0);
                    p.fps_t0 = now;
                    p.fps_frames = 0;
                }

                if (target_f >= last_chrome_frame + 8 || target_f < last_chrome_frame) {
                    render_chrome(fd, &p, false);
                    last_chrome_frame = target_f;
                }
            }
        }
    }

    send_audio_ctrl(fd, 0);
    close(fd);
    return 0;
}
