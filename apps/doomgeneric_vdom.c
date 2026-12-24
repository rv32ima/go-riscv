/*
 * doomgeneric_vdom.c - DOOM over /dev/dom0 (virtio-dom) for RV64GC Linux
 *
 * Uses doomgeneric's CMAP256 320x200 native indexed framebuffer so zero guest
 * CPU time is spent expanding to RGBA8888:
 *   - Palette updates send a 791-byte SET_PALETTE (0x13) binary packet
 *   - Video frames send a 64,029-byte BLIT_INDEX8 (0x14) binary packet (<64 KiB)
 *   - Real DOOM digital SFX (WAD DS* lumps, 11025Hz stereo panned) mixed in C
 *     and streamed via AUDIO_PCM ("VDB\x01" kind=2) over /dev/dom0
 *   - Keyboard (WASD + Arrows + Ctrl/F fire + Space/E use + Shift run + 1-7)
 *     and live window resize handled via poll(/dev/dom0) with 0% idle spin
 */

#define _GNU_SOURCE
#include "doomgeneric.h"
#include "doomkeys.h"
#include "i_sound.h"
#include "i_video.h"
#include "m_argv.h"
#include "w_wad.h"
#include "z_zone.h"

#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define DOOM_CANVAS_ID "doom-screen"
#define DOOM_WAD_PATH  "/usr/share/doom/doom1.wad"

#define VDB_KIND_CANVAS     1
#define VDB_KIND_AUDIO_PCM  2
#define VDB_KIND_AUDIO_CTRL 3

#define CV_OP_SET_PALETTE 0x13
#define CV_OP_BLIT_INDEX8 0x14

#define KEYQUEUE_SIZE 64
#define SFX_CHANNELS  8
#define SFX_RATE      11025

static volatile sig_atomic_t g_quit = 0;
static int g_vdom_fd = -1;
static uint64_t g_start_ms = 0;
static uint64_t g_last_fps_ms = 0;
static uint32_t g_fps_frames = 0;
static double g_live_fps = 35.0;
static int g_win_w = 640;
static int g_win_h = 468;
static bool g_muted = false;
static bool g_pixelated = true;
static bool g_palette_sent = false;
static char g_title[128] = "doom";

static unsigned short g_keyq[KEYQUEUE_SIZE];
static unsigned int g_keyq_w = 0;
static unsigned int g_keyq_r = 0;

static char g_rxbuf[4096];
static size_t g_rxlen = 0;

static uint8_t g_frame_pkt[65536];
static uint8_t g_pal_pkt[1024];
static char g_json[8192];

static void on_signal(int sig) {
    (void)sig;
    g_quit = 1;
}

static uint64_t mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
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

static uint16_t rd16(const uint8_t *p) {
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void write_all(int fd, const void *buf, size_t len) {
    if (fd < 0) return;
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

static void send_audio_ctrl(uint8_t cmd) {
    uint8_t buf[9] = { 'V', 'D', 'B', 1, VDB_KIND_AUDIO_CTRL, 0, 0, 0, cmd };
    write_all(g_vdom_fd, buf, sizeof(buf));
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

/* ==================== Keyboard Mapping ==================== */

static void push_key(int pressed, unsigned char dkey) {
    if (dkey == 0) return;
    unsigned int next = (g_keyq_w + 1) % KEYQUEUE_SIZE;
    if (next == g_keyq_r) return;
    g_keyq[g_keyq_w] = (unsigned short)((pressed ? 0x100 : 0) | dkey);
    g_keyq_w = next;
}

static unsigned char js_key_to_doom(const char *k) {
    if (!k || !k[0]) return 0;
    if (strcmp(k, "ArrowUp") == 0) return KEY_UPARROW;
    if (strcmp(k, "ArrowDown") == 0) return KEY_DOWNARROW;
    if (strcmp(k, "ArrowLeft") == 0) return KEY_LEFTARROW;
    if (strcmp(k, "ArrowRight") == 0) return KEY_RIGHTARROW;
    if (strcmp(k, "Enter") == 0) return KEY_ENTER;
    if (strcmp(k, "Escape") == 0) return KEY_ESCAPE;
    if (strcmp(k, "Tab") == 0) return KEY_TAB;
    if (strcmp(k, "Backspace") == 0) return KEY_BACKSPACE;
    if (strcmp(k, "Control") == 0) return KEY_FIRE;
    if (strcmp(k, "Shift") == 0) return KEY_RSHIFT;
    if (strcmp(k, "Alt") == 0) return KEY_LALT;
    if (strcmp(k, " ") == 0) return KEY_USE;
    if (strcmp(k, "F1") == 0) return KEY_F1;
    if (strcmp(k, "F2") == 0) return KEY_F2;
    if (strcmp(k, "F3") == 0) return KEY_F3;
    if (strcmp(k, "F4") == 0) return KEY_F4;
    if (strcmp(k, "F5") == 0) return KEY_F5;
    if (strcmp(k, "F6") == 0) return KEY_F6;
    if (strcmp(k, "F7") == 0) return KEY_F7;
    if (strcmp(k, "F8") == 0) return KEY_F8;
    if (strcmp(k, "F9") == 0) return KEY_F9;
    if (strcmp(k, "F10") == 0) return KEY_F10;
    if (strcmp(k, "F11") == 0) return KEY_F11;
    if (strcmp(k, "F12") == 0) return KEY_F12;
    if (k[1] == '\0') {
        unsigned char c = (unsigned char)tolower((unsigned char)k[0]);
        switch (c) {
            case 'w': return KEY_UPARROW;
            case 's': return KEY_DOWNARROW;
            case 'a': return KEY_STRAFE_L;
            case 'd': return KEY_STRAFE_R;
            case 'q': return KEY_LEFTARROW;
            case 'e': return KEY_USE;
            case 'f':
            case 'j':
            case 'z': return KEY_FIRE;
            case ',': return KEY_STRAFE_L;
            case '.': return KEY_STRAFE_R;
            case '=':
            case '+': return KEY_EQUALS;
            case '-': return KEY_MINUS;
            default:
                if (c >= 32 && c < 127) return c;
                return 0;
        }
    }
    return 0;
}

/* ==================== VDOM Window Chrome ==================== */

static void render_chrome(bool include_geom) {
    static const char *CSS =
        ".dm-root{display:flex;flex-direction:column;height:100%;min-height:0;background:#080507;color:#e8dce0;font-size:0.7rem;user-select:none;outline:none;overflow:hidden}"
        ".dm-stage{flex:1;min-height:0;display:flex;align-items:center;justify-content:center;background:#000;overflow:hidden;outline:none;cursor:crosshair}"
        ".dm-stage:focus{box-shadow:inset 0 0 0 1px rgba(255,59,92,0.55)}"
        ".dm-cv{width:100%;height:100%;object-fit:contain;display:block}"
        ".dm-bar{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:5px;padding:5px 8px;background:#14090d;border-top:1px solid #3a1622;flex-shrink:0}"
        ".dm-btns{display:flex;flex-wrap:wrap;gap:4px;align-items:center}"
        ".dm-btn{background:#210e15;border:1px solid #4d1e2e;color:#f0dce2;padding:2px 7px;font-family:inherit;font-size:0.67rem;cursor:pointer}"
        ".dm-btn:hover{border-color:#ff3b5c;color:#fff}"
        ".dm-btn-on{border-color:#ff3b5c;color:#ff8fa3;background:#32111d}"
        ".dm-keys{font-size:0.63rem;color:#9c858e;white-space:nowrap;font-variant-numeric:tabular-nums}"
        ".dm-keys b{color:#f5d0da;font-weight:600}";

    int n = 0;
    n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
        "{\"op\":\"mount\",\"id\":\"doom\",\"flush\":true,\"resizable\":true,"
        "\"minWidth\":340,\"minHeight\":260,"
        "\"title\":\"%s\"", g_title);
    if (include_geom) {
        n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
            ",\"width\":%d,\"height\":%d", g_win_w, g_win_h);
    }
    n += snprintf(g_json + n, sizeof(g_json) - (size_t)n,
        ",\"borderColor\":\"#ff3b5c\",\"background\":\"#080507\",\"headerBg\":\"#3b0c18\",\"headerBorder\":\"#ff3b5c\",\"headerColor\":\"#ffe4ea\","
        "\"css\":\"%s\",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"dm-root\"},\"c\":["
        "{\"t\":\"div\",\"k\":\"dm-stage\",\"p\":{\"className\":\"dm-stage\",\"tabIndex\":0,\"autoFocus\":true,"
        "\"onKeyDown\":{\"id\":\"dm:kd\",\"preventDefault\":true,\"ignoreRepeat\":true},"
        "\"onKeyUp\":{\"id\":\"dm:ku\",\"preventDefault\":true},"
        "\"onPointerDown\":\"dm:fire_dn\",\"onPointerUp\":\"dm:fire_up\"},\"c\":["
        "{\"t\":\"canvas\",\"k\":\"dm-cv\",\"p\":{\"data-canvas-id\":\"%s\",\"width\":%d,\"height\":%d,\"className\":\"dm-cv\",\"style\":{\"imageRendering\":\"%s\"}}}"
        "]},"
        "{\"t\":\"div\",\"p\":{\"className\":\"dm-bar\"},\"c\":["
        "{\"t\":\"div\",\"p\":{\"className\":\"dm-btns\"},\"c\":["
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"dm-btn%s\",\"onClick\":\"dm:mute\"},\"c\":[\"%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"dm-btn\",\"onClick\":\"dm:pixel\"},\"c\":[\"%s\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"dm-btn\",\"onClick\":\"dm:esc\"},\"c\":[\"menu\"]},"
        "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"dm-btn\",\"onClick\":\"dm:use\"},\"c\":[\"use\"]}"
        "]},"
        "{\"t\":\"div\",\"p\":{\"className\":\"dm-keys\"},\"c\":["
        "{\"t\":\"b\",\"c\":[\"%.1ffps\"]},\" · %dx%d · WASD/arrows · click/Ctrl fire · Space/E use\""
        "]}"
        "]}]}}\n",
        CSS,
        DOOM_CANVAS_ID, DOOMGENERIC_RESX, DOOMGENERIC_RESY,
        g_pixelated ? "pixelated" : "auto",
        g_muted ? "" : " dm-btn-on", g_muted ? "sfx:off" : "sfx:on",
        g_pixelated ? "pixel" : "smooth",
        g_live_fps, g_win_w, g_win_h);

    if (n > 0 && (size_t)n < sizeof(g_json)) {
        write_all(g_vdom_fd, g_json, (size_t)n);
    }
}

/* ==================== Event Polling ==================== */

static void handle_event_line(const char *line) {
    char ev[32] = {0}, id[64] = {0}, key[32] = {0};
    json_get_str(line, "event", ev, sizeof(ev));
    json_get_str(line, "id", id, sizeof(id));

    if (strcmp(ev, "close") == 0) {
        g_quit = 1;
        return;
    }
    if (strcmp(ev, "resize") == 0) {
        int w = 0, h = 0;
        if (json_get_int(line, "width", &w) && w > 100) g_win_w = w;
        if (json_get_int(line, "height", &h) && h > 100) g_win_h = h;
        render_chrome(false);
        return;
    }
    if (strcmp(ev, "keydown") == 0 || strcmp(ev, "keyup") == 0) {
        int pressed = (ev[3] == 'd');
        if (json_get_str(line, "key", key, sizeof(key))) {
            unsigned char dk = js_key_to_doom(key);
            if (dk) push_key(pressed, dk);
        }
        return;
    }
    if (strcmp(ev, "pointerdown") == 0 && strcmp(id, "dm:fire_dn") == 0) {
        push_key(1, KEY_FIRE);
        return;
    }
    if (strcmp(ev, "pointerup") == 0 && strcmp(id, "dm:fire_up") == 0) {
        push_key(0, KEY_FIRE);
        return;
    }
    if (strcmp(ev, "click") == 0) {
        if (strcmp(id, "dm:mute") == 0) {
            g_muted = !g_muted;
            if (g_muted) send_audio_ctrl(0);
            render_chrome(false);
        } else if (strcmp(id, "dm:pixel") == 0) {
            g_pixelated = !g_pixelated;
            render_chrome(false);
        } else if (strcmp(id, "dm:esc") == 0) {
            push_key(1, KEY_ESCAPE);
            push_key(0, KEY_ESCAPE);
        } else if (strcmp(id, "dm:use") == 0) {
            push_key(1, KEY_USE);
            push_key(0, KEY_USE);
        }
    }
}

static void poll_vdom(int timeout_ms) {
    if (g_vdom_fd < 0) return;
    struct pollfd pfd = { .fd = g_vdom_fd, .events = POLLIN, .revents = 0 };
    int pr = poll(&pfd, 1, timeout_ms);
    if (pr <= 0 || !(pfd.revents & POLLIN)) return;

    ssize_t r = read(g_vdom_fd, g_rxbuf + g_rxlen, sizeof(g_rxbuf) - 1 - g_rxlen);
    if (r <= 0) {
        if (r == 0) g_quit = 1;
        return;
    }
    g_rxlen += (size_t)r;
    g_rxbuf[g_rxlen] = '\0';
    char *start = g_rxbuf;
    char *nl;
    while ((nl = strchr(start, '\n')) != NULL) {
        *nl = '\0';
        if (nl > start) handle_event_line(start);
        start = nl + 1;
    }
    size_t rem = (size_t)((g_rxbuf + g_rxlen) - start);
    if (rem > 0 && start != g_rxbuf) memmove(g_rxbuf, start, rem);
    g_rxlen = rem;
}

/* ==================== Real DOOM Stereo Digital SFX Mixer ==================== */

#ifdef FEATURE_SOUND
int use_libsamplerate = 0;
float libsamplerate_scale = 0.65f;

typedef struct {
    bool active;
    const uint8_t *samples;
    uint32_t len;
    uint32_t pos_fp;
    uint32_t step_fp;
    int left_vol;
    int right_vol;
} sfx_chan_t;

static sfx_chan_t g_sfx[SFX_CHANNELS];
static bool g_sfx_use_prefix = true;
static uint64_t g_sfx_last_ms = 0;
static uint32_t g_sfx_seq = 0;
static uint8_t g_sfx_pkt[16 + 1024 * 4];

static void sfx_calc_vol(sfx_chan_t *c, int vol, int sep) {
    if (vol < 0) vol = 0;
    if (vol > 127) vol = 127;
    if (sep < 0) sep = 0;
    if (sep > 255) sep = 255;
    c->left_vol  = (vol * (255 - sep)) >> 7;
    c->right_vol = (vol * sep) >> 7;
}

static boolean vdom_sfx_init(boolean use_sfx_prefix) {
    memset(g_sfx, 0, sizeof(g_sfx));
    g_sfx_use_prefix = use_sfx_prefix;
    g_sfx_last_ms = mono_ms();
    return true;
}

static void vdom_sfx_shutdown(void) {
    memset(g_sfx, 0, sizeof(g_sfx));
    send_audio_ctrl(0);
}

static int vdom_sfx_lumpnum(sfxinfo_t *sfx) {
    char name[16];
    if (g_sfx_use_prefix) snprintf(name, sizeof(name), "ds%s", sfx->name);
    else snprintf(name, sizeof(name), "%s", sfx->name);
    return W_CheckNumForName(name);
}

static void vdom_sfx_update_params(int channel, int vol, int sep) {
    if (channel < 0 || channel >= SFX_CHANNELS) return;
    sfx_calc_vol(&g_sfx[channel], vol, sep);
}

static int vdom_sfx_start(sfxinfo_t *sfx, int channel, int vol, int sep) {
    if (channel < 0 || channel >= SFX_CHANNELS) return -1;
    if (sfx->lumpnum < 0) return -1;
    int lump_len = W_LumpLength(sfx->lumpnum);
    if (lump_len <= 8) return -1;
    const uint8_t *data = (const uint8_t *)W_CacheLumpNum(sfx->lumpnum, PU_STATIC);
    if (!data) return -1;
    uint16_t fmt = rd16(data);
    uint16_t rate = rd16(data + 2);
    uint32_t count = rd32(data + 4);
    if (fmt != 3 || rate < 4000 || rate > 48000) return -1;
    if (count > (uint32_t)(lump_len - 8)) count = (uint32_t)(lump_len - 8);
    /* DMX header has 16 pad bytes before and after the sound data */
    const uint8_t *samples = data + 8;
    if (count > 32) {
        samples += 16;
        count -= 32;
    }

    sfx_chan_t *c = &g_sfx[channel];
    c->samples = samples;
    c->len = count;
    c->pos_fp = 0;
    c->step_fp = ((uint32_t)rate << 16) / SFX_RATE;
    sfx_calc_vol(c, vol, sep);
    c->active = (count > 0);
    return channel;
}

static void vdom_sfx_stop(int channel) {
    if (channel < 0 || channel >= SFX_CHANNELS) return;
    g_sfx[channel].active = false;
}

static boolean vdom_sfx_is_playing(int channel) {
    if (channel < 0 || channel >= SFX_CHANNELS) return false;
    return g_sfx[channel].active ? true : false;
}

static void vdom_sfx_cache(sfxinfo_t *sounds, int num_sounds) {
    (void)sounds;
    (void)num_sounds;
}

static void vdom_sfx_mix_pump(void) {
    uint64_t now = mono_ms();
    if (g_sfx_last_ms == 0) g_sfx_last_ms = now;
    uint64_t dt = now - g_sfx_last_ms;
    if (dt < 20) return;
    if (dt > 80) dt = 80;
    g_sfx_last_ms = now;

    bool any = false;
    for (int i = 0; i < SFX_CHANNELS; i++) {
        if (g_sfx[i].active) { any = true; break; }
    }
    if (!any) return;

    uint32_t frames = (uint32_t)((dt * SFX_RATE) / 1000ULL);
    if (frames < 128) frames = 128;
    if (frames > 1024) frames = 1024;

    int16_t *pcm = (int16_t *)(g_sfx_pkt + 16);
    for (uint32_t f = 0; f < frames; f++) {
        int32_t l = 0, r = 0;
        for (int c = 0; c < SFX_CHANNELS; c++) {
            sfx_chan_t *ch = &g_sfx[c];
            if (!ch->active) continue;
            uint32_t idx = ch->pos_fp >> 16;
            if (idx >= ch->len) {
                ch->active = false;
                continue;
            }
            int32_t s = ((int32_t)ch->samples[idx] - 128) << 6;
            l += (s * ch->left_vol) >> 7;
            r += (s * ch->right_vol) >> 7;
            ch->pos_fp += ch->step_fp;
        }
        if (l > 32767) l = 32767; else if (l < -32768) l = -32768;
        if (r > 32767) r = 32767; else if (r < -32768) r = -32768;
        pcm[f * 2]     = (int16_t)l;
        pcm[f * 2 + 1] = (int16_t)r;
    }

    if (g_muted) return;
    g_sfx_pkt[0] = 'V'; g_sfx_pkt[1] = 'D'; g_sfx_pkt[2] = 'B'; g_sfx_pkt[3] = 1;
    g_sfx_pkt[4] = VDB_KIND_AUDIO_PCM;
    g_sfx_pkt[5] = 0;
    wr16(g_sfx_pkt + 6, 0);
    wr16(g_sfx_pkt + 8, SFX_RATE);
    g_sfx_pkt[10] = 2; /* stereo! */
    g_sfx_pkt[11] = 0; /* s16le */
    wr32(g_sfx_pkt + 12, g_sfx_seq++);
    write_all(g_vdom_fd, g_sfx_pkt, 16 + (size_t)frames * 4);
}

static void vdom_sfx_update(void) {
    vdom_sfx_mix_pump();
}

static snddevice_t g_sfx_devices[] = { SNDDEVICE_SB };
sound_module_t DG_sound_module = {
    g_sfx_devices, 1,
    vdom_sfx_init,
    vdom_sfx_shutdown,
    vdom_sfx_lumpnum,
    vdom_sfx_update,
    vdom_sfx_update_params,
    vdom_sfx_start,
    vdom_sfx_stop,
    vdom_sfx_is_playing,
    vdom_sfx_cache,
};

/* Music stub (no OPL/MIDI synth needed) */
static boolean mus_init(void) { return false; }
static void mus_noop(void) {}
static void mus_setvol(int v) { (void)v; }
static void *mus_reg(void *d, int l) { (void)d; (void)l; return NULL; }
static void mus_unreg(void *h) { (void)h; }
static void mus_play(void *h, boolean loop) { (void)h; (void)loop; }
static boolean mus_playing(void) { return false; }

static snddevice_t g_mus_devices[] = { SNDDEVICE_NONE };
music_module_t DG_music_module = {
    g_mus_devices, 1,
    mus_init, mus_noop, mus_setvol, mus_noop, mus_noop,
    mus_reg, mus_unreg, mus_play, mus_noop, mus_playing, mus_noop,
};
#endif

/* ==================== doomgeneric Platform Callbacks ==================== */

void DG_Init(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    g_start_ms = mono_ms();
    g_last_fps_ms = g_start_ms;

    if (g_vdom_fd < 0) {
        g_vdom_fd = open("/dev/dom0", O_RDWR);
        if (g_vdom_fd < 0) {
            fprintf(stderr, "doom: cannot open /dev/dom0: %s\n", strerror(errno));
            exit(1);
        }
    }

    printf("doom: 320x200 cmap256 + 11khz sfx -> /dev/dom0 (wasd/arrows, click/ctrl fire, space/e use)\n");
    fflush(stdout);

    render_chrome(true);
}

static void send_palette_if_needed(void) {
#ifdef CMAP256
    if (!palette_changed && g_palette_sent) return;
    palette_changed = false;
    g_palette_sent = true;

    size_t pos = 0;
    const size_t id_len = strlen(DOOM_CANVAS_ID);
    g_pal_pkt[pos++] = 'V'; g_pal_pkt[pos++] = 'D'; g_pal_pkt[pos++] = 'B'; g_pal_pkt[pos++] = 1;
    g_pal_pkt[pos++] = VDB_KIND_CANVAS;
    g_pal_pkt[pos++] = 0;
    wr16(g_pal_pkt + pos, 0); pos += 2;
    g_pal_pkt[pos++] = (uint8_t)id_len;
    memcpy(g_pal_pkt + pos, DOOM_CANVAS_ID, id_len); pos += id_len;

    g_pal_pkt[pos++] = CV_OP_SET_PALETTE;
    wr16(g_pal_pkt + pos, 256); pos += 2;
    for (int i = 0; i < 256; i++) {
        g_pal_pkt[pos++] = (uint8_t)colors[i].r;
        g_pal_pkt[pos++] = (uint8_t)colors[i].g;
        g_pal_pkt[pos++] = (uint8_t)colors[i].b;
    }
    write_all(g_vdom_fd, g_pal_pkt, pos);
#endif
}

void DG_DrawFrame(void) {
    poll_vdom(0);
    if (g_quit) {
        send_audio_ctrl(0);
        close(g_vdom_fd);
        g_vdom_fd = -1;
        exit(0);
    }

    send_palette_if_needed();

    size_t pos = 0;
    const size_t id_len = strlen(DOOM_CANVAS_ID);
    const size_t px_bytes = (size_t)DOOMGENERIC_RESX * (size_t)DOOMGENERIC_RESY;

    g_frame_pkt[pos++] = 'V'; g_frame_pkt[pos++] = 'D'; g_frame_pkt[pos++] = 'B'; g_frame_pkt[pos++] = 1;
    g_frame_pkt[pos++] = VDB_KIND_CANVAS;
    g_frame_pkt[pos++] = 0;
    wr16(g_frame_pkt + pos, 0); pos += 2;
    g_frame_pkt[pos++] = (uint8_t)id_len;
    memcpy(g_frame_pkt + pos, DOOM_CANVAS_ID, id_len); pos += id_len;

    g_frame_pkt[pos++] = CV_OP_BLIT_INDEX8;
    wr16(g_frame_pkt + pos, 0); pos += 2;
    wr16(g_frame_pkt + pos, 0); pos += 2;
    wr16(g_frame_pkt + pos, DOOMGENERIC_RESX); pos += 2;
    wr16(g_frame_pkt + pos, DOOMGENERIC_RESY); pos += 2;
    memcpy(g_frame_pkt + pos, DG_ScreenBuffer, px_bytes);
    pos += px_bytes;

    write_all(g_vdom_fd, g_frame_pkt, pos);

#ifdef FEATURE_SOUND
    vdom_sfx_mix_pump();
#endif

    g_fps_frames++;
    uint64_t now = mono_ms();
    if (now - g_last_fps_ms >= 750) {
        g_live_fps = (double)g_fps_frames * 1000.0 / (double)(now - g_last_fps_ms);
        g_last_fps_ms = now;
        g_fps_frames = 0;
        render_chrome(false);
    }
}

void DG_SleepMs(uint32_t ms) {
    if (ms == 0) {
        poll_vdom(0);
        return;
    }
    poll_vdom((int)(ms > 50 ? 50 : ms));
}

uint32_t DG_GetTicksMs(void) {
    return (uint32_t)(mono_ms() - g_start_ms);
}

int DG_GetKey(int *pressed, unsigned char *doomKey) {
    poll_vdom(0);
    if (g_keyq_r == g_keyq_w) return 0;
    unsigned short kd = g_keyq[g_keyq_r];
    g_keyq_r = (g_keyq_r + 1) % KEYQUEUE_SIZE;
    *pressed = (kd >> 8) & 1;
    *doomKey = (unsigned char)(kd & 0xff);
    return 1;
}

void DG_SetWindowTitle(const char *title) {
    if (!title || !title[0]) return;
    snprintf(g_title, sizeof(g_title), "%s // /dev/dom0", title);
    if (g_vdom_fd >= 0) render_chrome(false);
}

static bool ensure_wad_asset(char *resolved, size_t cap) {
    if (access(DOOM_WAD_PATH, R_OK) == 0) {
        snprintf(resolved, cap, "%s", DOOM_WAD_PATH);
        return true;
    }
    const char *dom_wad = "/dom/assets/doom1.wad";
    if (access(dom_wad, R_OK) == 0) {
        snprintf(resolved, cap, "%s", dom_wad);
        return true;
    }
    if (g_vdom_fd < 0) {
        g_vdom_fd = open("/dev/dom0", O_RDWR);
        if (g_vdom_fd < 0) return false;
    }
    printf("doom: fetching doom1.wad...\n");
    fflush(stdout);
    const char *req = "{\"op\":\"fetch_asset\",\"name\":\"doom1.wad\"}\n";
    write_all(g_vdom_fd, req, strlen(req));

    char buf[2048];
    size_t blen = 0;
    uint64_t deadline = mono_ms() + 60000ULL;
    while (!g_quit && mono_ms() < deadline) {
        struct pollfd pfd = { .fd = g_vdom_fd, .events = POLLIN, .revents = 0 };
        int pr = poll(&pfd, 1, 200);
        if (pr <= 0 || !(pfd.revents & POLLIN)) continue;
        ssize_t r = read(g_vdom_fd, buf + blen, sizeof(buf) - 1 - blen);
        if (r <= 0) break;
        blen += (size_t)r;
        buf[blen] = '\0';
        char *start = buf, *nl;
        while ((nl = strchr(start, '\n')) != NULL) {
            *nl = '\0';
            char ev[32] = {0}, nm[64] = {0};
            if (json_get_str(start, "event", ev, sizeof(ev)) && strcmp(ev, "asset") == 0 &&
                json_get_str(start, "name", nm, sizeof(nm)) && strcmp(nm, "doom1.wad") == 0) {
                if (strstr(start, "\"ok\":true") != NULL) {
                    snprintf(resolved, cap, "%s", dom_wad);
                    return access(dom_wad, R_OK) == 0;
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

int main(int argc, char **argv) {
    /* Default to local or lazy-fetched shareware doom1.wad if -iwad wasn't explicitly passed */
    bool has_iwad = false;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "-iwad") == 0) has_iwad = true;
    }
    char *new_argv[64];
    char wad_path[128] = {0};
    int new_argc = 0;
    for (int i = 0; i < argc && new_argc < 60; i++) {
        new_argv[new_argc++] = argv[i];
    }
    if (!has_iwad && ensure_wad_asset(wad_path, sizeof(wad_path))) {
        new_argv[new_argc++] = "-iwad";
        new_argv[new_argc++] = wad_path;
    }
    new_argv[new_argc] = NULL;

    doomgeneric_Create(new_argc, new_argv);

    while (!g_quit) {
        doomgeneric_Tick();
    }

    if (g_vdom_fd >= 0) {
        send_audio_ctrl(0);
        close(g_vdom_fd);
    }
    return 0;
}
