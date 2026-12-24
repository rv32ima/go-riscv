/*
 * wannacry - Full RV64GC Linux /dev/dom0 (virtio-dom) Preact VDOM takeover demo
 *
 * Drives all five authentic retro windows (Wana Decrypt0r 2.0, KiwiIRC, CUPS
 * print spooler, Sublime Text UNREGISTERED, and virtio-dom monitor), custom
 * WebGL2 glitch shader, desktop theme/clock/shimeji state, and WebAudio SFX
 * purely from Linux userspace over /dev/dom0 using poll() (0% idle CPU, <1ms
 * click latency). SIGINT/SIGTERM, killswitch, or closing the main window
 * cleanly restores the desktop and exits so virtio_dom auto-unmounts every
 * window on fd close.
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define PID_FILE "/tmp/wannacry.pid"
#define JBUF_CAP 65536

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

static void fmt_hhmmss(char *out, size_t cap) {
    time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    snprintf(out, cap, "%02d:%02d:%02d", tm.tm_hour, tm.tm_min, tm.tm_sec);
}

static void fmt_countdown(int sec, char *out, size_t cap) {
    if (sec < 0) sec = 0;
    int d = sec / 86400;
    int h = (sec % 86400) / 3600;
    int m = (sec % 3600) / 60;
    int s = sec % 60;
    snprintf(out, cap, "%02d:%02d:%02d:%02d", d, h, m, s);
}

/* ==================== Safe JSON String Builder ==================== */

typedef struct {
    char *buf;
    size_t len;
    size_t cap;
} jbuf_t;

static void jb_init(jbuf_t *j, char *backing, size_t cap) {
    j->buf = backing;
    j->len = 0;
    j->cap = cap;
    if (cap > 0) j->buf[0] = '\0';
}

static void jb_raw(jbuf_t *j, const char *s) {
    size_t n = strlen(s);
    if (j->len + n >= j->cap) {
        if (j->len + 1 >= j->cap) return;
        n = j->cap - j->len - 1;
    }
    memcpy(j->buf + j->len, s, n);
    j->len += n;
    j->buf[j->len] = '\0';
}

static void jb_printf(jbuf_t *j, const char *fmt, ...) {
    if (j->len + 1 >= j->cap) return;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(j->buf + j->len, j->cap - j->len, fmt, ap);
    va_end(ap);
    if (w > 0) {
        size_t add = (size_t)w;
        if (j->len + add >= j->cap) j->len = j->cap - 1;
        else j->len += add;
    }
}

static void jb_str(jbuf_t *j, const char *s) {
    jb_raw(j, "\"");
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"') jb_raw(j, "\\\"");
        else if (c == '\\') jb_raw(j, "\\\\");
        else if (c == '\n') jb_raw(j, "\\n");
        else if (c == '\r') jb_raw(j, "\\r");
        else if (c == '\t') jb_raw(j, "\\t");
        else if (c < 0x20) jb_printf(j, "\\u%04x", c);
        else if (j->len + 2 < j->cap) {
            j->buf[j->len++] = (char)c;
            j->buf[j->len] = '\0';
        }
    }
    jb_raw(j, "\"");
}

static uint64_t g_tx_pkts = 0;
static uint64_t g_rx_pkts = 0;

static void send_json(int fd, const char *json, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = write(fd, json + off, len - off);
        if (n < 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN) { usleep(500); continue; }
            return;
        }
        off += (size_t)n;
    }
    g_tx_pkts++;
}

static void send_jb(int fd, jbuf_t *j) {
    jb_raw(j, "\n");
    send_json(fd, j->buf, j->len);
}

static void send_str(int fd, const char *s) {
    send_json(fd, s, strlen(s));
}

/* ==================== Tiny JSON Field Extractor ==================== */

static bool json_get_str(const char *json, const char *key, char *out, size_t cap) {
    char needle[64];
    snprintf(needle, sizeof(needle), "\"%s\":\"", key);
    const char *p = strstr(json, needle);
    if (!p) return false;
    p += strlen(needle);
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < cap) {
        if (*p == '\\' && p[1]) {
            p++;
            if (*p == 'n') out[i++] = '\n';
            else if (*p == 't') out[i++] = '\t';
            else out[i++] = *p;
            p++;
        } else {
            out[i++] = *p++;
        }
    }
    out[i] = '\0';
    return true;
}

static bool json_get_int(const char *json, const char *key, int *out) {
    char needle[64];
    snprintf(needle, sizeof(needle), "\"%s\":", key);
    const char *p = strstr(json, needle);
    if (!p) return false;
    p += strlen(needle);
    while (*p == ' ') p++;
    if (!isdigit((unsigned char)*p) && *p != '-') return false;
    *out = atoi(p);
    return true;
}

static bool str_contains_ci(const char *hay, const char *needle) {
    size_t nlen = strlen(needle);
    if (nlen == 0) return true;
    for (; *hay; hay++) {
        size_t i = 0;
        while (i < nlen && hay[i] &&
               tolower((unsigned char)hay[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == nlen) return true;
    }
    return false;
}

/* ==================== Embedded GLSL Crimson Glitch Shader ==================== */

static const char WANNACRY_GLSL[] =
    "#version 300 es\n"
    "precision highp float;\n"
    "uniform vec2 u_res;\n"
    "uniform float u_time;\n"
    "uniform vec2 u_mouse;\n"
    "uniform float u_glitch;\n"
    "out vec4 fragColor;\n"
    "float hash(vec2 p) { return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453123); }\n"
    "float pattern(vec2 uv, float t) {\n"
    "  vec2 p = uv - 0.5;\n"
    "  p.x *= u_res.x / u_res.y;\n"
    "  float r = length(p);\n"
    "  float a = atan(p.y, p.x);\n"
    "  float tunnel = sin(10.0 / (r + 0.08) - t * 6.5 + sin(a * 6.0 - t * 2.0) * 1.4);\n"
    "  float gridX = smoothstep(0.92, 1.0, abs(sin(p.x * 26.0 + sin(p.y * 8.0 + t * 5.0))));\n"
    "  float gridY = smoothstep(0.92, 1.0, abs(sin(p.y * 26.0 - t * 4.0)));\n"
    "  return clamp(tunnel * 0.45 + 0.45 + (gridX + gridY) * 0.55, 0.0, 1.0);\n"
    "}\n"
    "void main() {\n"
    "  vec2 uv = gl_FragCoord.xy / u_res;\n"
    "  float t = u_time;\n"
    "  float row = floor(uv.y * 38.0 + floor(t * 11.0));\n"
    "  float jitter = step(0.74, hash(vec2(row, floor(t * 16.0))));\n"
    "  float shift = jitter * (hash(vec2(row, t)) - 0.5) * (0.14 + 0.12 * u_glitch);\n"
    "  uv.x += shift;\n"
    "  float ca = 0.012 + 0.014 * sin(t * 9.0) * sin(t * 3.7) + abs(shift) * 0.45;\n"
    "  float rCh = pattern(uv + vec2(ca, 0.0), t);\n"
    "  float gCh = pattern(uv, t);\n"
    "  float bCh = pattern(uv - vec2(ca, 0.0), t);\n"
    "  vec3 crimson = vec3(0.98, 0.08, 0.24);\n"
    "  vec3 hotpink = vec3(1.00, 0.22, 0.62);\n"
    "  vec3 cyber   = vec3(0.22, 0.92, 1.00);\n"
    "  vec3 col = vec3(0.06, 0.01, 0.025);\n"
    "  col += crimson * rCh * 0.58;\n"
    "  col += hotpink * gCh * 0.22;\n"
    "  col += cyber   * bCh * 0.24 * (0.4 + 0.6 * jitter);\n"
    "  vec2 c = uv - 0.5;\n"
    "  float edge = smoothstep(0.32, 0.72, length(c));\n"
    "  float stripe = step(0.5, fract((uv.x + uv.y) * 14.0 - t * 1.8));\n"
    "  col += crimson * edge * stripe * 0.22 * (0.5 + 0.5 * sin(t * 8.0));\n"
    "  float scan = sin(gl_FragCoord.y * 3.14159) * 0.5 + 0.5;\n"
    "  col *= 1.0 - 0.28 * scan;\n"
    "  col += (hash(gl_FragCoord.xy + fract(t) * 97.0) - 0.5) * 0.09;\n"
    "  fragColor = vec4(clamp(col, 0.0, 1.0), 1.0);\n"
    "}\n";

/* ==================== App State ==================== */

static const char *FAKE_FILES[] = {
    "/dom/shader/frag.glsl.WNCRY",
    "/dom/theme/accent.WNCRY",
    "/dom/windows/welcome.WNCRY",
    "/etc/nix/nix.conf.WNCRY",
    "/home/ellie/.config/nixpkgs/flake.lock.WNCRY",
    "/var/lib/tailscale/tailscaled.state.WNCRY",
    "/home/ellie/work/go-riscv/internal/riscv/cpu.go.WNCRY",
    "/home/ellie/.ssh/known_hosts.WNCRY",
    "/var/spool/cups/d00409-001.WNCRY",
    "/home/ellie/music/library.db.WNCRY",
    "/etc/dropbear/dropbear_ed25519_host_key.WNCRY",
    "/home/ellie/.local/share/fish/fish_history.WNCRY",
};
static const int NUM_FAKE_FILES = (int)(sizeof(FAKE_FILES) / sizeof(FAKE_FILES[0]));

#define IRC_MAX_LINES 32
#define IRC_NUM_CHANS 5

typedef struct {
    char time[12];
    char nick[24];
    char color[16];
    char text[220];
    bool sys;
} irc_line_t;

typedef struct {
    const char *name;
    const char *topic;
    const char *users[5][3]; /* { prefix, name, color } */
    int num_users;
    irc_line_t lines[IRC_MAX_LINES];
    int nlines;
    int unread;
} irc_chan_t;

typedef struct {
    int vp_w, vp_h;
    int cx, cy;

    /* Window mounted / closed flags */
    bool main_open;
    bool irc_mounted, irc_open;
    bool cups_mounted, cups_open;
    bool subl_mounted, subl_open;
    bool vdom_mounted, vdom_open;

    /* Wana Decrypt0r */
    int raise_left;
    int lose_left;
    int enc_count;
    int file_idx;
    char enc_log[5][140];
    int enc_log_n;

    /* KiwiIRC */
    irc_chan_t chans[IRC_NUM_CHANS];
    int active_chan;
    int scripted_idx;
    int irc_input_seq;

    /* CUPS */
    int cups_page;
    bool cups_paused;
    char cups_note[128];

    /* Sublime */
    bool subl_licensed;

    /* virtio-dom monitor */
    int trace_idx;
    char trace_lines[5][128];
    int trace_n;

    /* Modal notice */
    int notice_seq;
} app_t;

static void irc_push(irc_chan_t *ch, bool is_active, const char *nick, const char *color, const char *text, bool sys) {
    if (ch->nlines >= IRC_MAX_LINES) {
        memmove(&ch->lines[0], &ch->lines[1], sizeof(irc_line_t) * (IRC_MAX_LINES - 1));
        ch->nlines = IRC_MAX_LINES - 1;
    }
    irc_line_t *l = &ch->lines[ch->nlines++];
    fmt_hhmmss(l->time, sizeof(l->time));
    snprintf(l->nick, sizeof(l->nick), "%s", nick);
    snprintf(l->color, sizeof(l->color), "%s", color);
    snprintf(l->text, sizeof(l->text), "%s", text);
    l->sys = sys;
    if (!is_active) ch->unread++;
}

static const struct {
    const char *nick;
    const char *color;
    const char *text;
    bool sys;
} SCRIPTED_IRC[] = {
    { "*", "#8be9fd", "virtio_dom (~vdom@100.64.0.1) has joined #t4t-net", true },
    { "kittydigital", "#bd93f9", "uh why is cupsd spooling jobs from uid 0 on the local network", false },
    { "luna", "#5bcefa", "checking DNS on the beacon domain... NXDOMAIN", false },
    { "luna", "#5bcefa", "type \"killswitch\" here or run it in the vm and i will sinkhole it", false },
};
static const int NUM_SCRIPTED_IRC = (int)(sizeof(SCRIPTED_IRC) / sizeof(SCRIPTED_IRC[0]));

static const char *VDOM_TRACES[] = {
    "TX client=1 op=desktop.shader customFrag=1468B -> relinked",
    "TX client=1 op=mount id=wcry-main (Wana Decrypt0r 2.0)",
    "TX client=1 op=mount id=wcry-irc  (KiwiIRC 5 chans)",
    "TX client=1 op=mount id=wcry-cups (CUPS 2.4.11 spooler)",
    "TX client=1 op=mount id=wcry-subl (Sublime Text eval)",
    "RX client=1 irq=PLIC#2 -> poll() wakeup (0.0% idle CPU)",
    "VIRTIO_ID_DOM (0x444f) /dev/dom0 -> Preact VDOM active",
};
static const int NUM_VDOM_TRACES = (int)(sizeof(VDOM_TRACES) / sizeof(VDOM_TRACES[0]));

static void init_app(app_t *a, int vp_w, int vp_h) {
    memset(a, 0, sizeof(*a));
    a->vp_w = vp_w > 320 ? vp_w : 1440;
    a->vp_h = vp_h > 240 ? vp_h : 900;
    a->cx = (a->vp_w - 580) / 2;
    if (a->cx < 20) a->cx = 20;
    a->cy = (a->vp_h - 460) / 2;
    if (a->cy < 20) a->cy = 20;

    a->main_open = true;
    a->raise_left = 2 * 86400 + 23 * 3600 + 59 * 60 + 47;
    a->lose_left  = 6 * 86400 + 23 * 3600 + 59 * 60 + 47;
    a->enc_count = 1;
    a->file_idx = 1;
    snprintf(a->enc_log[0], sizeof(a->enc_log[0]), "[!] virtio_dom: /dev/dom0 attached (DeviceID 0x444f)");
    snprintf(a->enc_log[1], sizeof(a->enc_log[1]), "[!] browser Preact VDOM root reachable from guest PID %d", (int)getpid());
    snprintf(a->enc_log[2], sizeof(a->enc_log[2]), "[+] encrypted %s", FAKE_FILES[0]);
    a->enc_log_n = 3;

    /* Channels */
    a->chans[0].name = "#t4t-net";
    a->chans[0].topic = "t4t.net // AS215360 · please stop mounting host DOM rw into guest VMs";
    a->chans[0].users[0][0] = "@"; a->chans[0].users[0][1] = "ellie";        a->chans[0].users[0][2] = "#f5a9b8";
    a->chans[0].users[1][0] = "+"; a->chans[0].users[1][1] = "luna";         a->chans[0].users[1][2] = "#5bcefa";
    a->chans[0].users[2][0] = "+"; a->chans[0].users[2][1] = "kittydigital"; a->chans[0].users[2][2] = "#bd93f9";
    a->chans[0].users[3][0] = "";  a->chans[0].users[3][1] = "virtio_dom";   a->chans[0].users[3][2] = "#ff5555";
    a->chans[0].users[4][0] = "";  a->chans[0].users[4][1] = "psychoboost";  a->chans[0].users[4][2] = "#50fa7b";
    a->chans[0].num_users = 5;
    irc_push(&a->chans[0], true, "*", "#8be9fd", "Now talking on #t4t-net (irc.t4t.net:6697 TLS)", true);
    irc_push(&a->chans[0], true, "ellie", "#f5a9b8", "wait did the riscv guest just take over the DOM through /dev/dom0", false);
    irc_push(&a->chans[0], true, "luna", "#5bcefa", "yeah virtio_dom is streaming full Preact VDOM trees from Linux", false);

    a->chans[1].name = "#nix-crimes";
    a->chans[1].topic = "nix flakes, cross-compilation, and questionable overlays";
    a->chans[1].users[0][0] = "@"; a->chans[1].users[0][1] = "ellie";       a->chans[1].users[0][2] = "#f5a9b8";
    a->chans[1].users[1][0] = "+"; a->chans[1].users[1][1] = "luna";        a->chans[1].users[1][2] = "#5bcefa";
    a->chans[1].users[2][0] = "";  a->chans[1].users[2][1] = "psychoboost"; a->chans[1].users[2][2] = "#50fa7b";
    a->chans[1].users[3][0] = "";  a->chans[1].users[3][1] = "nixbld";      a->chans[1].users[3][2] = "#ffb86c";
    a->chans[1].num_users = 4;
    irc_push(&a->chans[1], true, "*", "#8be9fd", "Topic: nix flakes, cross-compilation, and questionable overlays", true);
    irc_push(&a->chans[1], true, "ellie", "#f5a9b8", "cross-compiling virtio_dom.c for linux 6.18.68 took 31s on psychoboost", false);
    irc_push(&a->chans[1], true, "psychoboost", "#50fa7b", "built go-riscv-linux-web-6.18.68 (1.7 MB Image.gz, CONFIG_VIRTIO_DOM=y)", false);
    irc_push(&a->chans[1], true, "luna", "#5bcefa", "and this whole wannacry cascade is a compiled rv64gc ELF in initramfs", false);
    a->chans[1].unread = 2;

    a->chans[2].name = "#shaders";
    a->chans[2].topic = "WebGL2 GLSL ES 3.00 · live reload via /dev/dom0";
    a->chans[2].users[0][0] = "@"; a->chans[2].users[0][1] = "ellie";        a->chans[2].users[0][2] = "#f5a9b8";
    a->chans[2].users[1][0] = "+"; a->chans[2].users[1][1] = "luna";         a->chans[2].users[1][2] = "#5bcefa";
    a->chans[2].users[2][0] = "";  a->chans[2].users[2][1] = "glslc";        a->chans[2].users[2][2] = "#bd93f9";
    a->chans[2].users[3][0] = "";  a->chans[2].users[3][1] = "webgl2";       a->chans[2].users[3][2] = "#50fa7b";
    a->chans[2].num_users = 4;
    irc_push(&a->chans[2], true, "*", "#8be9fd", "Topic: WebGL2 GLSL ES 3.00 · live reload via /dev/dom0", true);
    irc_push(&a->chans[2], true, "kittydigital", "#bd93f9", "wait the crimson glitch shader came straight out of /bin/wannacry?", false);
    irc_push(&a->chans[2], true, "luna", "#5bcefa", "yep zero hardcoded wannacry code left in the browser bundle!!", false);
    irc_push(&a->chans[2], true, "glslc", "#50fa7b", "program linked (0 errors) · 60.0 fps", false);
    a->chans[2].unread = 1;

    a->chans[3].name = "#go-riscv";
    a->chans[3].topic = "RV64GC in Go -> WASM2WASM JIT · 246/246 riscv-tests · virtio-dom";
    a->chans[3].users[0][0] = "@"; a->chans[3].users[0][1] = "ellie";      a->chans[3].users[0][2] = "#f5a9b8";
    a->chans[3].users[1][0] = "+"; a->chans[3].users[1][1] = "luna";       a->chans[3].users[1][2] = "#5bcefa";
    a->chans[3].users[2][0] = "";  a->chans[3].users[2][1] = "virtio_dom"; a->chans[3].users[2][2] = "#ff5555";
    a->chans[3].users[3][0] = "";  a->chans[3].users[3][1] = "clint";      a->chans[3].users[3][2] = "#8be9fd";
    a->chans[3].num_users = 4;
    irc_push(&a->chans[3], true, "*", "#8be9fd", "Topic: RV64GC -> WASM2WASM JIT · 246/246 riscv-tests · virtio-dom", true);
    irc_push(&a->chans[3], true, "luna", "#5bcefa", "poll() on /dev/dom0 wakes from WFI in under 1ms on click!!", false);
    irc_push(&a->chans[3], true, "virtio_dom", "#ff5555", "registered /dev/dom0 (DeviceID 0x444f, per-fd client_id mux)", false);
    irc_push(&a->chans[3], true, "clint", "#8be9fd", "NO_HZ_IDLE active · sleeping until next timercmp (0.0% idle CPU)", false);
    a->chans[3].unread = 3;

    a->chans[4].name = "luna";
    a->chans[4].topic = "Query with luna (~luna@t4t.net)";
    a->chans[4].users[0][0] = "@"; a->chans[4].users[0][1] = "ellie"; a->chans[4].users[0][2] = "#f5a9b8";
    a->chans[4].users[1][0] = "+"; a->chans[4].users[1][1] = "luna";  a->chans[4].users[1][2] = "#5bcefa";
    a->chans[4].num_users = 2;
    irc_push(&a->chans[4], true, "*", "#8be9fd", "Query opened with luna (~luna@t4t.net)", true);
    irc_push(&a->chans[4], true, "luna", "#5bcefa", "hey, /bin/wannacry is driving all 5 windows live over /dev/dom0", false);
    irc_push(&a->chans[4], true, "luna", "#5bcefa", "type \"killswitch\" here, hit Ctrl-C, or run `killswitch` to stop it", false);
    a->chans[4].unread = 1;

    /* CUPS */
    a->cups_page = 17;
    a->cups_paused = false;
    snprintf(a->cups_note, sizeof(a->cups_note), "Printing — Low on Cyan (2%%)");

    /* Trace */
    for (int i = 0; i < 4; i++) {
        snprintf(a->trace_lines[i], sizeof(a->trace_lines[i]), "%s", VDOM_TRACES[i]);
    }
    a->trace_n = 4;
    a->trace_idx = 4;
}

static int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ==================== Window Renderers (Pure VDOM JSON) ==================== */

static char g_jscratch[JBUF_CAP];

static void render_main_window(int fd, const app_t *a, bool include_pos) {
    if (!a->main_open) return;
    char t1[24], t2[24];
    fmt_countdown(a->raise_left, t1, sizeof(t1));
    fmt_countdown(a->lose_left, t2, sizeof(t2));

    char logbuf[1024];
    logbuf[0] = '\0';
    for (int i = 0; i < a->enc_log_n; i++) {
        if (i > 0) strncat(logbuf, "\n", sizeof(logbuf) - strlen(logbuf) - 1);
        strncat(logbuf, a->enc_log[i], sizeof(logbuf) - strlen(logbuf) - 1);
    }

    static const char *CSS =
        ".wc-root{display:flex;flex-direction:column;gap:8px;color:#fff;font-size:0.75rem;min-width:0;max-width:100%;overflow:hidden}"
        ".wc-ban{display:flex;gap:12px;align-items:center;background:#590a17;border:1px solid #ff3b5c;padding:7px 10px;min-width:0}"
        ".wc-ban>div{min-width:0}"
        ".wc-lock{margin:0;font-size:0.6rem;line-height:1.05;color:#ffd166;flex-shrink:0}"
        ".wc-title{font-size:0.94rem;font-weight:700;color:#fff}"
        ".wc-sub{font-size:0.69rem;color:#ffb3c1;margin-top:2px}"
        ".wc-meta{font-size:0.69rem;color:#ffe082;margin-top:3px}"
        ".wc-grid{display:grid;grid-template-columns:144px minmax(0,1fr);gap:10px;min-width:0}"
        ".wc-timers{display:flex;flex-direction:column;gap:8px;min-width:0}"
        ".wc-tbox{background:#2a080f;border:1px solid #ff3b5c;padding:7px;text-align:center}"
        ".wc-tlbl{font-size:0.63rem;color:#ffb3c1;margin-bottom:3px}"
        ".wc-tval{font-size:0.9rem;font-weight:700;color:#fff;letter-spacing:0.04em}"
        ".wc-bar{height:5px;background:#120307;margin-top:5px;border:1px solid #6b1525}"
        ".wc-bar span{display:block;height:100%;background:#ffd166}"
        ".wc-bar-r span{background:#ff3b5c}"
        ".wc-paper{background:#fff;color:#15151a;padding:8px 10px;border:1px solid #8a192c;font-size:0.71rem;line-height:1.4;min-width:0;overflow:hidden}"
        ".wc-paper p{margin:0 0 6px}"
        ".wc-paper code{background:#f2e4e7;color:#8a0f24;padding:0 3px}"
        ".wc-log{margin:6px 0 0;padding:5px 6px;background:#110408;color:#ff8fa3;font-size:0.62rem;line-height:1.32;max-height:76px;overflow:hidden;white-space:pre-wrap;word-break:break-all}"
        ".wc-btc{display:flex;align-items:center;gap:8px;background:#2a080f;border:1px solid #ff3b5c;padding:6px 8px;min-width:0}"
        ".wc-tag{background:#ff3b5c;color:#fff;font-size:0.64rem;font-weight:700;padding:2px 6px;flex-shrink:0}"
        ".wc-addr{font-size:0.69rem;color:#ffe082;word-break:break-all;min-width:0}"
        ".wc-acts{display:flex;gap:8px;justify-content:space-between}"
        ".wc-btn{flex:1;background:#3a0c16;border:1px solid #ff5c77;color:#fff;padding:6px 6px;font-family:inherit;font-size:0.71rem;font-weight:700;cursor:pointer;white-space:nowrap}"
        ".wc-btn:hover{background:#ff3b5c;color:#0e0205}"
        ".wc-kill{background:#0f3a25;border-color:#50fa7b;color:#b9ffd0}"
        ".wc-kill:hover{background:#50fa7b;color:#05140b}";

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-main\",\"title\":\"Wana Decrypt0r 2.0 // catmod.ing\"");
    if (include_pos) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":580", a->cx, a->cy);
    } else {
        jb_raw(&j, ",\"width\":580");
    }
    jb_raw(&j, ",\"borderColor\":\"#ff3b5c\",\"background\":\"#1b060a\",\"headerBg\":\"#7c1022\",\"headerBorder\":\"#ff3b5c\",\"headerColor\":\"#fff\"");
    jb_raw(&j, ",\"css\":"); jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"wc-root\"},\"c\":[");

    /* Banner */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-ban\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"pre\",\"p\":{\"className\":\"wc-lock\"},\"c\":[");
    jb_str(&j, "   .----.\n  / .--. \\\n | | /\\ | |\n_|_|_\\/_|_|_\n|   LOCK   |\n|  WNCRY   |\n'----------'");
    jb_raw(&j, "]},{\"t\":\"div\",\"c\":[");
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-title\"},\"c\":[\"Ooops, your important files are encrypted!\"]},");
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-sub\"},\"c\":[\"driven live from RV64GC Linux over /dev/dom0 (virtio-dom)\"]},");
    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-meta\"},\"c\":[\"files encrypted: \",{\"t\":\"strong\",\"c\":[\"%d\"]},\" · pid: \",{\"t\":\"strong\",\"c\":[\"%d\"]}]}", a->enc_count * 37, (int)getpid());
    jb_raw(&j, "]}]},");

    /* Grid: timers + ransom paper */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-grid\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-timers\"},\"c\":[");
    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-tbox\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"wc-tlbl\"},\"c\":[\"Payment will be raised on\"]},{\"t\":\"div\",\"p\":{\"className\":\"wc-tval\"},\"c\":[\"%s\"]},{\"t\":\"div\",\"p\":{\"className\":\"wc-bar\"},\"c\":[{\"t\":\"span\",\"p\":{\"style\":{\"width\":\"74%%\"}}}]}]},", t1);
    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-tbox\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"wc-tlbl\"},\"c\":[\"Your files will be lost on\"]},{\"t\":\"div\",\"p\":{\"className\":\"wc-tval\"},\"c\":[\"%s\"]},{\"t\":\"div\",\"p\":{\"className\":\"wc-bar wc-bar-r\"},\"c\":[{\"t\":\"span\",\"p\":{\"style\":{\"width\":\"91%%\"}}}]}]}", t2);
    jb_raw(&j, "]},");

    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-paper\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"p\",\"c\":[{\"t\":\"strong\",\"c\":[\"What Happened to My Computer?\"]}]},");
    jb_raw(&j, "{\"t\":\"p\",\"c\":[\"Your documents, shader state, and active Preact DOM nodes are being driven by an RV64GC Linux binary over \",{\"t\":\"code\",\"c\":[\"/dev/dom0\"]},\" (custom \",{\"t\":\"code\",\"c\":[\"virtio_dom.c\"]},\" kernel driver).\"]},");
    jb_raw(&j, "{\"t\":\"p\",\"c\":[{\"t\":\"strong\",\"c\":[\"Can I Recover My Files?\"]}]},");
    jb_raw(&j, "{\"t\":\"p\",\"c\":[\"Register the sinkhole domain below, type \",{\"t\":\"code\",\"c\":[\"killswitch\"]},\" in KiwiIRC, or hit \",{\"t\":\"code\",\"c\":[\"Ctrl-C\"]},\" / run \",{\"t\":\"code\",\"c\":[\"killswitch\"]},\" in Linux to unmount everything cleanly.\"]},");
    jb_raw(&j, "{\"t\":\"pre\",\"p\":{\"className\":\"wc-log\"},\"c\":["); jb_str(&j, logbuf); jb_raw(&j, "]}");
    jb_raw(&j, "]}]},");

    /* Sinkhole row */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-btc\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"wc-tag\"},\"c\":[\"SINKHOLE\"]},{\"t\":\"code\",\"p\":{\"className\":\"wc-addr\"},\"c\":[\"iuqerfsodp9ifjaposdfjhgosurijfaewrwergwea.com\"]}]},");

    /* Buttons */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"wc-acts\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"wc-btn\",\"onClick\":\"wcry:check\"},\"c\":[\"Check Payment\"]},");
    jb_raw(&j, "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"wc-btn\",\"onClick\":\"wcry:decrypt\"},\"c\":[\"Decrypt\"]},");
    jb_raw(&j, "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"wc-btn wc-kill\",\"onClick\":\"wcry:kill\"},\"c\":[\"Register Killswitch ($10.69)\"]}");
    jb_raw(&j, "]}]}}");
    send_jb(fd, &j);
}

static void render_irc_window(int fd, const app_t *a, bool include_pos) {
    if (!a->irc_open) return;
    const irc_chan_t *ch = &a->chans[a->active_chan];

    static const char *CSS =
        ".ki-root{display:grid;grid-template-columns:118px minmax(0,1fr) 112px;grid-template-rows:minmax(0,1fr);height:280px;background:#1b1e25;color:#dce0ea;font-size:0.7rem;overflow:hidden}"
        ".ki-side{background:#14171d;border-right:1px solid #2b303c;display:flex;flex-direction:column;padding:6px 0;min-height:0;overflow-y:auto}"
        ".ki-net{padding:2px 8px 6px;color:#50fa7b;font-weight:700;font-size:0.68rem;border-bottom:1px solid #232833;margin-bottom:4px}"
        ".ki-ch{display:flex;justify-content:space-between;align-items:center;background:transparent;border:none;color:#9aa1b4;padding:4px 8px;text-align:left;font-family:inherit;font-size:0.7rem;cursor:pointer}"
        ".ki-ch:hover{background:#222631;color:#fff}"
        ".ki-ch-on{background:#243b2c;color:#fff;border-left:2px solid #50fa7b}"
        ".ki-unr{background:#ff5555;color:#fff;font-size:0.6rem;padding:0 4px;border-radius:8px;font-weight:700}"
        ".ki-main{display:flex;flex-direction:column;min-width:0;min-height:0;overflow:hidden}"
        ".ki-hdr{flex-shrink:0;padding:5px 8px;background:#222631;border-bottom:1px solid #2b303c;display:flex;gap:8px;align-items:baseline;white-space:nowrap;overflow:hidden}"
        ".ki-topic{color:#8c93a8;font-size:0.65rem;overflow:hidden;text-overflow:ellipsis}"
        ".ki-log{flex:1;min-height:0;padding:6px 8px;display:flex;flex-direction:column-reverse;overflow-y:auto;scrollbar-width:thin;scrollbar-color:#3a4052 #14171d}"
        ".ki-log-in{display:flex;flex-direction:column;gap:3px}"
        ".ki-ln{line-height:1.3;word-break:break-word}"
        ".ki-sys{color:#8be9fd;font-style:italic}"
        ".ki-tm{color:#5c6378;margin-right:5px;font-size:0.64rem}"
        ".ki-nk{font-weight:700;margin-right:5px}"
        ".ki-bar{flex-shrink:0;display:flex;align-items:center;gap:6px;padding:5px 7px;background:#14171d;border-top:1px solid #2b303c}"
        ".ki-me{color:#f5a9b8;font-weight:700;font-size:0.68rem}"
        ".ki-in{flex:1;min-width:0;background:#0e1015;color:#fff;border:1px solid #303645;padding:3px 6px;font-family:inherit;font-size:0.7rem}"
        ".ki-send{background:#2d7a45;border:1px solid #48a866;color:#fff;padding:3px 8px;font-family:inherit;font-size:0.68rem;cursor:pointer}"
        ".ki-users{background:#14171d;border-left:1px solid #2b303c;padding:6px 8px;display:flex;flex-direction:column;gap:3px;min-height:0;overflow-y:auto}"
        ".ki-uh{color:#7f869c;font-size:0.64rem;margin-bottom:3px;border-bottom:1px solid #232833;padding-bottom:3px}"
        ".ki-u{display:flex;align-items:center;gap:5px;font-size:0.68rem}"
        ".ki-dot{width:6px;height:6px;border-radius:50%;background:#50fa7b;flex-shrink:0}";

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-irc\",\"flush\":true,\"title\":\"KiwiIRC // irc.t4t.net — ");
    jb_raw(&j, ch->name);
    jb_raw(&j, "\"");
    if (include_pos) {
        int x = clamp_int(a->cx - 240, 12, a->vp_w - 630);
        int y = clamp_int(a->cy - 115, 16, a->vp_h - 320);
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":620", x, y);
    } else {
        jb_raw(&j, ",\"width\":620");
    }
    jb_raw(&j, ",\"borderColor\":\"#3c8c54\",\"background\":\"#1b1e25\",\"headerBg\":\"#235c36\",\"headerBorder\":\"#3c8c54\",\"headerColor\":\"#e6fff0\"");
    jb_raw(&j, ",\"css\":"); jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"ki-root\"},\"c\":[");

    /* Channel sidebar */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-side\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"ki-net\"},\"c\":[\"irc.t4t.net\"]}");
    for (int i = 0; i < IRC_NUM_CHANS; i++) {
        jb_printf(&j, ",{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"ki-ch%s\",\"onClick\":\"irc:chan:%d\"},\"c\":[{\"t\":\"span\",\"c\":[",
                  i == a->active_chan ? " ki-ch-on" : "", i);
        jb_str(&j, a->chans[i].name);
        jb_raw(&j, "]}");
        if (a->chans[i].unread > 0) {
            jb_printf(&j, ",{\"t\":\"span\",\"p\":{\"className\":\"ki-unr\"},\"c\":[\"%d\"]}", a->chans[i].unread);
        }
        jb_raw(&j, "]}");
    }
    jb_raw(&j, "]},");

    /* Main chat pane */
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-main\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-hdr\"},\"c\":[{\"t\":\"strong\",\"c\":[");
    jb_str(&j, ch->name);
    jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"ki-topic\"},\"c\":[");
    jb_str(&j, ch->topic);
    jb_raw(&j, "]}]},");

    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-log\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"ki-log-in\"},\"c\":[");
    for (int i = 0; i < ch->nlines; i++) {
        const irc_line_t *l = &ch->lines[i];
        if (i > 0) jb_raw(&j, ",");
        char nbuf[32];
        if (l->sys) snprintf(nbuf, sizeof(nbuf), "%s", l->nick);
        else snprintf(nbuf, sizeof(nbuf), "<%s>", l->nick);
        jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-ln%s\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"ki-tm\"},\"c\":[\"%s\"]},{\"t\":\"span\",\"p\":{\"className\":\"ki-nk\",\"style\":{\"color\":\"%s\"}},\"c\":[",
                  l->sys ? " ki-sys" : "", l->time, l->color);
        jb_str(&j, nbuf);
        jb_raw(&j, "]},{\"t\":\"span\",\"c\":[");
        jb_str(&j, l->text);
        jb_raw(&j, "]}]}");
    }
    jb_raw(&j, "]}]},");

    /* Chat input form */
    char ph[64];
    snprintf(ph, sizeof(ph), "Message %s...", ch->name);
    jb_raw(&j, "{\"t\":\"form\",\"p\":{\"className\":\"ki-bar\",\"onSubmit\":\"irc:send\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"span\",\"p\":{\"className\":\"ki-me\"},\"c\":[\"ellie\"]},");
    jb_printf(&j, "{\"t\":\"input\",\"k\":\"in-%d-%d\",\"p\":{\"type\":\"text\",\"name\":\"msg\",\"className\":\"ki-in\",\"autoComplete\":\"off\",\"placeholder\":",
              a->active_chan, a->irc_input_seq);
    jb_str(&j, ph);
    jb_raw(&j, "}},{\"t\":\"button\",\"p\":{\"type\":\"submit\",\"className\":\"ki-send\"},\"c\":[\"send\"]}]}");
    jb_raw(&j, "]},");

    /* Userlist */
    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-users\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"ki-uh\"},\"c\":[\"Users (%d)\"]}", ch->num_users);
    for (int i = 0; i < ch->num_users; i++) {
        jb_printf(&j, ",{\"t\":\"div\",\"p\":{\"className\":\"ki-u\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"ki-dot\"}},{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"%s\"}},\"c\":[\"%s%s\"]}]}",
                  ch->users[i][2], ch->users[i][0], ch->users[i][1]);
    }
    jb_raw(&j, "]}]}}");
    send_jb(fd, &j);
}

static void render_cups_window(int fd, const app_t *a, bool include_pos) {
    if (!a->cups_open) return;
    int pct = (a->cups_page * 100) / 999;
    if (pct < 4) pct = 4;
    if (pct > 100) pct = 100;

    static const char *CSS =
        ".cp-root{display:flex;flex-direction:column;gap:8px;background:#eceef2;color:#1b1e26;padding:10px;font-size:0.72rem}"
        ".cp-hd{display:flex;gap:10px;align-items:center}"
        ".cp-ico{margin:0;font-size:0.62rem;line-height:1.05;background:#dfe3ea;border:1px solid #b5bcc9;padding:4px 6px;color:#222}"
        ".cp-inf{flex:1;min-width:0}"
        ".cp-name{font-weight:700;font-size:0.76rem}"
        ".cp-st{display:flex;align-items:center;gap:6px;margin-top:2px;font-size:0.68rem;color:#3d4454}"
        ".cp-led{width:7px;height:7px;border-radius:50%;display:inline-block;background:#2ea043}"
        ".cp-led-w{background:#d97706}"
        ".cp-pw{height:7px;background:#d3d8e2;border:1px solid #9fa8b8;margin-top:5px}"
        ".cp-pb{height:100%;background:#2563eb}"
        ".cp-tbl{width:100%;border-collapse:collapse;background:#fff;border:1px solid #b8c0ce;font-size:0.68rem}"
        ".cp-tbl th,.cp-tbl td{padding:3px 6px;border-bottom:1px solid #e2e6ee;text-align:left}"
        ".cp-tbl th{background:#dfe4ed;color:#333}"
        ".cp-act{background:#eef4ff;font-weight:700}"
        ".cp-ton{display:flex;justify-content:space-between;font-size:0.66rem;background:#dfe4ed;padding:4px 8px;border:1px solid #c3cad8}"
        ".cp-low{color:#c81e1e;font-weight:700}"
        ".cp-btns{display:flex;justify-content:flex-end;gap:6px}"
        ".cp-btn{background:#f7f8fa;border:1px solid #96a0b2;color:#1b1e26;padding:3px 10px;font-family:inherit;font-size:0.7rem;cursor:pointer}"
        ".cp-btn:hover{background:#e2e6ef}"
        ".cp-dng{border-color:#c81e1e;color:#9b1c1c}";

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-cups\",\"flush\":true,\"title\":\"CUPS 2.4.11 // Brother HL-L2350DW\"");
    if (include_pos) {
        int x = clamp_int(a->cx + 270, 12, a->vp_w - 405);
        int y = clamp_int(a->cy - 90, 16, a->vp_h - 300);
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":390", x, y);
    } else {
        jb_raw(&j, ",\"width\":390");
    }
    jb_raw(&j, ",\"borderColor\":\"#8f9bb0\",\"background\":\"#eceef2\",\"headerBg\":\"#d2d8e4\",\"headerBorder\":\"#9aa5ba\",\"headerColor\":\"#1b1e26\"");
    jb_raw(&j, ",\"css\":"); jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"cp-root\"},\"c\":[");

    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"cp-hd\"},\"c\":[{\"t\":\"pre\",\"p\":{\"className\":\"cp-ico\"},\"c\":[");
    jb_str(&j, " .----.\n |CUPS|\n[======]\n| o  = |\n'------'");
    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"cp-inf\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"cp-name\"},\"c\":[\"Brother HL-L2350DW (IPP/AirPrint)\"]},{\"t\":\"div\",\"p\":{\"className\":\"cp-st\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"cp-led%s\"}},",
              a->cups_paused ? " cp-led-w" : "");
    jb_str(&j, a->cups_note);
    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"cp-pw\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"cp-pb\",\"style\":{\"width\":\"%d%%\"}}}]}]}]},", pct);

    char jstate[40];
    snprintf(jstate, sizeof(jstate), "%s %d/999", a->cups_paused ? "Paused" : "Printing", a->cups_page);
    jb_raw(&j, "{\"t\":\"table\",\"p\":{\"className\":\"cp-tbl\"},\"c\":[{\"t\":\"thead\",\"c\":[{\"t\":\"tr\",\"c\":[{\"t\":\"th\",\"c\":[\"Job\"]},{\"t\":\"th\",\"c\":[\"Document\"]},{\"t\":\"th\",\"c\":[\"User\"]},{\"t\":\"th\",\"c\":[\"State\"]}]}]},{\"t\":\"tbody\",\"c\":[");
    jb_printf(&j, "{\"t\":\"tr\",\"p\":{\"className\":\"cp-act\"},\"c\":[{\"t\":\"td\",\"c\":[\"#409\"]},{\"t\":\"td\",\"c\":[\"recovery_note.pdf\"]},{\"t\":\"td\",\"c\":[\"root\"]},{\"t\":\"td\",\"c\":[\"%s\"]}]},", jstate);
    jb_raw(&j, "{\"t\":\"tr\",\"c\":[{\"t\":\"td\",\"c\":[\"#410\"]},{\"t\":\"td\",\"c\":[\"vdom_snapshot.ps\"]},{\"t\":\"td\",\"c\":[\"virtio_dom\"]},{\"t\":\"td\",\"c\":[\"Pending (128p)\"]}]},");
    jb_raw(&j, "{\"t\":\"tr\",\"c\":[{\"t\":\"td\",\"c\":[\"#411\"]},{\"t\":\"td\",\"c\":[\"dmesg_dump.txt\"]},{\"t\":\"td\",\"c\":[\"root\"]},{\"t\":\"td\",\"c\":[\"Held (64p)\"]}]}]}]},");

    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"cp-ton\"},\"c\":[{\"t\":\"span\",\"c\":[\"K 82%\"]},{\"t\":\"span\",\"p\":{\"className\":\"cp-low\"},\"c\":[\"C 2% LOW\"]},{\"t\":\"span\",\"c\":[\"M 64%\"]},{\"t\":\"span\",\"c\":[\"Y 51%\"]}]},");

    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"cp-btns\"},\"c\":[{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"cp-btn\",\"onClick\":\"cups:pause\"},\"c\":[\"%s\"]},{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"cp-btn cp-dng\",\"onClick\":\"cups:cancel\"},\"c\":[\"Cancel All Jobs\"]}]}",
              a->cups_paused ? "Resume" : "Pause");
    jb_raw(&j, "]}}");
    send_jb(fd, &j);
}

static void render_sublime_window(int fd, const app_t *a, bool include_pos) {
    if (!a->subl_open) return;

    static const char *CSS =
        ".sb-root{display:flex;flex-direction:column;gap:12px;color:#e4e6eb;font-size:0.76rem}"
        ".sb-body{display:flex;gap:12px;align-items:flex-start}"
        ".sb-logo{width:46px;height:46px;border-radius:8px;background:linear-gradient(145deg,#4b4e54,#2f3136);border:1px solid #666a75;color:#ff9800;font-size:1.7rem;font-weight:700;display:flex;align-items:center;justify-content:center;flex-shrink:0}"
        ".sb-ttl{font-weight:700;color:#fff;margin-bottom:4px}"
        ".sb-p{margin:0;color:#c5c9d3;line-height:1.45;font-size:0.73rem}"
        ".sb-acts{display:flex;justify-content:flex-end;gap:8px}"
        ".sb-btn{background:#3d4048;border:1px solid #5c606d;color:#eceef2;padding:4px 12px;border-radius:3px;font-family:inherit;font-size:0.73rem;cursor:pointer}"
        ".sb-pri{background:linear-gradient(180deg,#ffab2e,#e88400);border-color:#ffc163;color:#1c1200;font-weight:700}";

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-subl\",\"title\":\"Sublime Text (UNREGISTERED)\"");
    if (include_pos) {
        int x = clamp_int(a->cx - 180, 12, a->vp_w - 425);
        int y = clamp_int(a->cy + 175, 16, a->vp_h - 220);
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":410", x, y);
    } else {
        jb_raw(&j, ",\"width\":410");
    }
    jb_raw(&j, ",\"borderColor\":\"#555963\",\"background\":\"#2b2d30\",\"headerBg\":\"#383b41\",\"headerBorder\":\"#1d1e22\",\"headerColor\":\"#eceef2\"");
    jb_raw(&j, ",\"css\":"); jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"sb-root\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"sb-body\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"sb-logo\"},\"c\":[\"S\"]},{\"t\":\"div\",\"c\":[");
    if (a->subl_licensed) {
        jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"sb-ttl\"},\"c\":[\"License Check\"]},");
        jb_raw(&j, "{\"t\":\"p\",\"p\":{\"className\":\"sb-p\"},\"c\":[\"Unable to reach \",{\"t\":\"code\",\"c\":[\"license.sublimehq.com\"]},\" while the host network is isolated. Continuing in unregistered evaluation mode.\"]}");
    } else {
        jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"sb-ttl\"},\"c\":[\"Sublime Text (UNREGISTERED)\"]},");
        jb_raw(&j, "{\"t\":\"p\",\"p\":{\"className\":\"sb-p\"},\"c\":[\"Hello! Thanks for trying out Sublime Text. This is an unregistered evaluation version, and although the trial is untimed, a license must be purchased for continued use. Would you like to purchase a license now?\"]}");
    }
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"sb-acts\"},\"c\":[");
    jb_printf(&j, "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"sb-btn\",\"onClick\":\"subl:close\"},\"c\":[\"%s\"]}", a->subl_licensed ? "Close" : "Cancel");
    if (!a->subl_licensed) {
        jb_raw(&j, ",{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"sb-btn sb-pri\",\"onClick\":\"subl:buy\"},\"c\":[\"Purchase\"]}");
    }
    jb_raw(&j, "]}]}}");
    send_jb(fd, &j);
}

static void render_vdom_monitor(int fd, const app_t *a, bool include_pos) {
    if (!a->vdom_open) return;

    char up[32] = "0.00";
    FILE *f = fopen("/proc/uptime", "r");
    if (f) {
        if (fscanf(f, "%31s", up) != 1) snprintf(up, sizeof(up), "0.00");
        fclose(f);
    }

    char tracebuf[768];
    tracebuf[0] = '\0';
    for (int i = 0; i < a->trace_n; i++) {
        if (i > 0) strncat(tracebuf, "\n", sizeof(tracebuf) - strlen(tracebuf) - 1);
        strncat(tracebuf, a->trace_lines[i], sizeof(tracebuf) - strlen(tracebuf) - 1);
    }

    static const char *CSS =
        ".vd-root{display:flex;flex-direction:column;gap:8px;font-size:0.72rem;min-width:0;overflow:hidden}"
        ".vd-top{display:flex;justify-content:space-between;align-items:center}"
        ".vd-bdg{background:#ff2a55;color:#fff;padding:1px 6px;font-weight:700;font-size:0.66rem}"
        ".vd-st{color:#50fa7b;font-size:0.66rem}"
        ".vd-kv{display:grid;grid-template-columns:minmax(0,1fr) minmax(0,1fr);gap:4px 10px;padding:6px;background:rgba(255,255,255,0.04);border:1px solid rgba(255,59,92,0.35)}"
        ".vd-kv div{display:flex;justify-content:space-between;gap:6px;min-width:0}"
        ".vd-kv span{color:#8c93a8}"
        ".vd-kv code{color:#e4e6f0;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}"
        ".vd-tr{margin:0;padding:6px;background:#07080c;border:1px solid #262634;color:#8be9fd;font-size:0.63rem;line-height:1.35;white-space:pre-wrap;word-break:break-all;overflow:hidden}";

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-vdom\",\"title\":\"go-riscv // virtio-dom monitor\"");
    if (include_pos) {
        int x = clamp_int(a->cx + 230, 12, a->vp_w - 435);
        int y = clamp_int(a->cy + 165, 16, a->vp_h - 270);
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":420", x, y);
    } else {
        jb_raw(&j, ",\"width\":420");
    }
    jb_raw(&j, ",\"borderColor\":\"#ff3b5c\",\"background\":\"#0c0e14\",\"headerBg\":\"#220b14\",\"headerBorder\":\"#ff3b5c\",\"headerColor\":\"#ff9eb0\"");
    jb_raw(&j, ",\"css\":"); jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"vd-root\"},\"c\":[");
    jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"vd-top\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"vd-bdg\"},\"c\":[\"VIRTIO_ID_DOM (0x444f)\"]},{\"t\":\"span\",\"p\":{\"className\":\"vd-st\"},\"c\":[\"LIVE · /dev/dom0\"]}]},");
    jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"vd-kv\"},\"c\":["
                  "{\"t\":\"div\",\"c\":[{\"t\":\"span\",\"c\":[\"PID\"]},{\"t\":\"code\",\"c\":[\"%d (wannacry)\"]}]},"
                  "{\"t\":\"div\",\"c\":[{\"t\":\"span\",\"c\":[\"Uptime\"]},{\"t\":\"code\",\"c\":[\"%ss\"]}]},"
                  "{\"t\":\"div\",\"c\":[{\"t\":\"span\",\"c\":[\"VirtIO\"]},{\"t\":\"code\",\"c\":[\"tx %llu · rx %llu\"]}]},"
                  "{\"t\":\"div\",\"c\":[{\"t\":\"span\",\"c\":[\"Guest\"]},{\"t\":\"code\",\"c\":[\"RV64GC 6.18.68\"]}]}"
                  "]},",
              (int)getpid(), up, (unsigned long long)g_tx_pkts, (unsigned long long)g_rx_pkts);
    jb_raw(&j, "{\"t\":\"pre\",\"p\":{\"className\":\"vd-tr\"},\"c\":["); jb_str(&j, tracebuf); jb_raw(&j, "]},");
    jb_raw(&j, "{\"t\":\"div\",\"c\":[{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"chip-btn chip-primary\",\"onClick\":\"vdom:kill\"},\"c\":[\"[ kill -TERM wannacry && restore ]\"]}]}");
    jb_raw(&j, "]}}");
    send_jb(fd, &j);
}

static void spawn_notice(int fd, app_t *a, const char *title, const char *body) {
    a->notice_seq++;
    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    int x = clamp_int(a->cx + 90 + (a->notice_seq % 4) * 24, 16, a->vp_w - 400);
    int y = clamp_int(a->cy + 80 + (a->notice_seq % 4) * 24, 16, a->vp_h - 220);
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"wcry-notice\",\"title\":");
    jb_str(&j, title);
    jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":380,\"borderColor\":\"#5bcefa\",\"tree\":{\"t\":\"div\",\"p\":{\"style\":{\"display\":\"flex\",\"flexDirection\":\"column\",\"gap\":\"10px\"}},\"c\":[{\"t\":\"pre\",\"p\":{\"style\":{\"margin\":0,\"whiteSpace\":\"pre-wrap\",\"fontSize\":\"0.74rem\",\"lineHeight\":\"1.45\"}},\"c\":[", x, y);
    jb_str(&j, body);
    jb_raw(&j, "]},{\"t\":\"div\",\"c\":[{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"chip-btn\",\"onClick\":\"wcry:notice_ok\"},\"c\":[\"[ ok ]\"]}]}]}}");
    send_jb(fd, &j);
}

/* ==================== Desktop Takeover & Restore ==================== */

static void start_takeover(int fd) {
    send_str(fd, "{\"op\":\"audio\",\"preset\":\"glitch\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a55\",\"bg\":\"#150308\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"WANA DECRYPT0R 2.0 // catmod.ing\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"ERR:0xWCRY\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"add\",\"count\":10}\n");

    jbuf_t j;
    jb_init(&j, g_jscratch, sizeof(g_jscratch));
    jb_raw(&j, "{\"op\":\"desktop\",\"action\":\"shader\",\"glitch\":0.95,\"calm\":false,\"panic\":true,\"customFrag\":");
    jb_str(&j, WANNACRY_GLSL);
    jb_raw(&j, "}");
    send_jb(fd, &j);
}

static void restore_desktop(int fd) {
    send_str(fd, "{\"op\":\"audio\",\"preset\":\"chime\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#F5A9B8\",\"bg\":\"#0d0d0f\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"catmod.ing\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":null}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"shader\",\"preset\":\"kitty\",\"customFrag\":null,\"glitch\":0.14,\"panic\":false}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
}

/* ==================== Event Dispatch ==================== */

static void handle_event(int fd, app_t *a, const char *line) {
    g_rx_pkts++;
    char ev[32] = {0}, id[64] = {0}, surf[64] = {0};
    json_get_str(line, "event", ev, sizeof(ev));
    json_get_str(line, "id", id, sizeof(id));
    json_get_str(line, "surfaceId", surf, sizeof(surf));

    if (strcmp(ev, "close") == 0) {
        if (strcmp(id, "wcry-main") == 0) { g_stop = 1; return; }
        if (strcmp(id, "wcry-irc") == 0) a->irc_open = false;
        else if (strcmp(id, "wcry-cups") == 0) a->cups_open = false;
        else if (strcmp(id, "wcry-subl") == 0) a->subl_open = false;
        else if (strcmp(id, "wcry-vdom") == 0) a->vdom_open = false;
        return;
    }

    if (strcmp(id, "wcry:kill") == 0 || strcmp(id, "vdom:kill") == 0) {
        g_stop = 1;
        return;
    }

    if (strcmp(id, "wcry:check") == 0) {
        send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
        spawn_notice(fd, a, "Check Payment // 0.00000000 BTC",
                     "Address: 13AM4VW2dhxYgXeQepoHkHSQuy6NgaEb94\n"
                     "Confirmed balance: 0.00000000 BTC\n\n"
                     "No payment detected in mempool. Retry in 60s or sinkhole the killswitch domain.");
        return;
    }

    if (strcmp(id, "wcry:decrypt") == 0) {
        send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
        spawn_notice(fd, a, "Decrypt // Key Unavailable",
                     "RSA-2048 private key is not present on this host.\n\n"
                     "To abort cleanly: sinkhole iuqerfsodp9ifjaposdfjhgosurijfaewrwergwea.com or run \"killswitch\" inside the VM.");
        return;
    }

    if (strcmp(id, "wcry:notice_ok") == 0) {
        send_str(fd, "{\"op\":\"unmount\",\"id\":\"wcry-notice\"}\n");
        return;
    }

    if (strncmp(id, "irc:chan:", 9) == 0) {
        int idx = atoi(id + 9);
        if (idx >= 0 && idx < IRC_NUM_CHANS) {
            a->active_chan = idx;
            a->chans[idx].unread = 0;
            render_irc_window(fd, a, false);
        }
        return;
    }

    if (strcmp(id, "irc:send") == 0) {
        char msg[200] = {0};
        if (json_get_str(line, "msg", msg, sizeof(msg)) && msg[0] != '\0') {
            irc_chan_t *ch = &a->chans[a->active_chan];
            irc_push(ch, true, "ellie", "#f5a9b8", msg, false);
            a->irc_input_seq++;
            if (str_contains_ci(msg, "killswitch") || str_contains_ci(msg, "iuqerfsodp")) {
                irc_push(ch, true, "luna", "#5bcefa", "sinkholing beacon domain -> SIGTERM wannacry...", false);
                render_irc_window(fd, a, false);
                g_stop = 1;
                return;
            }
            if (a->active_chan == 4) {
                irc_push(ch, true, "luna", "#5bcefa", "say \"killswitch\" here anytime and i will shut /bin/wannacry down :3", false);
            } else if (a->active_chan == 0) {
                irc_push(ch, true, "luna", "#5bcefa", "still running live from /dev/dom0 — type \"killswitch\" to restore!", false);
            }
            render_irc_window(fd, a, false);
        }
        return;
    }

    if (strcmp(id, "cups:pause") == 0) {
        a->cups_paused = !a->cups_paused;
        snprintf(a->cups_note, sizeof(a->cups_note), "%s",
                 a->cups_paused ? "Paused by user" : "Printing — Low on Cyan (2%)");
        render_cups_window(fd, a, false);
        return;
    }

    if (strcmp(id, "cups:cancel") == 0) {
        send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
        snprintf(a->cups_note, sizeof(a->cups_note), "cupsd: EACCES — job #409 owned by uid 0");
        render_cups_window(fd, a, false);
        return;
    }

    if (strcmp(id, "subl:close") == 0) {
        a->subl_open = false;
        send_str(fd, "{\"op\":\"unmount\",\"id\":\"wcry-subl\"}\n");
        return;
    }

    if (strcmp(id, "subl:buy") == 0) {
        send_str(fd, "{\"op\":\"audio\",\"preset\":\"chime\"}\n");
        a->subl_licensed = true;
        render_sublime_window(fd, a, false);
        return;
    }
}

/* ==================== Main ==================== */

int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    int fd = open("/dev/dom0", O_RDWR | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "wannacry: failed to open /dev/dom0: %s\n", strerror(errno));
        return 1;
    }

    /* Record PID so /bin/killswitch can cleanly SIGTERM us */
    FILE *pf = fopen(PID_FILE, "w");
    if (pf) {
        fprintf(pf, "%d\n", (int)getpid());
        fclose(pf);
    }

    /* Query browser viewport dimensions (short 150ms poll) */
    int vp_w = 1440, vp_h = 900;
    send_str(fd, "{\"op\":\"query\",\"reqId\":\"init\"}\n");
    {
        struct pollfd qfd = { .fd = fd, .events = POLLIN };
        if (poll(&qfd, 1, 150) > 0 && (qfd.revents & POLLIN)) {
            char qbuf[4096];
            ssize_t n = read(fd, qbuf, sizeof(qbuf) - 1);
            if (n > 0) {
                qbuf[n] = '\0';
                const char *vp = strstr(qbuf, "\"viewport\":");
                if (vp) {
                    json_get_int(vp, "w", &vp_w);
                    json_get_int(vp, "h", &vp_h);
                }
            }
        }
    }

    app_t app;
    init_app(&app, vp_w, vp_h);

    printf("[wannacry] driving full 5-window Preact takeover over /dev/dom0 (pid %d)\n", (int)getpid());
    printf("[wannacry] press Ctrl-C, type \"killswitch\" in KiwiIRC, or run `killswitch` to restore\n");
    fflush(stdout);

    start_takeover(fd);
    render_main_window(fd, &app, true);

    uint64_t t_start = now_ms();
    uint64_t next_sec = t_start + 1000;
    uint64_t next_enc = t_start + 420;
    uint64_t next_irc = t_start + 1650;
    uint64_t next_tr  = t_start + 2250;

    char rbuf[4096];
    size_t rlen = 0;

    while (!g_stop) {
        uint64_t now = now_ms();

        /* Staggered 4-window cascade */
        if (!app.irc_mounted && now >= t_start + 320) {
            app.irc_mounted = app.irc_open = true;
            send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
            render_irc_window(fd, &app, true);
        }
        if (!app.cups_mounted && now >= t_start + 760) {
            app.cups_mounted = app.cups_open = true;
            send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
            render_cups_window(fd, &app, true);
        }
        if (!app.subl_mounted && now >= t_start + 1200) {
            app.subl_mounted = app.subl_open = true;
            send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
            render_sublime_window(fd, &app, true);
        }
        if (!app.vdom_mounted && now >= t_start + 1640) {
            app.vdom_mounted = app.vdom_open = true;
            send_str(fd, "{\"op\":\"audio\",\"preset\":\"error\"}\n");
            render_vdom_monitor(fd, &app, true);
        }

        /* 420ms encryption log + CUPS progress tick */
        if (now >= next_enc) {
            next_enc = now + 420;
            const char *nf = FAKE_FILES[app.file_idx % NUM_FAKE_FILES];
            app.file_idx++;
            app.enc_count++;
            if (app.enc_log_n >= 5) {
                memmove(app.enc_log[0], app.enc_log[1], sizeof(app.enc_log[0]) * 4);
                app.enc_log_n = 4;
            }
            snprintf(app.enc_log[app.enc_log_n++], sizeof(app.enc_log[0]), "[+] encrypted %s", nf);
            if (app.file_idx < 10) {
                send_str(fd, "{\"op\":\"audio\",\"preset\":\"tick\"}\n");
            }
            render_main_window(fd, &app, false);

            if (app.cups_open && !app.cups_paused && app.cups_page < 999) {
                app.cups_page++;
                render_cups_window(fd, &app, false);
            }
        }

        /* 1000ms countdown + live uptime tick */
        if (now >= next_sec) {
            next_sec = now + 1000;
            if (app.raise_left > 0) app.raise_left--;
            if (app.lose_left > 0) app.lose_left--;
            render_main_window(fd, &app, false);
        }

        /* Scripted KiwiIRC messages */
        if (app.irc_mounted && app.scripted_idx < NUM_SCRIPTED_IRC && now >= next_irc) {
            next_irc = now + 1350;
            int si = app.scripted_idx++;
            irc_push(&app.chans[0], app.active_chan == 0,
                     SCRIPTED_IRC[si].nick, SCRIPTED_IRC[si].color,
                     SCRIPTED_IRC[si].text, SCRIPTED_IRC[si].sys);
            if (app.irc_open) render_irc_window(fd, &app, false);
        }

        /* virtio-dom monitor live trace tick */
        if (app.vdom_open && now >= next_tr) {
            next_tr = now + 750;
            if (app.trace_n >= 5) {
                memmove(app.trace_lines[0], app.trace_lines[1], sizeof(app.trace_lines[0]) * 4);
                app.trace_n = 4;
            }
            snprintf(app.trace_lines[app.trace_n++], sizeof(app.trace_lines[0]),
                     "%s", VDOM_TRACES[app.trace_idx % NUM_VDOM_TRACES]);
            app.trace_idx++;
            render_vdom_monitor(fd, &app, false);
        }

        /* Compute exact next deadline so Linux sleeps in WFI (0% idle CPU!) */
        uint64_t next_due = next_enc;
        if (next_sec < next_due) next_due = next_sec;
        if (!app.irc_mounted && t_start + 320 < next_due) next_due = t_start + 320;
        if (!app.cups_mounted && t_start + 760 < next_due) next_due = t_start + 760;
        if (!app.subl_mounted && t_start + 1200 < next_due) next_due = t_start + 1200;
        if (!app.vdom_mounted && t_start + 1640 < next_due) next_due = t_start + 1640;
        if (app.irc_mounted && app.scripted_idx < NUM_SCRIPTED_IRC && next_irc < next_due) next_due = next_irc;
        if (app.vdom_open && next_tr < next_due) next_due = next_tr;

        now = now_ms();
        int timeout_ms = (next_due > now) ? (int)(next_due - now) : 0;
        if (timeout_ms > 500) timeout_ms = 500;

        struct pollfd pfd = { .fd = fd, .events = POLLIN };
        int pr = poll(&pfd, 1, timeout_ms);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pr > 0 && (pfd.revents & POLLIN)) {
            for (;;) {
                ssize_t n = read(fd, rbuf + rlen, sizeof(rbuf) - rlen - 1);
                if (n <= 0) break;
                rlen += (size_t)n;
                rbuf[rlen] = '\0';

                char *nl;
                while ((nl = strchr(rbuf, '\n')) != NULL) {
                    *nl = '\0';
                    if (rbuf[0] != '\0') handle_event(fd, &app, rbuf);
                    size_t consumed = (size_t)(nl - rbuf) + 1;
                    rlen -= consumed;
                    memmove(rbuf, nl + 1, rlen);
                    rbuf[rlen] = '\0';
                    if (g_stop) break;
                }
                if (g_stop) break;
                if (rlen >= sizeof(rbuf) - 1) rlen = 0;
            }
        }
    }

    restore_desktop(fd);
    unlink(PID_FILE);
    close(fd); /* virtio_dom.c sends CLOSE -> browser auto-unmounts all 5+ windows! */
    printf("[wannacry] killswitch engaged — desktop restored, all /dev/dom0 windows unmounted :3\n");
    return 0;
}
