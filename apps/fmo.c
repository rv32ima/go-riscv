/*
 * fmo — directed /dev/dom0 music video for
 *       Ninajirachi & Cannelle — "Fuck Mon Ordinateur" (138.0 BPM, 185.47s)
 *
 * Clean, high-contrast art direction with distinct setpieces per section:
 *   - Hides built-in desktop clutter cleanly (restored on exit)
 *   - Dark atmospheric WebGL2 shaders so foreground windows & typography pop
 *   - Full-width borderless kinetic overlay typography (target: "overlay")
 *   - Editorial non-overlapping verse layouts (CRT stage + KiwiIRC #ordinateur)
 *   - Symmetrical Wana Decrypt0r 2.0 hero altar on Chorus 1
 *   - Authentic color-cycling DVD/CRT screensaver wall-bounce on drops
 *   - Geometric Windows 95 solitaire diagonal error-trail ribbons on the build
 *   - Pure #000000 dead-silence blackout ("ca va ? _") at 2:01.80
 *   - Wide synchronized orbital ring at 2:17 Euphoria Peak
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <errno.h>
#include <fcntl.h>
#include <math.h>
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

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define VDB_KIND_CANVAS 1
#define CV_OP_CLEAR        0x01
#define CV_OP_FILL_STYLE   0x02
#define CV_OP_STROKE_STYLE 0x03
#define CV_OP_FILL_RECT    0x04
#define CV_OP_LINE         0x06
#define CV_OP_ARC          0x07
#define CV_OP_TEXT         0x08
#define CV_OP_SET_PALETTE  0x13
#define CV_OP_BLIT_INDEX8  0x14

#define STAGE_W 128
#define STAGE_H 72
#define HEART_W 72
#define HEART_H 58
#define STAGE_CV_ID "fmo-stage-cv"
#define HEART_CV_ID "fmo-heart-cv"

#define AUDIO_URL "/vm/assets/fmo.m4a"
#define TRACK_DUR_MS 185470
#define BEAT_MS 434.7826087 /* 138.0 BPM */

#define JBUF_CAP 131072
#define MAX_POPS 6
#define MAX_IRC_LINES 16
#define MAX_DMESG_LINES 22

static volatile sig_atomic_t g_stop = 0;

static void on_signal(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t mono_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static int clamp_int(int v, int lo, int hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float clamp_f(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ==================== Buffered JSON Builder ==================== */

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
    if (j->len + n + 2 >= j->cap) return;
    memcpy(j->buf + j->len, s, n);
    j->len += n;
    j->buf[j->len] = '\0';
}

static void jb_printf(jbuf_t *j, const char *fmt, ...) {
    if (j->len + 2 >= j->cap) return;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(j->buf + j->len, j->cap - j->len - 1, fmt, ap);
    va_end(ap);
    if (w > 0) {
        size_t adv = (size_t)w;
        if (j->len + adv < j->cap) j->len += adv;
        else j->len = j->cap - 2;
    }
}

static void jb_str(jbuf_t *j, const char *s) {
    if (j->len + 3 >= j->cap) return;
    j->buf[j->len++] = '"';
    for (; *s && j->len + 8 < j->cap; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"')       { j->buf[j->len++] = '\\'; j->buf[j->len++] = '"'; }
        else if (c == '\\') { j->buf[j->len++] = '\\'; j->buf[j->len++] = '\\'; }
        else if (c == '\n') { j->buf[j->len++] = '\\'; j->buf[j->len++] = 'n'; }
        else if (c == '\r') { j->buf[j->len++] = '\\'; j->buf[j->len++] = 'r'; }
        else if (c == '\t') { j->buf[j->len++] = '\\'; j->buf[j->len++] = 't'; }
        else if (c < 0x20)  { j->len += (size_t)snprintf(j->buf + j->len, 7, "\\u%04x", c); }
        else                { j->buf[j->len++] = (char)c; }
    }
    j->buf[j->len++] = '"';
    j->buf[j->len] = '\0';
}

static void write_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = (const uint8_t *)buf;
    size_t off = 0;
    while (off < len) {
        ssize_t w = write(fd, p + off, len - off);
        if (w <= 0) {
            if (errno == EINTR) continue;
            if (errno == EAGAIN || errno == EWOULDBLOCK) {
                struct pollfd wf = { .fd = fd, .events = POLLOUT };
                poll(&wf, 1, 50);
                continue;
            }
            break;
        }
        off += (size_t)w;
    }
}

static void send_jb(int fd, jbuf_t *j) {
    if (j->len + 1 < j->cap && (j->len == 0 || j->buf[j->len - 1] != '\n')) {
        j->buf[j->len++] = '\n';
        j->buf[j->len] = '\0';
    }
    write_all(fd, j->buf, j->len);
}

static void send_str(int fd, const char *s) {
    write_all(fd, s, strlen(s));
}

/* ==================== Tiny JSON Field Parser ==================== */

static bool json_get_str(const char *json, const char *key, char *out, size_t cap) {
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *p = strstr(json, pat);
    if (!p) return false;
    p += strlen(pat);
    size_t n = 0;
    while (*p && *p != '"' && n + 1 < cap) {
        if (*p == '\\' && p[1]) { p++; out[n++] = *p++; }
        else out[n++] = *p++;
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

/* ==================== Binary 2D Canvas Draw-List Builder ==================== */

typedef struct {
    uint8_t *buf;
    size_t len;
    size_t cap;
} dbuf_t;

static void db_begin(dbuf_t *d, uint8_t *backing, size_t cap, const char *canvas_id) {
    d->buf = backing;
    d->cap = cap;
    d->len = 0;
    size_t id_len = strlen(canvas_id);
    if (9 + id_len >= cap) return;
    d->buf[0] = 'V'; d->buf[1] = 'D'; d->buf[2] = 'B'; d->buf[3] = 1;
    d->buf[4] = VDB_KIND_CANVAS;
    d->buf[5] = 0; d->buf[6] = 0; d->buf[7] = 0;
    d->buf[8] = (uint8_t)id_len;
    memcpy(d->buf + 9, canvas_id, id_len);
    d->len = 9 + id_len;
}

static void db_u8(dbuf_t *d, uint8_t v) { if (d->len + 1 < d->cap) d->buf[d->len++] = v; }

static void db_i16(dbuf_t *d, int v) {
    if (d->len + 2 >= d->cap) return;
    int16_t s = (int16_t)v;
    d->buf[d->len++] = (uint8_t)(s & 0xff);
    d->buf[d->len++] = (uint8_t)((s >> 8) & 0xff);
}

static void db_u16(dbuf_t *d, uint16_t v) {
    if (d->len + 2 >= d->cap) return;
    d->buf[d->len++] = (uint8_t)(v & 0xff);
    d->buf[d->len++] = (uint8_t)((v >> 8) & 0xff);
}

/* ==================== 5 Dark High-Contrast WebGL2 Shaders ==================== */

/* 1. Intro / Outro: obsidian void + single razor pink oscilloscope ribbon */
static const char *SHADER_VOID =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  float b=u_bass;\n"
    "  float wave=sin(uv.x*18.0+u_time*6.5)*0.055*(0.25+b*1.9)+sin(uv.x*43.0-u_time*11.0)*0.018*u_energy;\n"
    "  float line=exp(-abs(uv.y-0.5-wave)*75.0);\n"
    "  float echo=exp(-abs(uv.y-0.5+wave*0.7)*58.0);\n"
    "  float gx=smoothstep(0.992,1.0,fract(uv.x*14.0));\n"
    "  float gy=smoothstep(0.992,1.0,fract(uv.y*8.0));\n"
    "  vec3 col=vec3(0.022,0.018,0.032);\n"
    "  col+=vec3(0.08,0.04,0.09)*(gx+gy)*(0.35+b*0.6);\n"
    "  col+=vec3(0.96,0.52,0.72)*line*(0.55+b*0.75);\n"
    "  col+=vec3(0.32,0.82,0.98)*echo*0.28*u_energy;\n"
    "  col*=1.0-0.25*length(uv-0.5);\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 2. Verse: deep midnight velvet + crisp thin glowing heart contours */
static const char *SHADER_HEARTBEAT =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "float sdHeart(vec2 p){\n"
    "  p.x=abs(p.x); p.y+=0.22;\n"
    "  if(p.y+p.x>1.0) return sqrt(dot(p-vec2(0.25,0.75),p-vec2(0.25,0.75)))-0.35355;\n"
    "  return sqrt(min(dot(p-vec2(0.0,1.0),p-vec2(0.0,1.0)),dot(p-0.5*max(p.x+p.y,0.0),p-0.5*max(p.x+p.y,0.0))))*sign(p.x-p.y);\n"
    "}\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=(uv-0.5)*vec2(u_res.x/u_res.y,1.0)*2.1;\n"
    "  float d=sdHeart(p/(1.0+u_bass*0.18));\n"
    "  float rings=smoothstep(0.92,0.995,sin(d*24.0-u_time*4.5));\n"
    "  float core=exp(-abs(d)*24.0);\n"
    "  vec3 col=vec3(0.022,0.016,0.036);\n"
    "  col+=mix(vec3(0.95,0.34,0.58),vec3(0.28,0.82,0.98),0.5+0.5*sin(d*4.0-u_time))*rings*(0.22+u_bass*0.42)*exp(-abs(d)*1.5);\n"
    "  col+=vec3(0.98,0.56,0.74)*core*(0.30+u_bass*0.50);\n"
    "  col*=1.0-0.14*(sin(gl_FragCoord.y*3.14159)*0.5+0.5);\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 3. Chorus / DVD Drop: dark Vectrex-style architectural wireframe tunnel (crisp thin lines on obsidian!) */
static const char *SHADER_TUNNEL =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=(uv-0.5)*vec2(u_res.x/u_res.y,1.0);\n"
    "  float r=length(p); float a=atan(p.y,p.x);\n"
    "  float z=1.4/(r+0.08)-u_time*3.2;\n"
    "  float ring=smoothstep(0.94,0.995,abs(sin(z*3.14159)));\n"
    "  float spoke=smoothstep(0.96,0.996,abs(sin(a*6.0+u_time*0.35)));\n"
    "  float fade=smoothstep(0.04,0.45,r);\n"
    "  vec3 col=vec3(0.024,0.010,0.028);\n"
    "  col+=vec3(0.95,0.16,0.42)*ring*fade*(0.36+u_bass*0.55);\n"
    "  col+=vec3(0.10,0.82,0.96)*spoke*fade*(0.24+u_energy*0.38);\n"
    "  col+=vec3(0.45,0.06,0.20)*exp(-r*4.5)*(0.25+u_bass*0.45);\n"
    "  float scan=sin(gl_FragCoord.y*3.14159)*0.5+0.5;\n"
    "  col*=1.0-0.16*scan;\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 4. Build / Accelerando: deep crimson scanline abyss so the Win95 diagonal error ribbon pops! */
static const char *SHADER_CASCADE =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=(uv-0.5)*vec2(u_res.x/u_res.y,1.0);\n"
    "  float r=length(p);\n"
    "  float pulse=smoothstep(0.92,0.995,sin(r*24.0-u_time*(5.0+u_glitch*5.0)));\n"
    "  float edge=smoothstep(0.38,0.85,r);\n"
    "  float stripe=step(0.5,fract((uv.x+uv.y)*14.0-u_time*1.6));\n"
    "  vec3 col=vec3(0.032,0.008,0.016);\n"
    "  col+=vec3(0.85,0.10,0.28)*pulse*(0.22+u_bass*0.35);\n"
    "  col+=vec3(0.55,0.05,0.16)*edge*stripe*(0.18+u_glitch*0.24);\n"
    "  col+=vec3(0.08,0.75,0.90)*smoothstep(0.985,1.0,fract(uv.y*22.0-u_time*0.8))*0.18;\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 5. 2:17 Euphoria Peak: deep starry luminous prism silk (rich dark contrast!) */
static const char *SHADER_PRISM =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=(uv-0.5)*vec2(u_res.x/u_res.y,1.0)*2.0;\n"
    "  float a=atan(p.y,p.x)+u_time*0.35;\n"
    "  float seg=1.0471975;\n"
    "  a=abs(mod(a,seg)-seg*0.5);\n"
    "  float r=length(p);\n"
    "  vec2 q=vec2(cos(a),sin(a))*r;\n"
    "  float v=sin(q.x*9.0-u_time*3.8)+cos(q.y*9.0+u_time*3.2);\n"
    "  float ribbon=exp(-abs(v)*5.5);\n"
    "  vec3 pink=vec3(0.96,0.48,0.74);\n"
    "  vec3 cyan=vec3(0.28,0.86,1.0);\n"
    "  vec3 col=vec3(0.025,0.018,0.048);\n"
    "  col+=mix(pink,cyan,0.5+0.5*sin(r*3.0-u_time*2.0))*ribbon*(0.28+u_bass*0.48);\n"
    "  col+=vec3(0.85,0.72,0.98)*exp(-r*3.2)*(0.18+u_bass*0.32);\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* ==================== Raw Lyrics & WannaCry Assets (Zero Slop) ==================== */

typedef struct {
    int ms;
    const char *nick;
    const char *color;
    const char *line;
    const char *overlay_text; /* crisp borderless kinetic overlay (or NULL) */
    bool trigger_id;
} cue_t;

static const cue_t CUES[] = {
    {      0, "*",          "#8be9fd", "connected to #ordinateur (irc.catmod.ing:6697)", NULL, false },
    {   2000, "ordinateur", "#f5a9b8", "06 // fuck mon ordinateur", "MON ORDINATEUR", false },
    {   5100, "ordinateur", "#05d9e8", "i love my computer", NULL, false },
    {   6900, "ordinateur", "#5bcefa", "j'ai envie de f***...", NULL, false },
    {  10400, "ordinateur", "#f5a9b8", "qu'est-ce que tu veux ecouter ?", "PAR COEUR", false },

    {  13750, "kitty",      "#f5a9b8", "j'ai envie de f*** mon ordinateur", NULL, false },
    {  17200, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    {  20650, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  24100, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    {  27550, "kitty",      "#f5a9b8", "j'ai envie de f*** mon ordinateur", NULL, false },
    {  31000, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    {  34500, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  37900, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    {  41150, "*",          "#ff5555", "Wana Decrypt0r attached to /dev/dom0", "MON ORDINATEUR", false },
    {  44600, "ordinateur", "#ff2a6d", "personne d'autre ne me connait par coeur", "PAR COEUR", false },
    {  48050, "kitty",      "#f5a9b8", "mon ordinateur", "MON ORDINATEUR", false },
    {  54900, "ordinateur", "#05d9e8", "i love my computer", NULL, false },
    {  61800, "ordinateur", "#f5a9b8", "all my friends are inside it", "ALL MY FRIENDS ARE INSIDE IT", false },

    {  68550, "kitty",      "#f5a9b8", "j'ai envie de f*** mon ordinateur", NULL, false },
    {  72000, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    {  75500, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  78950, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    {  82350, "ordinateur", "#ff2a6d", "j'ai envie de -- j'ai envie de --", "MON ORDINATEUR", false },
    {  96150, "*",          "#ff5555", "lp0: spooling coeur.ps (999 pages)", "PAR COEUR", false },
    { 109900, "ordinateur", "#ff2a6d", "mon ordi / mon ordi / mon ordi", "MON ORDINATEUR", false },

    { 121800, "ordinateur", "#ffffff", "ca va ?", NULL, false },

    { 123450, "ordinateur", "#ff2a6d", "mon ordinateur", "MON ORDINATEUR", false },
    { 126900, "ordinateur", "#05d9e8", "car personne d'autre ne me connait par coeur", "PAR COEUR", false },
    { 130350, "kitty",      "#f5a9b8", "i love my computer", NULL, false },
    { 137250, "ordinateur", "#f5a9b8", "all my friends are inside it", "ALL MY FRIENDS ARE INSIDE IT", false },

    { 150900, "kitty",      "#f5a9b8", "j'ai envie de f*** mon ordinateur", NULL, false },
    { 154350, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    { 157800, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    { 161250, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },
    { 164700, "kitty",      "#f5a9b8", "j'ai envie de f*** mon ordinateur", NULL, false },
    { 168150, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    { 171600, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    { 175050, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    { 177700, "ordinateur", "#f5a9b8", "j'ai envie de f***...", NULL, false },
    { 182600, "ordinateur", "#ffffff", "qu'est-ce que tu veux ecouter ?", NULL, false },
};
static const int NUM_CUES = (int)(sizeof(CUES) / sizeof(CUES[0]));

static const char *WCRY_FILES[] = {
    "/home/kitty/.heart.COEUR",
    "/dom/shader/frag.glsl.WNCRY",
    "/etc/hostname.COEUR",
    "/dev/dom0.LOCK",
    "/var/spool/cups/coeur.ps.WNCRY",
    "/home/kitty/.ssh/known_hosts.WNCRY",
    "/etc/nix/nix.conf.WNCRY",
    "/proc/self/mem.COEUR",
};
static const int NUM_WCRY_FILES = (int)(sizeof(WCRY_FILES) / sizeof(WCRY_FILES[0]));

static const char *DVD_COLORS[] = {
    "#ff2a6d", "#5bcefa", "#f5a9b8", "#50fa7b", "#bd93f9", "#ffeb7a",
};
static const int NUM_DVD_COLORS = 6;

static const char *TRAIL_TITLES[] = {
    "ordinateur", "coeur.exe", "il sait", "/dev/dom0", "lp0", "0x06",
};
static const char *TRAIL_TEXTS[] = {
    "mon ordinateur",
    "par coeur",
    "il sait",
    "personne d'autre",
    "/home/kitty/.heart.COEUR",
    "lp0 on fire",
    "whoami: kitty",
    "ca va ?",
};

/* Authentic RV64GC Linux 6.18.68 dmesg escalation for Act 7 & Act 8 (1:22 -> 2:01.80) */
typedef struct {
    int level; /* 0 = info, 1 = warn, 2 = panic/err */
    const char *subsys;
    const char *msg;
} dmesg_entry_t;

static const dmesg_entry_t DMESG_SCRIPT[] = {
    { 0, "virtio_dom virtio1:", "attached /dev/dom0 (pid 42, client=1)" },
    { 0, "ordinateur:",         "j'ai envie de -- j'ai envie de --" },
    { 0, "ttyS0:",              "whoami=kitty hostname=catmod.ing" },
    { 0, "clint:",              "138.0 bpm timer locked (434782 us)" },
    { 0, "ordinateur:",         "car personne d'autre ne me connait par coeur" },
    { 0, "virtiofs /dom:",      "mounted rw,noatime (domfs 0x444f)" },
    { 0, "ordinateur:",         "comment je m'appelle -- il sait" },
    { 0, "lp0:",                "job 409 queued: coeur.ps (999 pages)" },
    { 1, "lp0:",                "on fire (magenta toner 0%)" },
    { 0, "ordinateur:",         "et personne d'autre ne peut avoir mon coeur" },
    { 1, "virtio_dom:",         "rx ring 92% full, deferring barriers" },
    { 0, "ordinateur:",         "mon ordi -- mon ordinateur" },
    { 1, "coeur:",              "encrypted /home/kitty/.heart.COEUR" },
    { 1, "coeur:",              "encrypted /dom/shader/frag.glsl.WNCRY" },
    { 1, "sched:",              "RT throttling activated on cpu0" },
    { 0, "ordinateur:",         "personne d'autre -- personne d'autre" },
    { 1, "virtio_dom:",         "EAGAIN: /dev/dom0 busy" },
    { 1, "coeur:",              "encrypted /etc/hostname.COEUR" },
    { 1, "lp0:",                "spooler overflow (page 666/999)" },
    { 1, "ordinateur:",         "j'ai envie de f*** mon ordinateur" },
    { 2, "watchdog:",           "BUG: soft lockup - CPU#0 stuck for 22s! [fmo:42]" },
    { 2, "kernel:",             "Modules linked in: virtio_dom coeur_wncry domfs" },
    { 2, "kernel:",             "CPU: 0 UID: 0 PID: 42 Comm: fmo Tainted: G        O  6.18.68-rv64gc" },
    { 2, "kernel:",             "epc : mon_ordinateur+0x06/0x138" },
    { 2, "kernel:",             " ra : par_coeur_irq+0x2a/0x60" },
    { 2, "kernel:",             " sp : ffffffff8001df00 gp : ffffffff8024a000 tp : ffffffd801020000" },
    { 2, "kernel:",             " s0 : ffffffd801444f00 s1 : 0000000000000138 a0 : 0000000000000006" },
    { 2, "kernel:",             "status: 0000000200000120 badaddr: 0000000000000006 cause: 000000000000000f" },
    { 2, "kernel:",             "Call Trace:" },
    { 2, "kernel:",             " [<ffffffff80004210>] mon_ordinateur+0x06/0x138" },
    { 2, "kernel:",             " [<ffffffff800088a4>] par_coeur_irq+0x2a/0x60" },
    { 2, "kernel:",             " [<ffffffff8000c0e0>] il_sait_whoami+0x00/0x14" },
    { 2, "kernel:",             " [<ffffffff80010409>] virtio_dom_tx_kick+0x44/0x90" },
    { 2, "kernel:",             " [<ffffffff80012f10>] personne_d_autre+0x18/0x40" },
    { 2, "kernel:",             "Kernel panic - not syncing: personne d'autre ne peut avoir mon coeur" },
    { 2, "kernel:",             "---[ end Kernel panic - not syncing: mon ordinateur ]---" },
};
static const int NUM_DMESG_SCRIPT = (int)(sizeof(DMESG_SCRIPT) / sizeof(DMESG_SCRIPT[0]));

/* ==================== Bodies (Only MV Windows — Built-In Desktop Hidden!) ==================== */

#define BODY_STAGE 0
#define BODY_IRC   1
#define BODY_HEART 2
#define BODY_WCRY  3
#define BODY_CUPS  4
#define BODY_ID    5
#define BODY_DMESG 6
#define BODY_SLSK  7
#define BODY_GMAIL 8
#define BODY_NOTE  9
#define NUM_BODIES 10

static const char *BODY_IDS[NUM_BODIES] = {
    "fmo-stage", "fmo-irc", "fmo-heart", "fmo-wcry", "fmo-cups", "fmo-id", "fmo-dmesg", "fmo-slsk", "fmo-gmail", "fmo-note",
};

typedef struct {
    float base_x, base_y;
    float w, h;
    float px, py;
    float vx, vy;
    float rot;
    float scale;
    int color_idx;
} body_t;

typedef struct {
    char ts[16];
    const char *nick;
    const char *color;
    const char *text;
} irc_msg_t;

typedef struct {
    char ts[20];
    int level;
    const char *subsys;
    const char *msg;
} dmesg_line_t;

typedef struct {
    int vp_w, vp_h;
    int cur_ms, dur_ms;
    int bass, mid, high, peak;
    bool paused, ended;

    int act;
    int cue_idx;
    int last_beat;
    int last_hb;
    int id_until_ms;
    int overlay_until_ms;
    const char *overlay_text;
    bool overlay_open;
    int banner_idx;

    int trail_step;
    int pop_mask;

    int wcry_count;
    int wcry_file_idx;
    int cups_page;

    irc_msg_t irc[MAX_IRC_LINES];
    int irc_n;

    dmesg_line_t dmesg[MAX_DMESG_LINES];
    int dmesg_n;
    int dmesg_script_idx;

    bool stage_open;
    bool irc_open;
    bool heart_open;
    bool wcry_open;
    bool cups_open;
    bool id_open;
    bool dmesg_open;
    bool slsk_open;
    bool gmail_open;
    bool note_open;
    bool silence_open;
    bool end_open;
    int last_type_len;

    float kick_env;
    float last_stage_scale;
    body_t bodies[NUM_BODIES];
    uint64_t last_motion_ms;
    uint64_t last_stage_cv_ms;
    uint64_t last_heart_cv_ms;
    int last_disp_sec;
} mv_t;

static char g_jbuf[JBUF_CAP];
static uint8_t g_dbuf[40960];
static uint8_t g_stage_fb[STAGE_W * STAGE_H];
static uint8_t g_heart_fb[HEART_W * HEART_H];
static uint16_t g_zbuf[STAGE_W * STAGE_H];
static uint8_t g_palette_rgb[256 * 3];
static bool g_palette_ready = false;

static int act_for_ms(int ms) {
    if (ms < 13750)  return 1;  /* intro: solo CRT */
    if (ms < 27550)  return 2;  /* verse 1a: 2-col editorial (CRT + KiwiIRC) */
    if (ms < 41150)  return 3;  /* verse 1b: 3-piece editorial (+ par_coeur.exe) */
    if (ms < 54900)  return 4;  /* chorus 1: symmetrical Wana Decrypt0r hero altar */
    if (ms < 68550)  return 5;  /* post-chorus 1: pure 4-window DVD screensaver bounce */
    if (ms < 82350)  return 6;  /* verse 2: calm 2-col eye of the storm */
    if (ms < 109900) return 7;  /* stutter build: geometric Win95 solitaire trail */
    if (ms < 121800) return 8;  /* accelerando: double-time solitaire trail */
    if (ms < 123450) return 9;  /* dead silence blackout ("ca va ? _") */
    if (ms < 137250) return 10; /* chorus 2: 5-window high-speed DVD bounce climax */
    if (ms < 150900) return 11; /* euphoria peak: wide non-overlapping circular orbit */
    if (ms < 177700) return 12; /* final groove: clean 2-col strip-back */
    return 13;                  /* outro */
}

/* ==================== Desktop / Overlay / Window Helpers ==================== */

static void push_shader(int fd, const char *frag, float glitch, bool panic) {
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"desktop\",\"action\":\"shader\",\"glitch\":%.2f,\"calm\":false,\"panic\":%s,\"customFrag\":",
              glitch, panic ? "true" : "false");
    jb_str(&j, frag);
    jb_raw(&j, "}");
    send_jb(fd, &j);
}

static void unmount_id(int fd, const char *id) {
    char buf[128];
    snprintf(buf, sizeof(buf), "{\"op\":\"unmount\",\"id\":\"%s\"}\n", id);
    send_str(fd, buf);
}

static void hide_builtin_desktop(int fd) {
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"xform\",\"items\":["
                 "{\"id\":\"welcome\",\"opacity\":0},{\"id\":\"links\",\"opacity\":0},"
                 "{\"id\":\"terminal\",\"opacity\":0},{\"id\":\"winamp\",\"opacity\":0},"
                 "{\"id\":\"shader\",\"opacity\":0},{\"id\":\"tailscale\",\"opacity\":0}]}\n");
}

static void clear_all_pops(int fd, mv_t *m) {
    for (int i = 0; i < MAX_POPS; i++) {
        if (m->pop_mask & (1 << i)) {
            char pid[32];
            snprintf(pid, sizeof(pid), "fmo-pop-%d", i);
            unmount_id(fd, pid);
        }
    }
    m->pop_mask = 0;
}

static void fmt_mmss(int ms, char *out, size_t cap) {
    if (ms < 0) ms = 0;
    int s = ms / 1000;
    snprintf(out, cap, "%02d:%02d", s / 60, s % 60);
}

static void irc_add(mv_t *m, const char *nick, const char *color, const char *text) {
    if (m->irc_n >= MAX_IRC_LINES) {
        memmove(&m->irc[0], &m->irc[1], sizeof(irc_msg_t) * (MAX_IRC_LINES - 1));
        m->irc_n = MAX_IRC_LINES - 1;
    }
    irc_msg_t *it = &m->irc[m->irc_n++];
    fmt_mmss(m->cur_ms, it->ts, sizeof(it->ts));
    it->nick = nick;
    it->color = color;
    it->text = text;
}

static void init_body(mv_t *m, int idx, float bx, float by, float w, float h, float vx, float vy, int cidx) {
    body_t *b = &m->bodies[idx];
    b->base_x = bx; b->base_y = by;
    b->w = w; b->h = h;
    b->px = bx; b->py = by;
    b->vx = vx; b->vy = vy;
    b->rot = 0.0f;
    b->scale = 1.0f;
    b->color_idx = cidx;
}

static void set_overlay_type(int fd, mv_t *m, const char *txt, int dur_ms) {
    if (!txt) {
        if (m->overlay_open) {
            unmount_id(fd, "fmo-type");
            m->overlay_open = false;
            m->overlay_text = NULL;
        }
        return;
    }
    m->overlay_text = txt;
    m->overlay_open = true;
    m->overlay_until_ms = m->cur_ms + dur_ms;

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-type\",\"target\":\"overlay\",\"x\":0,\"y\":18,\"width\":%d,"
                  "\"tree\":{\"t\":\"div\",\"p\":{\"style\":{\"width\":\"100vw\",\"textAlign\":\"center\",\"fontSize\":\"clamp(1.6rem,3.6vw,3.1rem)\",\"fontWeight\":\"800\",\"letterSpacing\":\"0.14em\",\"color\":\"#ffffff\",\"textShadow\":\"-3px 0 #5bcefa, 3px 0 #ff2a6d, 0 0 28px rgba(255,42,109,0.55)\",\"pointerEvents\":\"none\",\"userSelect\":\"none\"}},\"c\":[",
              m->vp_w);
    jb_str(&j, txt);
    jb_raw(&j, "]}}");
    send_jb(fd, &j);
}

/* Every single "i love my computer" vocal hit across the full track (exact 16-beat grid!) */
static const int BANNER_STARTS_MS[] = {
      5100, /* 0:05.10 — intro */
     46250, /* 0:46.25 — chorus 1a */
     53110, /* 0:53.11 — chorus 1b */
     59970, /* 0:59.97 — post-chorus 1a (dvd) */
     66830, /* 1:06.83 — post-chorus 1b (dvd) */
    128300, /* 2:08.30 — chorus 2a (dvd climax) */
    135160, /* 2:15.16 — chorus 2b */
    142020, /* 2:22.02 — euphoria peak a */
    148880, /* 2:28.88 — euphoria peak b */
};
static const int NUM_BANNERS = (int)(sizeof(BANNER_STARTS_MS) / sizeof(BANNER_STARTS_MS[0]));
#define BANNER_DUR_MS 1350

static int banner_idx_for_ms(int ms) {
    for (int i = 0; i < NUM_BANNERS; i++) {
        if (ms >= BANNER_STARTS_MS[i] && ms < BANNER_STARTS_MS[i] + BANNER_DUR_MS) {
            return i;
        }
    }
    return -1;
}

static void set_computer_banner(int fd, mv_t *m, int idx) {
    if (idx < 0) {
        if (m->banner_idx >= 0) {
            unmount_id(fd, "fmo-banner");
            m->banner_idx = -1;
        }
        return;
    }
    if (m->banner_idx == idx) return;
    if (m->banner_idx >= 0) {
        unmount_id(fd, "fmo-banner");
    }
    /* Clear top overlay text so the full-screen banner owns the stage cleanly */
    if (m->overlay_open) set_overlay_type(fd, m, NULL, 0);
    m->banner_idx = idx;
    m->kick_env = 1.0f;

    const char *tilt = (idx & 1) ? "2.2deg" : "-2.2deg";
    const char *top_col = (idx & 1) ? "#5bcefa" : "#ff2a6d";
    const char *bot_col = (idx & 1) ? "#ff2a6d" : "#5bcefa";

    char css[2048];
    snprintf(css, sizeof(css),
        "@keyframes fmoBnIn%d{"
        "0%%{opacity:0;transform:rotate(%s) scaleY(0.06) scaleX(1.12)}"
        "9%%{opacity:1;transform:rotate(%s) scaleY(1.08) scaleX(1.0)}"
        "17%%{opacity:1;transform:rotate(%s) scaleY(1.0) scaleX(1.0)}"
        "84%%{opacity:1;transform:rotate(%s) scaleY(1.0) scaleX(1.0)}"
        "100%%{opacity:0;transform:rotate(%s) scaleY(0.04) scaleX(1.06)}"
        "}"
        "@keyframes fmoBnTxt%d{"
        "0%%{letter-spacing:0.32em;text-shadow:-12px 0 #5bcefa,12px 0 #ff2a6d,0 0 32px rgba(255,42,109,0.9)}"
        "14%%{letter-spacing:0.11em;text-shadow:-4px 0 #5bcefa,4px 0 #ff2a6d,0 0 26px rgba(255,42,109,0.75)}"
        "100%%{letter-spacing:0.13em;text-shadow:-4px 0 #5bcefa,4px 0 #ff2a6d,0 0 26px rgba(255,42,109,0.75)}"
        "}"
        ".fmo-bn-wrap{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;overflow:hidden}"
        ".fmo-bn{width:108vw;padding:16px 12px;background:repeating-linear-gradient(0deg,rgba(255,255,255,0.04) 0px,rgba(255,255,255,0.04) 1px,transparent 1px,transparent 3px),linear-gradient(90deg,rgba(8,5,14,0.94) 0%%,rgba(28,6,22,0.96) 50%%,rgba(8,5,14,0.94) 100%%);border-top:2px solid %s;border-bottom:2px solid %s;box-shadow:0 0 36px rgba(255,42,109,0.55),0 0 72px rgba(91,206,250,0.28);transform-origin:center center;animation:fmoBnIn%d 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
        ".fmo-bn-txt{font-size:clamp(1.15rem,5.2vw,5.2rem);font-weight:900;line-height:1.05;color:#ffffff;text-align:center;white-space:nowrap;user-select:none;animation:fmoBnTxt%d 1.32s ease-out forwards}",
        idx, tilt, tilt, tilt, tilt, tilt, idx, top_col, bot_col, idx, idx);

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, css);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"fmo-bn-wrap\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"fmo-bn\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"fmo-bn-txt\"},\"c\":[\"I LOVE MY COMPUTER\"]}"
               "]}]}}");
    send_jb(fd, &j);
}

/* ==================== Window Mounts ==================== */

static void render_stage_window(int fd, mv_t *m, bool include_geom) {
    if (!m->stage_open) return;
    double pct = clamp_f((float)(100.0 * (double)m->cur_ms / (double)TRACK_DUR_MS), 0.0f, 100.0f);
    char tcur[16], ttot[16];
    fmt_mmss(m->cur_ms, tcur, sizeof(tcur));
    fmt_mmss(TRACK_DUR_MS, ttot, sizeof(ttot));

    const char *accent = (m->act == 4 || m->act == 5 || m->act == 8 || m->act == 10)
        ? "#ff2a6d"
        : (m->act == 11 ? "#5bcefa" : "#f5a9b8");

    static const char *CSS =
        ".fm-root{display:flex;flex-direction:column;height:100%;min-height:0;background:#07060c;color:#e8e6f2;font-size:0.7rem;user-select:none;overflow:hidden}"
        ".fm-stage{flex:1;min-height:0;display:flex;align-items:center;justify-content:center;background:#050408;overflow:hidden}"
        ".fm-cv{width:100%;height:100%;object-fit:contain;display:block;image-rendering:pixelated}"
        ".fm-scrub{height:10px;background:#100d18;border-top:1px solid #2a2238;border-bottom:1px solid #2a2238;cursor:pointer;flex-shrink:0}"
        ".fm-fill{height:100%;pointer-events:none}"
        ".fm-bar{display:flex;flex-wrap:wrap;align-items:center;justify-content:space-between;gap:5px;padding:4px 8px;background:#0d0b14;flex-shrink:0}"
        ".fm-btns{display:flex;flex-wrap:wrap;gap:4px}"
        ".fm-btn{background:#181424;border:1px solid #352b4a;color:#e6e2f4;padding:2px 7px;font-family:inherit;font-size:0.66rem;cursor:pointer}"
        ".fm-btn:hover{border-color:#ff2a6d;color:#fff}"
        ".fm-meta{font-size:0.64rem;color:#9a92b0;white-space:nowrap;font-variant-numeric:tabular-nums}"
        ".fm-meta b{color:#f5a9b8;font-weight:600}";

    body_t *sb = &m->bodies[BODY_STAGE];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-stage\",\"flush\":true,\"resizable\":true,\"minWidth\":340,\"minHeight\":240,\"title\":\"06\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d,\"height\":%d",
                  (int)sb->base_x, (int)sb->base_y, (int)sb->w, (int)sb->h);
    }
    jb_printf(&j, ",\"borderColor\":\"%s\",\"background\":\"#07060c\",\"headerBg\":\"#180d1a\",\"headerBorder\":\"%s\",\"headerColor\":\"#ffe4ee\",\"css\":", accent, accent);
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"fm-root\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"fm-stage\"},\"c\":[{\"t\":\"canvas\",\"k\":\"fmo-cv\",\"p\":{\"data-canvas-id\":\"%s\",\"width\":%d,\"height\":%d,\"className\":\"fm-cv\"}}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"fm-scrub\",\"onClick\":\"fmo:seek\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"fm-fill\",\"style\":{\"width\":\"%.2f%%\",\"background\":\"%s\"}}}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"fm-bar\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"fm-btns\"},\"c\":["
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:toggle\"},\"c\":[\"%s\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:jump:40500\"},\"c\":[\"drop\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:jump:54900\"},\"c\":[\"dvd\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:jump:82350\"},\"c\":[\"dmesg\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:jump:119500\"},\"c\":[\"fakeout\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:jump:0\"},\"c\":[\"00:00\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fm-btn\",\"onClick\":\"fmo:stop\"},\"c\":[\"stop\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"fm-meta\"},\"c\":[{\"t\":\"b\",\"c\":[\"%s\"]},\" / %s\"]}"
                  "]}]}}",
              STAGE_CV_ID, STAGE_W, STAGE_H,
              pct, accent,
              m->paused ? "play" : "pause",
              tcur, ttot);
    send_jb(fd, &j);
}

static void render_irc_window(int fd, mv_t *m, bool include_geom) {
    if (!m->irc_open) return;
    static const char *CSS =
        ".ki-r{display:grid;grid-template-columns:104px minmax(0,1fr);height:252px;background:#14171c;color:#d6dce4;font-size:0.68rem;overflow:hidden}"
        ".ki-sb{background:#0e1014;border-right:1px solid #262b33;padding:6px 0;display:flex;flex-direction:column;gap:2px}"
        ".ki-srv{padding:2px 8px 6px;font-size:0.6rem;color:#748092;border-bottom:1px solid #22272f;margin-bottom:4px}"
        ".ki-ch{padding:3px 8px;color:#8c98aa;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".ki-ch.on{background:#1f2c3c;color:#fff;border-left:2px solid #f5a9b8}"
        ".ki-main{display:grid;grid-template-rows:24px minmax(0,1fr) 26px;min-width:0;min-height:0}"
        ".ki-top{background:#111419;border-bottom:1px solid #262b33;padding:4px 8px;color:#8c98aa;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;font-size:0.64rem}"
        ".ki-log{overflow-y:auto;padding:6px 8px;display:flex;flex-direction:column-reverse;gap:4px;min-height:0}"
        ".ki-ln{line-height:1.38;word-break:break-word}"
        ".ki-ts{color:#5e6978;margin-right:5px;font-size:0.6rem}"
        ".ki-nk{font-weight:700;margin-right:5px}"
        ".ki-in{background:#0d1014;border-top:1px solid #262b33;padding:4px 8px;color:#6c7888;font-size:0.64rem;display:flex;align-items:center}";

    body_t *ib = &m->bodies[BODY_IRC];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-irc\",\"flush\":true,\"title\":\"KiwiIRC // #ordinateur\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)ib->base_x, (int)ib->base_y, (int)ib->w);
    }
    jb_raw(&j, ",\"borderColor\":\"#5bcefa\",\"background\":\"#14171c\",\"headerBg\":\"#0e1014\",\"headerBorder\":\"#262b33\",\"headerColor\":\"#d6dce4\",\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"ki-r\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-sb\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-srv\"},\"c\":[\"irc.catmod.ing\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-ch on\"},\"c\":[\"#ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-ch\"},\"c\":[\"#t4t-net\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-ch\"},\"c\":[\"ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-ch\"},\"c\":[\"kitty\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-main\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-top\"},\"c\":[\"#ordinateur · kitty, ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"ki-log\"},\"c\":[");
    for (int i = m->irc_n - 1; i >= 0; i--) {
        const irc_msg_t *ln = &m->irc[i];
        if (i != m->irc_n - 1) jb_raw(&j, ",");
        jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"ki-ln\"},\"c\":["
                   "{\"t\":\"span\",\"p\":{\"className\":\"ki-ts\"},\"c\":[");
        jb_str(&j, ln->ts);
        jb_printf(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"ki-nk\",\"style\":{\"color\":\"%s\"}},\"c\":[", ln->color);
        jb_str(&j, ln->nick);
        jb_raw(&j, "]},");
        jb_str(&j, ln->text);
        jb_raw(&j, "]}");
    }
    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"ki-in\"},\"c\":[\"kitty > _\"]}]}]}}");
    send_jb(fd, &j);
}

static void get_typed_lyric(const mv_t *m, char *out, size_t cap, int *out_col) {
    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    int full_len = (int)strlen(cur->line);
    int elapsed = m->cur_ms - cur->ms;
    int n = (elapsed < 0) ? 1 : clamp_int(elapsed / 52 + 1, 1, full_len);
    if (n > (int)cap - 4) n = (int)cap - 4;
    memcpy(out, cur->line, (size_t)n);
    out[n] = '|';
    out[n + 1] = '\0';
    if (out_col) *out_col = n + 1;
}

static void render_wcry_window(int fd, mv_t *m, bool include_geom) {
    if (!m->wcry_open) return;
    int left_s = (TRACK_DUR_MS - m->cur_ms) / 1000;
    if (left_s < 0) left_s = 0;
    char tmr1[24], tmr2[24];
    snprintf(tmr1, sizeof(tmr1), "02:23:%02d:%02d", left_s / 60, left_s % 60);
    snprintf(tmr2, sizeof(tmr2), "06:23:%02d:%02d", left_s / 60, left_s % 60);

    int bar_pct = clamp_int((m->cur_ms * 100) / TRACK_DUR_MS, 4, 100);
    const char *f0 = WCRY_FILES[(m->wcry_file_idx + 0) % NUM_WCRY_FILES];
    const char *f1 = WCRY_FILES[(m->wcry_file_idx + 1) % NUM_WCRY_FILES];

    static const char *CSS =
        ".wc-w{background:#8b0c0c;color:#fff;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.66rem;border:1px solid #444;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".wc-tb{background:#fff;color:#111;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:7px;border-bottom:1px solid #c8c8c8;font-size:0.64rem}"
        ".wc-tl{display:flex;align-items:center;gap:6px;white-space:nowrap;overflow:hidden}"
        ".wc-cap{display:flex;height:100%}"
        ".wc-cb{width:28px;display:flex;align-items:center;justify-content:center;color:#222;font-size:0.68rem}"
        ".wc-cb.x:hover{background:#e81123;color:#fff}"
        ".wc-in{display:grid;grid-template-columns:138px minmax(0,1fr);gap:8px;padding:8px}"
        ".wc-l{display:flex;flex-direction:column;gap:7px;align-items:center}"
        ".wc-ico{width:64px;height:64px;border-radius:8px;background:#5e0808;border:1px solid #b83a3a;display:flex;align-items:center;justify-content:center}"
        ".wc-box{width:100%;border:1px solid #d28a8a;background:#6b0a0a;padding:5px 4px;display:flex;flex-direction:column;gap:3px;text-align:center}"
        ".wc-lbl{font-size:0.57rem;color:#ffd9d9;line-height:1.15}"
        ".wc-tm{font-family:Consolas,'Courier New',monospace;font-size:0.78rem;font-weight:700;color:#ffe97a;font-variant-numeric:tabular-nums}"
        ".wc-tr{height:6px;background:#260404;border:1px solid #a24242}"
        ".wc-fl{height:100%;background:linear-gradient(90deg,#39c24a,#e6d438,#e03131)}"
        ".wc-r{display:flex;flex-direction:column;gap:6px;min-width:0}"
        ".wc-top{display:flex;align-items:center;justify-content:space-between;gap:6px}"
        ".wc-ti{font-size:0.84rem;font-weight:700;color:#fff}"
        ".wc-lang{background:#f0f0f0;color:#111;border:1px solid #888;padding:1px 6px;font-size:0.59rem}"
        ".wc-docw{display:flex;background:#fff;color:#111;border:2px inset #b0b0b0;height:112px;overflow:hidden}"
        ".wc-doc{flex:1;padding:6px 7px;font-size:0.61rem;line-height:1.36;overflow:hidden}"
        ".wc-dh{font-weight:700;color:#111;font-size:0.66rem;margin-bottom:2px}"
        ".wc-dp{margin:0 0 5px;color:#222}"
        ".wc-df{font-family:Consolas,monospace;font-size:0.56rem;color:#8b0c0c;background:#f7ecec;padding:2px 4px;border:1px solid #e2c4c4}"
        ".wc-sb{width:13px;background:#f0f0f0;border-left:1px solid #d4d4d4;display:flex;flex-direction:column;justify-content:space-between;align-items:center;padding:1px 0;color:#555;font-size:0.48rem}"
        ".wc-sbt{width:9px;height:38px;background:#c4c4c4}"
        ".wc-btc{display:flex;align-items:center;gap:4px;border:1px solid #d28a8a;background:#6b0a0a;padding:4px 6px;font-size:0.59rem}"
        ".wc-addr{flex:1;background:#fff;color:#111;border:1px inset #aaa;padding:2px 5px;font-family:Consolas,monospace;font-size:0.58rem;overflow:hidden;text-overflow:ellipsis;white-space:nowrap}"
        ".wc-bt{background:#e1e1e1;color:#111;border-top:1px solid #fff;border-left:1px solid #fff;border-right:1px solid #666;border-bottom:1px solid #666;padding:3px 10px;font-weight:700;font-size:0.63rem;text-align:center}"
        ".wc-acts{display:grid;grid-template-columns:1fr 1fr;gap:8px}";

    char files_ln[220];
    snprintf(files_ln, sizeof(files_ln), "%s · %s (%d files)", f0, f1, m->wcry_count);

    body_t *wb = &m->bodies[BODY_WCRY];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-wcry\",\"flush\":true,\"frameless\":true,\"title\":\"Wana Decrypt0r 2.0\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)wb->base_x, (int)wb->base_y, (int)wb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"wc-w\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-tb os-drag\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-tl\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":13,\"height\":13,\"viewBox\":\"0 0 16 16\"},\"c\":["
                  "{\"t\":\"rect\",\"p\":{\"x\":3,\"y\":7,\"width\":10,\"height\":8,\"rx\":1,\"fill\":\"#b81414\"}},"
                  "{\"t\":\"path\",\"p\":{\"d\":\"M5 7V5a3 3 0 0 1 6 0v2\",\"fill\":\"none\",\"stroke\":\"#b81414\",\"stroke-width\":2}}"
                  "]},\"Wana Decrypt0r 2.0\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-cap\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"wc-cb\"},\"c\":[\"-\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"wc-cb\"},\"c\":[\"[]\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"wc-cb x\"},\"c\":[\"x\"]}"
                  "]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-in\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-l\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-ico\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":38,\"height\":38,\"viewBox\":\"0 0 24 24\"},\"c\":["
                  "{\"t\":\"rect\",\"p\":{\"x\":4,\"y\":10,\"width\":16,\"height\":11,\"rx\":2,\"fill\":\"#ffffff\"}},"
                  "{\"t\":\"path\",\"p\":{\"d\":\"M7 10V7a5 5 0 0 1 10 0v3\",\"fill\":\"none\",\"stroke\":\"#ffffff\",\"stroke-width\":2.6}},"
                  "{\"t\":\"circle\",\"p\":{\"cx\":12,\"cy\":15,\"r\":1.6,\"fill\":\"#8b0c0c\"}},"
                  "{\"t\":\"rect\",\"p\":{\"x\":11.2,\"y\":15.5,\"width\":1.6,\"height\":3.2,\"fill\":\"#8b0c0c\"}}"
                  "]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-box\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-lbl\"},\"c\":[\"Payment will be raised on\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-tm\"},\"c\":[\"%s\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-tr\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"wc-fl\",\"style\":{\"width\":\"%d%%\"}}}]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-box\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-lbl\"},\"c\":[\"Your files will be lost on\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-tm\"},\"c\":[\"%s\"]}"
                  "]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-r\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-top\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-ti\"},\"c\":[\"Ooops, your important files are encrypted!\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"wc-lang\"},\"c\":[\"English v\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-docw\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-doc\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-dh\"},\"c\":[\"What Happened to My Computer?\"]},"
                  "{\"t\":\"p\",\"p\":{\"className\":\"wc-dp\"},\"c\":[\"Your important files are encrypted over /dev/dom0. Nobody else knows me by heart (par coeur).\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-dh\"},\"c\":[\"Can I Recover My Files?\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-df\"},\"c\":[",
              tmr1, bar_pct, tmr2);
    jb_str(&j, files_ln);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"wc-sb\"},\"c\":[\"^\",{\"t\":\"div\",\"p\":{\"className\":\"wc-sbt\"}},\"v\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-btc\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"BTC:\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-addr\"},\"c\":[\"catmod1qparcoeurxrv64gc06ordinateur\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Copy\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-acts\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Check Payment\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Decrypt\"]}"
               "]}"
               "]}]}]}}");
    send_jb(fd, &j);
}

static void render_cups_window(int fd, mv_t *m, bool include_geom) {
    if (!m->cups_open) return;
    static const char *CSS =
        ".cp-r{background:#eef1f4;color:#1b222a;padding:7px 9px;font-size:0.66rem;display:flex;flex-direction:column;gap:5px}"
        ".cp-hd{display:flex;justify-content:space-between;border-bottom:1px solid #b8c2cc;padding-bottom:4px;font-weight:700}"
        ".cp-tr{height:8px;background:#d6dde4;border:1px solid #9aa6b2}"
        ".cp-fl{height:100%;background:#d62255}"
        ".cp-tb{display:flex;justify-content:space-between;font-size:0.62rem;color:#4a5562}";

    int pct = clamp_int((m->cups_page * 100) / 999, 1, 100);
    body_t *cb = &m->bodies[BODY_CUPS];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-cups\",\"flush\":true,\"title\":\"CUPS 2.4.11 // lp0\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)cb->base_x, (int)cb->base_y, (int)cb->w);
    }
    jb_raw(&j, ",\"borderColor\":\"#b8c2cc\",\"background\":\"#eef1f4\",\"headerBg\":\"#2c3846\",\"headerBorder\":\"#1e2732\",\"headerColor\":\"#eef1f4\",\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"cp-r\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"cp-hd\"},\"c\":[{\"t\":\"span\",\"c\":[\"lp0: coeur.ps\"]},{\"t\":\"span\",\"c\":[\"%d / 999\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"cp-tr\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"cp-fl\",\"style\":{\"width\":\"%d%%\"}}}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"cp-tb\"},\"c\":[{\"t\":\"span\",\"c\":[\"uid=0 · magenta 0%%\"]},{\"t\":\"span\",\"c\":[\"printing\"]}]}"
                  "]}}",
              m->cups_page, pct);
    send_jb(fd, &j);
}

static void render_heart_window(int fd, mv_t *m, bool include_geom) {
    if (!m->heart_open) return;
    body_t *hb = &m->bodies[BODY_HEART];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-heart\",\"flush\":true,\"title\":\"par_coeur.exe\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)hb->base_x, (int)hb->base_y, (int)hb->w);
    }
    jb_printf(&j, ",\"borderColor\":\"#5bcefa\",\"background\":\"#070812\",\"headerBg\":\"#0e1b2a\",\"headerBorder\":\"#5bcefa\",\"headerColor\":\"#d6f4ff\",\"tree\":{\"t\":\"canvas\",\"k\":\"fh-cv\",\"p\":{\"data-canvas-id\":\"%s\",\"width\":%d,\"height\":%d,\"style\":{\"width\":\"100%%\",\"display\":\"block\",\"imageRendering\":\"pixelated\"}}}}",
              HEART_CV_ID, HEART_W, HEART_H);
    send_jb(fd, &j);
}

static void render_slsk_window(int fd, mv_t *m, bool include_geom) {
    if (!m->slsk_open) return;

    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    int dl_cnt = clamp_int(1 + (m->cue_idx % 8), 1, 9);
    int ks_int = 3810 + ((m->cur_ms / 400) * 97) % 1420;
    int ks_dec = ((m->cur_ms / 200) * 3) % 10;

    /* Match active lyric to the corresponding FLAC row so #0078d7 selection jumps LIVE with the vocals! */
    int active_row = -1; /* -1 = highlight album folder */
    const char *qtab = "ninajirachi  x";
    if (strstr(cur->line, "envie de") != NULL) {
        active_row = 0; qtab = "mon ordinateur  x";
    } else if (strstr(cur->line, "connait par coeur") != NULL) {
        active_row = 1; qtab = "par coeur  x";
    } else if (strstr(cur->line, "appelle") != NULL) {
        active_row = 2; qtab = "il sait  x";
    } else if (strstr(cur->line, "avoir mon coeur") != NULL) {
        active_row = 3; qtab = "mon coeur  x";
    } else if (strstr(cur->line, "love my computer") != NULL || strstr(cur->line, "friends") != NULL) {
        active_row = -1; qtab = "i love my computer  x";
    }

    static const char *CSS =
        ".sq-r{background:#f0f0f0;color:#111;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.62rem;border:1px solid #8c8c8c;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".sq-wbar{background:#fff;color:#111;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:7px;border-bottom:1px solid #e0e0e0;font-size:0.63rem}"
        ".sq-wl{display:flex;align-items:center;gap:6px;white-space:nowrap;overflow:hidden}"
        ".sq-cap{display:flex;height:100%}"
        ".sq-cb{width:28px;display:flex;align-items:center;justify-content:center;color:#222;font-size:0.66rem}"
        ".sq-cb.x:hover{background:#e81123;color:#fff}"
        ".sq-tb{display:flex;align-items:center;gap:8px;padding:3px 6px;background:#f0f0f0;border-bottom:1px solid #d4d4d4;white-space:nowrap;overflow:hidden}"
        ".sq-av{background:#e6e6e6;border:1px solid #adadad;padding:1px 7px;color:#111;font-weight:600;font-size:0.6rem;display:inline-flex;align-items:center;gap:4px}"
        ".sq-ti{color:#222;font-size:0.59rem}"
        ".sq-t1{display:flex;align-items:flex-end;gap:1px;padding:4px 6px 0;background:#f0f0f0}"
        ".sq-tab{padding:2px 7px;background:#e4e4e4;color:#222;border:1px solid #bdbdbd;border-bottom:none;font-size:0.6rem}"
        ".sq-tab.on{background:#fff;color:#000;border-color:#a8a8a8;margin-bottom:-1px;padding-bottom:3px;z-index:1}"
        ".sq-pane{margin:0 5px 5px;padding:5px;background:#fff;border:1px solid #b5b5b5;display:flex;flex-direction:column;gap:4px}"
        ".sq-t2{display:flex;align-items:flex-end;gap:1px;border-bottom:1px solid #c4c4c4}"
        ".sq-t2 .sq-tab{padding:2px 6px;font-size:0.58rem}"
        ".sq-sr{display:flex;align-items:center;gap:4px}"
        ".sq-in{flex:1;background:#fff;border:1px solid #999;padding:2px 5px;color:#111;font-size:0.61rem;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".sq-btn{background:#e6e6e6;border:1px solid #a0a0a0;padding:2px 8px;color:#111;font-size:0.59rem;white-space:nowrap}"
        ".sq-t3{display:flex;align-items:flex-end;border-bottom:1px solid #b8b8b8}"
        ".sq-qtab{padding:2px 7px;background:#fff;border:1px solid #b8b8b8;border-bottom:none;margin-bottom:-1px;font-size:0.59rem;font-weight:600;color:#111}"
        ".sq-treew{display:flex;background:#fff;border:1px solid #b8b8b8;border-top:none}"
        ".sq-tree{flex:1;min-width:0;display:flex;flex-direction:column;font-variant-numeric:tabular-nums}"
        ".sq-scb{width:13px;background:#f0f0f0;border-left:1px solid #d4d4d4;display:flex;flex-direction:column;justify-content:space-between;align-items:center;padding:1px 0;color:#555;font-size:0.46rem}"
        ".sq-sct{width:9px;height:44px;background:#cdcdcd}"
        ".sq-hd,.sq-tr{display:grid;grid-template-columns:72px 24px 36px 104px minmax(0,1fr) 56px 86px;gap:4px;align-items:center;padding:1.5px 5px;font-size:0.58rem;white-space:nowrap}"
        ".sq-hd{background:#f4f4f4;color:#222;border-bottom:1px solid #cfcfcf;padding:2px 5px}"
        ".sq-hd span{border-right:1px solid #d8d8d8;padding-right:3px;overflow:hidden;text-overflow:ellipsis}"
        ".sq-hd span:last-child{border-right:none}"
        ".sq-tr span{overflow:hidden;text-overflow:ellipsis}"
        ".sq-tr.sel{background:#0078d7;color:#fff;font-weight:600}"
        ".sq-sz{text-align:right}"
        ".sq-ft{display:flex;align-items:center;justify-content:flex-end;gap:4px;padding-top:2px;font-size:0.57rem;color:#333}"
        ".sq-fi{width:76px;height:14px;background:#fff;border:1px solid #a8a8a8}";

    body_t *sb = &m->bodies[BODY_SLSK];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-slsk\",\"flush\":true,\"frameless\":true,\"title\":\"SoulseekQt build 2024.2.1 [kitty]\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)sb->base_x, (int)sb->base_y, (int)sb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"sq-r\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-wbar os-drag\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-wl\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":13,\"height\":13,\"viewBox\":\"0 0 16 16\"},\"c\":["
                  "{\"t\":\"path\",\"p\":{\"d\":\"M2 10 L7 3 L10 7 L14 4 L11 12 L6 10 L3 13 Z\",\"fill\":\"#2a62d8\"}}"
                  "]},\"SoulseekQt build 2024.2.1 [kitty]\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-cap\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-cb\"},\"c\":[\"-\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-cb\"},\"c\":[\"[]\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-cb x\"},\"c\":[\"x\"]}"
                  "]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tb\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-av\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":10,\"height\":10,\"viewBox\":\"0 0 16 16\"},\"c\":["
                  "{\"t\":\"path\",\"p\":{\"d\":\"M2 10 L7 3 L10 7 L14 4 L11 12 L6 10 L3 13 Z\",\"fill\":\"#2a62d8\"}}"
                  "]},\"Available\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-ti\"},\"c\":[\"Order by Available [on]\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-ti\"},\"c\":[\"Order by Fastest\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-ti\"},\"c\":[\"Expand Folders [on]\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-ti\"},\"c\":[\"Add to Wishlist\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-t1\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Transfers [%d/0]\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Rooms\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Chat\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab on\"},\"c\":[\"Search\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Users\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Browse\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Options\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-pane\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-t2\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab on\"},\"c\":[\"Manual Searches\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Wish List Searches\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tab\"},\"c\":[\"Received Searches\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-sr\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-in\"},\"c\":[",
              dl_cnt);
    jb_str(&j, cur->line);
    jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"sq-btn\"},\"c\":[\"Search\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"sq-ti\"},\"c\":[\"Search target: All\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"sq-t3\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"sq-qtab\"},\"c\":[");
    jb_str(&j, qtab);
    jb_printf(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"sq-treew\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tree\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-hd\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"User\"]},{\"t\":\"span\",\"c\":[\"Free\"]},{\"t\":\"span\",\"c\":[\"K/s\"]},"
                  "{\"t\":\"span\",\"c\":[\"Folder\"]},{\"t\":\"span\",\"c\":[\"File\"]},{\"t\":\"span\",\"c\":[\"Size\"]},{\"t\":\"span\",\"c\":[\"Attributes\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"v cannelle_p2p\"]},{\"t\":\"span\",\"c\":[\"Y\"]},{\"t\":\"span\",\"c\":[\"%d.%d\"]},"
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"  v\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"[2025] I Love My Computer/...\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"01 j'ai envie de f___ mon ordinateur.flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"38,409,216\"]},{\"t\":\"span\",\"c\":[\"16/44.1, 3m05s\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"02 personne d'autre ne me connait par coeur.flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"31,204,880\"]},{\"t\":\"span\",\"c\":[\"16/44.1, 3m12s\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"03 comment je m'appelle (il sait).flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"28,412,904\"]},{\"t\":\"span\",\"c\":[\"16/44.1, 2m58s\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"04 personne d'autre ne peut avoir mon coeur.flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"34,882,112\"]},{\"t\":\"span\",\"c\":[\"16/44.1, 3m08s\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"v ordinateur\"]},{\"t\":\"span\",\"c\":[\"Y\"]},{\"t\":\"span\",\"c\":[\"9999.9\"]},"
                  "{\"t\":\"span\",\"c\":[\"[2025] par_coeur/...\"]},{\"t\":\"span\",\"c\":[\"06 Fuck Mon Ordinateur.flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"38,409,216\"]},{\"t\":\"span\",\"c\":[\"24/96, 3m05s\"]}"
                  "]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-scb\"},\"c\":[\"^\",{\"t\":\"div\",\"p\":{\"className\":\"sq-sct\"}},\"v\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-ft\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-btn\"},\"c\":[\"Filter Help\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-btn\"},\"c\":[\"-- saved filters v\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-fi\"}},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-btn\"},\"c\":[\"Clear\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-btn\"},\"c\":[\"Save Filter\"]}"
                  "]}"
                  "]}]}}",
              ks_int, ks_dec,
              active_row == -1 ? " sel" : "",
              active_row == 0  ? " sel" : "",
              active_row == 1  ? " sel" : "",
              active_row == 2  ? " sel" : "",
              active_row == 3  ? " sel" : "");
    send_jb(fd, &j);
}

static void render_gmail_window(int fd, mv_t *m, bool include_geom) {
    if (!m->gmail_open) return;

    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    bool replying = (strcmp(cur->nick, "ordinateur") == 0);
    int unread = 138 + m->cue_idx;
    char cur_ts[16];
    fmt_mmss(m->cur_ms, cur_ts, sizeof(cur_ts));

    static const char *CSS =
        ".gm-r{background:#ffffff;color:#202124;font-family:Arial,Roboto,-apple-system,sans-serif;font-size:0.64rem;border:1px solid #888;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".gm-tabs{display:flex;align-items:flex-end;justify-content:space-between;padding:4px 0 0 6px;background:#dee1e6}"
        ".gm-tl{display:flex;align-items:flex-end;gap:2px;min-width:0;overflow:hidden}"
        ".gm-tab{display:inline-flex;align-items:center;gap:5px;padding:4px 9px;background:#cfd4dc;color:#4a4e54;border-radius:7px 7px 0 0;font-size:0.59rem;max-width:196px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".gm-tab.on{background:#ffffff;color:#202124;font-weight:600}"
        ".gm-cap{display:flex;align-self:stretch;margin-top:-4px}"
        ".gm-cb{width:28px;display:flex;align-items:center;justify-content:center;color:#3c4043;font-size:0.65rem}"
        ".gm-cb.x:hover{background:#e81123;color:#fff}"
        ".gm-nav{display:flex;align-items:center;gap:6px;padding:4px 8px;background:#ffffff;border-bottom:1px solid #dadce0}"
        ".gm-ic{display:inline-flex;align-items:center;gap:6px;color:#5f6368}"
        ".gm-url{flex:1;background:#f1f3f4;border-radius:12px;padding:2px 9px;color:#3c4043;font-size:0.6rem;display:flex;align-items:center;gap:5px;white-space:nowrap;overflow:hidden}"
        ".gm-av{background:#d93025;color:#fff;font-size:0.57rem;font-weight:700;padding:2px 6px;border-radius:9px}"
        ".gm-ghd{display:flex;align-items:center;gap:10px;padding:5px 8px;background:#f6f8fc;border-bottom:1px solid #e8eaed}"
        ".gm-logo{display:inline-flex;align-items:center;gap:5px;font-size:0.78rem;font-weight:700;color:#444746}"
        ".gm-sbar{flex:1;background:#eaf1fb;color:#5f6368;border-radius:14px;padding:3px 10px;font-size:0.61rem}"
        ".gm-body{display:grid;grid-template-columns:86px minmax(0,1fr);background:#f6f8fc;min-height:208px}"
        ".gm-sb{padding:6px 5px;display:flex;flex-direction:column;gap:2px;border-right:1px solid #e8eaed}"
        ".gm-cmp{background:#c2e7ff;color:#001d35;font-weight:700;padding:5px 7px;border-radius:12px;text-align:center;margin-bottom:5px;font-size:0.61rem;box-shadow:0 1px 2px rgba(0,0,0,0.12)}"
        ".gm-mi{padding:3px 7px;border-radius:10px;color:#444746;font-size:0.6rem;display:flex;justify-content:space-between}"
        ".gm-mi.on{background:#d3e3fd;color:#041e49;font-weight:700}"
        ".gm-main{display:flex;flex-direction:column;justify-content:space-between;background:#ffffff;min-width:0}"
        ".gm-list{display:flex;flex-direction:column;min-width:0}"
        ".gm-row{display:grid;grid-template-columns:22px 72px minmax(0,1fr) 34px;gap:5px;align-items:center;padding:4px 8px;border-bottom:1px solid #eceff1;font-size:0.61rem}"
        ".gm-row.un{background:#f2f6fc;font-weight:700}"
        ".gm-row.hi{background:#fce8ee;font-weight:700;border-left:2px solid #d93025}"
        ".gm-chk{color:#9aa0a6;font-size:0.58rem}"
        ".gm-fr{white-space:nowrap;overflow:hidden;text-overflow:ellipsis;color:#202124}"
        ".gm-sbj{white-space:nowrap;overflow:hidden;text-overflow:ellipsis;color:#202124}"
        ".gm-tm{color:#5f6368;font-size:0.57rem;text-align:right;font-variant-numeric:tabular-nums}"
        ".gm-cbox{margin:5px 8px 5px auto;width:min(324px,calc(100% - 14px));background:#fff;border:1px solid #c7cdd6;border-radius:6px 6px 0 0;box-shadow:0 3px 10px rgba(0,0,0,0.22);display:flex;flex-direction:column;overflow:hidden}"
        ".gm-chd{background:#404040;color:#fff;padding:3px 8px;font-size:0.59rem;font-weight:700;display:flex;justify-content:space-between}"
        ".gm-cto{padding:2px 8px;border-bottom:1px solid #eceff1;color:#5f6368;font-size:0.57rem;display:flex;justify-content:space-between}"
        ".gm-cmsg{padding:6px 8px;color:#111;font-size:0.66rem;font-weight:500;line-height:1.35;min-height:26px;background:#fff}"
        ".gm-cft{padding:3px 8px 5px;display:flex;align-items:center;justify-content:space-between}"
        ".gm-send{background:#0b57d0;color:#fff;font-weight:700;font-size:0.58rem;padding:2px 11px;border-radius:10px}"
        ".gm-dr{color:#747775;font-size:0.56rem}";

    body_t *gb = &m->bodies[BODY_GMAIL];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-gmail\",\"flush\":true,\"frameless\":true,\"title\":\"Chrome // Inbox (%d) - kitty@catmod.ing\"", unread);
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)gb->base_x, (int)gb->base_y, (int)gb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"gm-r\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tabs os-drag\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tl\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tab on\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":12,\"height\":10,\"viewBox\":\"0 0 16 12\"},\"c\":["
                  "{\"t\":\"rect\",\"p\":{\"x\":0.5,\"y\":0.5,\"width\":15,\"height\":11,\"rx\":1.5,\"fill\":\"#fff\",\"stroke\":\"#dadce0\"}},"
                  "{\"t\":\"path\",\"p\":{\"d\":\"M1.5 11V2l6.5 5 6.5-5v9\",\"fill\":\"none\",\"stroke\":\"#ea4335\",\"stroke-width\":2.2}}"
                  "]},\"Inbox (%d) - kitty@catmod.ing\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tab\"},\"c\":[\"catmod.ing\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tab\"},\"c\":[\"Last.fm\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-tab\"},\"c\":[\"+\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-cap\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-cb\"},\"c\":[\"-\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-cb\"},\"c\":[\"[]\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-cb x\"},\"c\":[\"x\"]}"
                  "]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-nav\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-ic\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 16 16\"},\"c\":[{\"t\":\"path\",\"p\":{\"d\":\"M13 8H4M8 4L4 8l4 4\",\"fill\":\"none\",\"stroke\":\"#5f6368\",\"stroke-width\":1.8}}]},"
                  "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 16 16\"},\"c\":[{\"t\":\"path\",\"p\":{\"d\":\"M3 8h9M8 4l4 4-4 4\",\"fill\":\"none\",\"stroke\":\"#bdc1c6\",\"stroke-width\":1.8}}]},"
                  "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 16 16\"},\"c\":[{\"t\":\"path\",\"p\":{\"d\":\"M13 8a5 5 0 1 1-1.5-3.5M13 2v3.5h-3.5\",\"fill\":\"none\",\"stroke\":\"#5f6368\",\"stroke-width\":1.7}}]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-url\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":10,\"height\":10,\"viewBox\":\"0 0 16 16\"},\"c\":["
                  "{\"t\":\"rect\",\"p\":{\"x\":3,\"y\":7,\"width\":10,\"height\":7,\"rx\":1.5,\"fill\":\"#5f6368\"}},"
                  "{\"t\":\"path\",\"p\":{\"d\":\"M5 7V5a3 3 0 0 1 6 0v2\",\"fill\":\"none\",\"stroke\":\"#5f6368\",\"stroke-width\":1.8}}"
                  "]},\"mail.google.com/mail/u/0/#inbox\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-av\"},\"c\":[\"K\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-ghd\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-logo\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":15,\"height\":12,\"viewBox\":\"0 0 16 12\"},\"c\":["
                  "{\"t\":\"path\",\"p\":{\"d\":\"M1.5 11V2l6.5 5 6.5-5v9\",\"fill\":\"none\",\"stroke\":\"#ea4335\",\"stroke-width\":2.4}}"
                  "]},\"Gmail\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-sbar\"},\"c\":[\"Search mail\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-body\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-sb\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-cmp\"},\"c\":[\"+ Compose\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-mi on\"},\"c\":[{\"t\":\"span\",\"c\":[\"Inbox\"]},{\"t\":\"span\",\"c\":[\"%d\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-mi\"},\"c\":[{\"t\":\"span\",\"c\":[\"Starred\"]},{\"t\":\"span\",\"c\":[\"6\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-mi\"},\"c\":[{\"t\":\"span\",\"c\":[\"Sent\"]},{\"t\":\"span\",\"c\":[\"\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-mi\"},\"c\":[{\"t\":\"span\",\"c\":[\"Drafts\"]},{\"t\":\"span\",\"c\":[\"1\"]}]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-main\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-list\"},\"c\":[",
              unread, unread);

    /* Render the 4 most recent live lyric cues as incoming/sent emails with real checkboxes */
    int shown = 0;
    for (int i = m->irc_n - 1; i >= 0 && shown < 4; i--) {
        const irc_msg_t *ln = &m->irc[i];
        bool is_latest = (shown == 0);
        bool from_ordi = (strcmp(ln->nick, "ordinateur") == 0);
        const char *cls = is_latest ? "gm-row hi" : (from_ordi ? "gm-row un" : "gm-row");
        const char *sender = from_ordi ? "ordinateur" : (strcmp(ln->nick, "kitty") == 0 ? "me, ordi" : "sys@catmod");
        if (shown > 0) jb_raw(&j, ",");
        jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"%s\"},\"c\":["
                      "{\"t\":\"span\",\"p\":{\"className\":\"gm-chk\"},\"c\":[\"[] *\"]},"
                      "{\"t\":\"span\",\"p\":{\"className\":\"gm-fr\"},\"c\":[", cls);
        jb_str(&j, sender);
        jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"gm-sbj\"},\"c\":[");
        jb_str(&j, ln->text);
        jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"gm-tm\"},\"c\":[");
        jb_str(&j, ln->ts);
        jb_raw(&j, "]}]}");
        shown++;
    }
    if (shown == 0) {
        jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"gm-row hi\"},\"c\":["
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-chk\"},\"c\":[\"[] *\"]},"
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-fr\"},\"c\":[\"ordinateur\"]},"
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-sbj\"},\"c\":[\"06 // fuck mon ordinateur\"]},"
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-tm\"},\"c\":[\"00:00\"]}]}");
    }

    /* Live character-by-character Gmail Compose Box docked at bottom-right! */
    char compose_txt[160];
    get_typed_lyric(m, compose_txt, sizeof(compose_txt), NULL);

    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"gm-cbox\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-chd\"},\"c\":[{\"t\":\"span\",\"c\":[\"%s\"]},{\"t\":\"span\",\"c\":[\"- ^ x\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-cto\"},\"c\":[{\"t\":\"span\",\"c\":[\"To: ordinateur@catmod.ing\"]},{\"t\":\"span\",\"c\":[\"Re: par coeur\"]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"gm-cmsg\"},\"c\":[",
              replying ? "New Message (reply)" : "New Message");
    jb_str(&j, compose_txt);
    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"gm-cft\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-send\"},\"c\":[\"Send\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-dr\"},\"c\":[\"Draft saved · %s\"]}"
                  "]}]}]}]}]}}",
              cur_ts);
    send_jb(fd, &j);
}

static void render_note_window(int fd, mv_t *m, bool include_geom) {
    if (!m->note_open) return;

    char typed[160];
    int col = 1;
    get_typed_lyric(m, typed, sizeof(typed), &col);

    /* Build crisp plain-text Notepad buffer: last 4 lines + live character-by-character current line! */
    char doc[1024];
    size_t dlen = 0;
    doc[0] = '\0';
    int start = m->irc_n > 5 ? m->irc_n - 5 : 0;
    int end = m->irc_n > 0 ? m->irc_n - 1 : 0;
    int line_no = 1;
    for (int i = start; i < end && dlen + 96 < sizeof(doc); i++) {
        int w = snprintf(doc + dlen, sizeof(doc) - dlen, "%s\n", m->irc[i].text);
        if (w > 0) dlen += (size_t)w;
        line_no++;
    }
    snprintf(doc + dlen, sizeof(doc) - dlen, "%s", typed);

    static const char *CSS =
        ".np-w{background:#fff;color:#111;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.63rem;border:1px solid #8c8c8c;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".np-tb{background:#fff;color:#111;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:7px;font-size:0.63rem}"
        ".np-tl{display:flex;align-items:center;gap:6px;white-space:nowrap;overflow:hidden}"
        ".np-cap{display:flex;height:100%}"
        ".np-cb{width:28px;display:flex;align-items:center;justify-content:center;color:#222;font-size:0.66rem}"
        ".np-cb.x:hover{background:#e81123;color:#fff}"
        ".np-mn{display:flex;gap:12px;padding:2px 8px 3px;background:#fff;border-bottom:1px solid #ececec;font-size:0.6rem;color:#111}"
        ".np-bd{display:flex;height:132px;background:#fff}"
        ".np-tx{flex:1;margin:0;padding:7px 9px;font-family:Consolas,'Courier New',monospace;font-size:0.74rem;line-height:1.48;color:#000;white-space:pre-wrap;word-break:break-word;overflow:hidden}"
        ".np-sb{width:13px;background:#f0f0f0;border-left:1px solid #d8d8d8;display:flex;flex-direction:column;justify-content:space-between;align-items:center;padding:1px 0;color:#666;font-size:0.46rem}"
        ".np-st{width:9px;height:42px;background:#cdcdcd}"
        ".np-ft{display:flex;justify-content:flex-end;gap:14px;padding:2px 9px;background:#f0f0f0;border-top:1px solid #d8d8d8;color:#333;font-size:0.57rem;font-variant-numeric:tabular-nums}";

    body_t *nb = &m->bodies[BODY_NOTE];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-note\",\"flush\":true,\"frameless\":true,\"title\":\"*coeur.txt - Notepad\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)nb->base_x, (int)nb->base_y, (int)nb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"np-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"np-tb os-drag\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"np-tl\"},\"c\":["
               "{\"t\":\"svg\",\"p\":{\"width\":13,\"height\":13,\"viewBox\":\"0 0 16 16\"},\"c\":["
               "{\"t\":\"rect\",\"p\":{\"x\":2,\"y\":1.5,\"width\":12,\"height\":13,\"rx\":1,\"fill\":\"#2684c7\"}},"
               "{\"t\":\"rect\",\"p\":{\"x\":4,\"y\":4.5,\"width\":8,\"height\":1.2,\"fill\":\"#fff\"}},"
               "{\"t\":\"rect\",\"p\":{\"x\":4,\"y\":7.5,\"width\":8,\"height\":1.2,\"fill\":\"#fff\"}},"
               "{\"t\":\"rect\",\"p\":{\"x\":4,\"y\":10.5,\"width\":5,\"height\":1.2,\"fill\":\"#fff\"}}"
               "]},\"*coeur.txt - Notepad\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"np-cap\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"np-cb\"},\"c\":[\"-\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"np-cb\"},\"c\":[\"[]\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"np-cb x\"},\"c\":[\"x\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"np-mn\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"File\"]},{\"t\":\"span\",\"c\":[\"Edit\"]},{\"t\":\"span\",\"c\":[\"Format\"]},{\"t\":\"span\",\"c\":[\"View\"]},{\"t\":\"span\",\"c\":[\"Help\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"np-bd\"},\"c\":["
               "{\"t\":\"pre\",\"p\":{\"className\":\"np-tx\"},\"c\":[");
    jb_str(&j, doc);
    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"np-sb\"},\"c\":[\"^\",{\"t\":\"div\",\"p\":{\"className\":\"np-st\"}},\"v\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"np-ft\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"Ln %d, Col %d\"]},"
                  "{\"t\":\"span\",\"c\":[\"100%%\"]},"
                  "{\"t\":\"span\",\"c\":[\"Windows (CRLF)\"]},"
                  "{\"t\":\"span\",\"c\":[\"UTF-8\"]}"
                  "]}]}}",
              line_no, col);
    send_jb(fd, &j);
}

static void show_id_popup(int fd, mv_t *m) {
    char up[32] = "0.0";
    FILE *f = fopen("/proc/uptime", "r");
    if (f) { if (fscanf(f, "%31s", up) != 1) snprintf(up, sizeof(up), "0.0"); fclose(f); }

    int w = 270;
    int x = clamp_int((m->vp_w - w) / 2, 16, m->vp_w - w - 16);
    int y = clamp_int((m->vp_h - 150) / 2 - 20, 24, m->vp_h - 180);
    char body[256];
    snprintf(body, sizeof(body),
             "whoami   kitty\nhost     catmod.ing\nkernel   rv64gc 6.18.68\nuptime   %ss\npid      %d",
             up, (int)getpid());

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-id\",\"title\":\"il sait\",\"x\":%d,\"y\":%d,\"width\":%d,"
                  "\"borderColor\":\"#5bcefa\",\"background\":\"#070c14\",\"headerBg\":\"#0f2438\",\"headerBorder\":\"#5bcefa\",\"headerColor\":\"#e4f8ff\","
                  "\"tree\":{\"t\":\"pre\",\"p\":{\"style\":{\"margin\":0,\"fontSize\":\"0.74rem\",\"lineHeight\":\"1.52\",\"color\":\"#e4f8ff\"}},\"c\":[",
              x, y, w);
    jb_str(&j, body);
    jb_raw(&j, "]}}");
    send_jb(fd, &j);
    m->id_open = true;
    m->id_until_ms = m->cur_ms + 2600;
    init_body(m, BODY_ID, (float)x, (float)y, (float)w, 148.0f, 0.0f, 0.0f, 1);
    m->bodies[BODY_ID].scale = 1.10f;
}

static void show_silence_dialog(int fd, mv_t *m) {
    int w = 290;
    int x = clamp_int((m->vp_w - w) / 2, 16, m->vp_w - w - 16);
    int y = clamp_int((m->vp_h - 110) / 2, 24, m->vp_h - 140);
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-silence\",\"title\":\"ordinateur\",\"x\":%d,\"y\":%d,\"width\":%d,"
                  "\"borderColor\":\"#ffffff\",\"background\":\"#000000\",\"headerBg\":\"#0a0a0a\",\"headerBorder\":\"#ffffff\",\"headerColor\":\"#ffffff\","
                  "\"tree\":{\"t\":\"div\",\"p\":{\"style\":{\"padding\":\"18px 14px\",\"textAlign\":\"center\",\"fontSize\":\"1.12rem\",\"letterSpacing\":\"0.06em\",\"color\":\"#ffffff\"}},\"c\":[\"ca va ? _\"]}}",
              x, y, w);
    send_jb(fd, &j);
    m->silence_open = true;
}

static void show_end_dialog(int fd, mv_t *m) {
    int w = 350;
    int x = clamp_int((m->vp_w - w) / 2, 16, m->vp_w - w - 16);
    int y = clamp_int((m->vp_h - 120) / 2, 24, m->vp_h - 150);
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-end\",\"title\":\"06\",\"x\":%d,\"y\":%d,\"width\":%d,"
                  "\"borderColor\":\"#f5a9b8\",\"background\":\"#09070d\",\"headerBg\":\"#1a0d16\",\"headerBorder\":\"#f5a9b8\",\"headerColor\":\"#ffe4ee\","
                  "\"tree\":{\"t\":\"div\",\"p\":{\"style\":{\"padding\":\"16px 12px\",\"textAlign\":\"center\",\"fontSize\":\"0.94rem\",\"color\":\"#f5a9b8\"}},\"c\":[\"qu'est-ce que tu veux ecouter ?\"]}}",
              x, y, w);
    send_jb(fd, &j);
    m->end_open = true;
}

static void dmesg_push_next(mv_t *m) {
    const dmesg_entry_t *e = &DMESG_SCRIPT[m->dmesg_script_idx % NUM_DMESG_SCRIPT];
    if (m->dmesg_script_idx < NUM_DMESG_SCRIPT - 1) m->dmesg_script_idx++;
    if (m->dmesg_n >= MAX_DMESG_LINES) {
        memmove(&m->dmesg[0], &m->dmesg[1], sizeof(dmesg_line_t) * (MAX_DMESG_LINES - 1));
        m->dmesg_n = MAX_DMESG_LINES - 1;
    }
    dmesg_line_t *ln = &m->dmesg[m->dmesg_n++];
    int sec = m->cur_ms / 1000;
    int usec = (m->cur_ms % 1000) * 1000 + ((m->dmesg_script_idx * 173) % 997);
    snprintf(ln->ts, sizeof(ln->ts), "[%5d.%06d]", sec, usec);
    ln->level = e->level;
    ln->subsys = e->subsys;
    ln->msg = e->msg;
}

static void render_dmesg_window(int fd, mv_t *m, bool include_geom) {
    if (!m->dmesg_open) return;
    bool panic = (m->act == 8 || m->dmesg_script_idx >= 20);
    const char *bdr = panic ? "#ff2a6d" : "#50fa7b";
    const char *hbg = panic ? "#2a0912" : "#0b1a12";
    const char *hcl = panic ? "#ffd0dc" : "#b8ffd0";

    static const char *CSS =
        ".dm-r{height:336px;background:#05070a;color:#cfd6e0;font-size:0.68rem;line-height:1.42;padding:8px 10px;overflow-y:auto;display:flex;flex-direction:column-reverse;gap:2px;font-variant-numeric:tabular-nums}"
        ".dm-ln{white-space:pre-wrap;word-break:break-word}"
        ".dm-ts{color:#50fa7b;margin-right:6px}"
        ".dm-sub{color:#8be9fd;margin-right:6px}"
        ".dm-w{color:#ffb86c}"
        ".dm-e{color:#ff5577;font-weight:700}";

    body_t *db = &m->bodies[BODY_DMESG];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-dmesg\",\"flush\":true,\"title\":\"dmesg -w // rv64gc\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)db->base_x, (int)db->base_y, (int)db->w);
    }
    jb_printf(&j, ",\"borderColor\":\"%s\",\"background\":\"#05070a\",\"headerBg\":\"%s\",\"headerBorder\":\"%s\",\"headerColor\":\"%s\",\"css\":",
              bdr, hbg, bdr, hcl);
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"dm-r\"},\"c\":[");
    for (int i = m->dmesg_n - 1; i >= 0; i--) {
        const dmesg_line_t *ln = &m->dmesg[i];
        if (i != m->dmesg_n - 1) jb_raw(&j, ",");
        const char *cls = (ln->level == 2) ? "dm-e" : (ln->level == 1 ? "dm-w" : "");
        jb_raw(&j, "{\"t\":\"div\",\"p\":{\"className\":\"dm-ln\"},\"c\":["
                   "{\"t\":\"span\",\"p\":{\"className\":\"dm-ts\"},\"c\":[");
        jb_str(&j, ln->ts);
        jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"dm-sub\"},\"c\":[");
        jb_str(&j, ln->subsys);
        jb_printf(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"%s\"},\"c\":[", cls);
        jb_str(&j, ln->msg);
        jb_raw(&j, "]}]}");
    }
    jb_raw(&j, "]}}");
    send_jb(fd, &j);
}

/* Compact flanking error alerts on Act 8 edges (never covering center dmesg!) */
static void spawn_solitaire_step(int fd, mv_t *m, int slot) {
    int idx = m->trail_step++;
    bool left = ((slot & 1) == 0);
    int step = (slot / 2) % 3;
    int w = 264;
    int x = left ? (22 + step * 24) : clamp_int(m->vp_w - w - 22 - step * 24, 20, m->vp_w - w - 16);
    int y = 78 + step * 76;

    const char *title = TRAIL_TITLES[idx % 6];
    const char *txt   = TRAIL_TEXTS[idx % 8];

    static const char *CSS =
        ".we-w{background:#fff;color:#111;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.68rem;border:1px solid #777;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".we-tb{background:#fff;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:8px;font-size:0.64rem;color:#111}"
        ".we-x{width:28px;height:100%;display:flex;align-items:center;justify-content:center;color:#333}"
        ".we-bd{display:flex;align-items:center;gap:10px;padding:12px 14px;background:#fff}"
        ".we-tx{font-size:0.7rem;color:#111;line-height:1.35}"
        ".we-ft{display:flex;justify-content:flex-end;padding:7px 10px;background:#f0f0f0;border-top:1px solid #dfdfdf}"
        ".we-ok{background:#e1e1e1;border:1px solid #0078d7;outline:1px dotted #333;outline-offset:-3px;padding:2px 22px;color:#111;font-size:0.65rem}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-pop-%d\",\"flush\":true,\"frameless\":true,\"title\":", slot);
    jb_str(&j, title);
    jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":", x, y, w);
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"we-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"we-tb os-drag\"},\"c\":[");
    jb_str(&j, title);
    jb_raw(&j, ",{\"t\":\"span\",\"p\":{\"className\":\"we-x\"},\"c\":[\"x\"]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"we-bd\"},\"c\":["
               "{\"t\":\"svg\",\"p\":{\"width\":28,\"height\":28,\"viewBox\":\"0 0 28 28\"},\"c\":["
               "{\"t\":\"circle\",\"p\":{\"cx\":14,\"cy\":14,\"r\":12,\"fill\":\"#e81123\"}},"
               "{\"t\":\"path\",\"p\":{\"d\":\"M9 9l10 10M19 9L9 19\",\"stroke\":\"#fff\",\"stroke-width\":2.6,\"stroke-linecap\":\"round\"}}"
               "]},{\"t\":\"div\",\"p\":{\"className\":\"we-tx\"},\"c\":[");
    jb_str(&j, txt);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"we-ft\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"we-ok\"},\"c\":[\"OK\"]}"
               "]}]}}");
    send_jb(fd, &j);
    m->pop_mask |= (1 << slot);
}

/* ==================== PS1-Dithered 3D Software Rasterizer ==================== */

#define MAT_BG      0
#define MAT_BEIGE   1
#define MAT_DARK    2
#define MAT_CYAN    3
#define MAT_PINK    4
#define MAT_LAV     5
#define MAT_GREEN   6
#define MAT_CHROME  7
#define MAT_SCREEN  8  /* procedural live phosphor CRT screen! */

typedef struct { float x, y, z; } vec3_t;

typedef struct {
    vec3_t a, b, c;
    float ua, va, ub, vb, uc, vc;
    int mat;
} tri3_t;

typedef struct {
    float x0, y0, x1, y1, x2, y2;
    float iz0, iz1, iz2; /* scaled 1/z for per-pixel 16-bit Z-buffer (larger = closer) */
    float u0, v0, u1, v1, u2, v2;
    float shade;
    int mat;
} rtri_t;

static const uint8_t BAYER4[4][4] = {
    {  0,  8,  2, 10 },
    { 12,  4, 14,  6 },
    {  3, 11,  1,  9 },
    { 15,  7, 13,  5 },
};

static uint8_t clamp_u8(int v) {
    if (v < 0) return 0;
    if (v > 255) return 255;
    return (uint8_t)v;
}

static void build_ramp(int bank, int r0, int g0, int b0, int r1, int g1, int b1, int r2, int g2, int b2) {
    for (int i = 0; i < 32; i++) {
        float u = (float)i / 31.0f;
        int r, g, b;
        if (u < 0.65f) {
            float k = u / 0.65f;
            r = r0 + (int)((float)(r1 - r0) * k);
            g = g0 + (int)((float)(g1 - g0) * k);
            b = b0 + (int)((float)(b1 - b0) * k);
        } else {
            float k = (u - 0.65f) / 0.35f;
            r = r1 + (int)((float)(r2 - r1) * k);
            g = g1 + (int)((float)(g2 - g1) * k);
            b = b1 + (int)((float)(b2 - b1) * k);
        }
        int idx = (bank * 32 + i) * 3;
        g_palette_rgb[idx + 0] = clamp_u8(r);
        g_palette_rgb[idx + 1] = clamp_u8(g);
        g_palette_rgb[idx + 2] = clamp_u8(b);
    }
}

static void init_palette(void) {
    if (g_palette_ready) return;
    g_palette_ready = true;
    /* 8 material banks x 32 shades = 256 colors */
    build_ramp(MAT_BG,      5,  4,  9,   26, 14, 34,   88, 32, 74);   /* obsidian -> deep plum */
    build_ramp(MAT_BEIGE,  26, 20, 32,  198,186,174,  255,236,232);   /* 1990s CRT warm beige plastic */
    build_ramp(MAT_DARK,   10,  9, 16,   62, 58, 78,  148,144,172);   /* charcoal bezel / vents / keycaps */
    build_ramp(MAT_CYAN,    6, 22, 34,   42,196,244,  214,252,255);   /* electric cyan phosphor / rim */
    build_ramp(MAT_PINK,   28,  6, 18,  255, 42,109,  255,212,232);   /* hot-pink neon / heart */
    build_ramp(MAT_LAV,    24, 14, 38,  245,169,184,  255,244,250);   /* pastel pink/lavender */
    build_ramp(MAT_GREEN,   4, 22, 12,   80,250,123,  228,255,236);   /* terminal phosphor green */
    build_ramp(MAT_CHROME, 14, 14, 22,  140,146,164,  255,255,255);   /* chrome / crisp white */
}

static void send_canvas_palette(int fd, const char *cid) {
    init_palette();
    dbuf_t d;
    db_begin(&d, g_dbuf, sizeof(g_dbuf), cid);
    db_u8(&d, CV_OP_SET_PALETTE);
    db_u16(&d, 256);
    memcpy(d.buf + d.len, g_palette_rgb, 256 * 3);
    d.len += 256 * 3;
    write_all(fd, d.buf, d.len);
}

static void blit_canvas_fb(int fd, const char *cid, const uint8_t *fb, int w, int h) {
    dbuf_t d;
    db_begin(&d, g_dbuf, sizeof(g_dbuf), cid);
    db_u8(&d, CV_OP_BLIT_INDEX8);
    db_i16(&d, 0);
    db_i16(&d, 0);
    db_u16(&d, (uint16_t)w);
    db_u16(&d, (uint16_t)h);
    size_t n = (size_t)w * (size_t)h;
    if (d.len + n <= d.cap) {
        memcpy(d.buf + d.len, fb, n);
        d.len += n;
        write_all(fd, d.buf, d.len);
    }
}

static vec3_t v3(float x, float y, float z) { vec3_t r = {x, y, z}; return r; }
static vec3_t v3_sub(vec3_t a, vec3_t b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
static vec3_t v3_cross(vec3_t a, vec3_t b) {
    return v3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}
static float v3_dot(vec3_t a, vec3_t b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
static vec3_t v3_norm(vec3_t a) {
    float l = sqrtf(a.x * a.x + a.y * a.y + a.z * a.z);
    if (l < 1e-6f) return v3(0, 0, 1);
    float il = 1.0f / l;
    return v3(a.x * il, a.y * il, a.z * il);
}

#define MAX_MESH_TRIS 256
typedef struct {
    tri3_t tris[MAX_MESH_TRIS];
    int n;
} mesh_t;

static void mesh_add_tri(mesh_t *ms, vec3_t a, vec3_t b, vec3_t c, int mat) {
    if (ms->n >= MAX_MESH_TRIS) return;
    tri3_t *t = &ms->tris[ms->n++];
    t->a = a; t->b = b; t->c = c;
    t->ua = t->va = t->ub = t->vb = t->uc = t->vc = 0.0f;
    t->mat = mat;
}

static void mesh_add_quad_uv(mesh_t *ms, vec3_t a, vec3_t b, vec3_t c, vec3_t d, int mat) {
    /* CCW from outside: a(BL), b(BR), c(TR), d(TL) */
    if (ms->n + 2 > MAX_MESH_TRIS) return;
    tri3_t *t1 = &ms->tris[ms->n++];
    t1->a = a; t1->b = b; t1->c = c;
    t1->ua = 0.0f; t1->va = 1.0f; t1->ub = 1.0f; t1->vb = 1.0f; t1->uc = 1.0f; t1->vc = 0.0f;
    t1->mat = mat;
    tri3_t *t2 = &ms->tris[ms->n++];
    t2->a = a; t2->b = c; t2->c = d;
    t2->ua = 0.0f; t2->va = 1.0f; t2->ub = 1.0f; t2->vb = 0.0f; t2->uc = 0.0f; t2->vc = 0.0f;
    t2->mat = mat;
}

static void mesh_add_frustum(mesh_t *ms,
                             float fx0, float fx1, float fy0, float fy1, float fz,
                             float bx0, float bx1, float by0, float by1, float bz,
                             int mat_front, int mat_side, int mat_top) {
    /* Front face (z = fz, facing +Z) */
    vec3_t f0 = v3(fx0, fy0, fz), f1 = v3(fx1, fy0, fz), f2 = v3(fx1, fy1, fz), f3 = v3(fx0, fy1, fz);
    /* Back face (z = bz, facing -Z) */
    vec3_t b0 = v3(bx0, by0, bz), b1 = v3(bx1, by0, bz), b2 = v3(bx1, by1, bz), b3 = v3(bx0, by1, bz);

    if (mat_front >= 0) mesh_add_quad_uv(ms, f0, f1, f2, f3, mat_front);
    mesh_add_quad_uv(ms, b1, b0, b3, b2, mat_side); /* back (-Z) */
    mesh_add_quad_uv(ms, f1, b1, b2, f2, mat_side); /* right (+X) */
    mesh_add_quad_uv(ms, b0, f0, f3, b3, mat_side); /* left (-X) */
    mesh_add_quad_uv(ms, f3, f2, b2, b3, mat_top);  /* top (+Y) */
    mesh_add_quad_uv(ms, b0, b1, f1, f0, mat_side); /* bottom (-Y) */
}

static void mesh_add_box(mesh_t *ms, float x0, float x1, float y0, float y1, float z0, float z1,
                         int mat_front, int mat_side, int mat_top) {
    mesh_add_frustum(ms, x0, x1, y0, y1, z1, x0, x1, y0, y1, z0, mat_front, mat_side, mat_top);
}

static mesh_t g_pc_mesh;
static mesh_t g_heart_mesh;
static bool g_meshes_built = false;

static void build_3d_meshes(void) {
    if (g_meshes_built) return;
    g_meshes_built = true;

    /* ===== 1. Detailed 1990s Retro CRT Workstation + Keyboard + Mouse ===== */
    mesh_t *pc = &g_pc_mesh;
    pc->n = 0;

    /* Main CRT monitor front bezel block (warm beige plastic) */
    mesh_add_frustum(pc,
                     -0.84f, 0.84f, -0.14f, 0.94f,  0.50f,
                     -0.86f, 0.86f, -0.16f, 0.96f,  0.04f,
                     MAT_BEIGE, MAT_BEIGE, MAT_BEIGE);

    /* Tapered CRT rear cathode-ray tube housing (iconic trapezoid hump!) */
    mesh_add_frustum(pc,
                     -0.82f, 0.82f, -0.12f, 0.90f,  0.04f,
                     -0.44f, 0.44f,  0.06f, 0.68f, -0.78f,
                     -1, MAT_BEIGE, MAT_BEIGE);

    /* Rear CRT cooling vent slats (dark charcoal ribs on back) */
    for (int v = 0; v < 3; v++) {
        float y0 = 0.22f + (float)v * 0.13f;
        mesh_add_quad_uv(pc,
                         v3( 0.34f, y0, -0.79f), v3(-0.34f, y0, -0.79f),
                         v3(-0.34f, y0 + 0.06f, -0.79f), v3( 0.34f, y0 + 0.06f, -0.79f),
                         MAT_DARK);
    }

    /* Dark recessed CRT bezel frame around the glass */
    mesh_add_quad_uv(pc,
                     v3(-0.70f, -0.02f, 0.522f), v3( 0.70f, -0.02f, 0.522f),
                     v3( 0.70f,  0.84f, 0.522f), v3(-0.70f,  0.84f, 0.522f),
                     MAT_DARK);

    /* Live animated CRT phosphor glass screen (MAT_SCREEN with UV!) */
    mesh_add_quad_uv(pc,
                     v3(-0.62f,  0.04f, 0.544f), v3( 0.62f,  0.04f, 0.544f),
                     v3( 0.62f,  0.78f, 0.544f), v3(-0.62f,  0.78f, 0.544f),
                     MAT_SCREEN);

    /* CRT monitor power LED (tiny glowing green dot on bottom-right bezel) */
    mesh_add_quad_uv(pc,
                     v3( 0.60f, -0.10f, 0.528f), v3( 0.69f, -0.10f, 0.528f),
                     v3( 0.69f, -0.05f, 0.528f), v3( 0.60f, -0.05f, 0.528f),
                     MAT_GREEN);

    /* Swivel pedestal neck under the CRT */
    mesh_add_frustum(pc,
                     -0.34f, 0.34f, -0.34f, -0.14f,  0.22f,
                     -0.34f, 0.34f, -0.34f, -0.14f, -0.26f,
                     MAT_DARK, MAT_DARK, MAT_DARK);

    /* Horizontal desktop pizza-box CPU unit underneath */
    mesh_add_box(pc, -1.06f, 1.06f, -0.66f, -0.34f, -0.64f, 0.54f,
                 MAT_BEIGE, MAT_BEIGE, MAT_BEIGE);

    /* 3.5" floppy drive recessed bay + slot on desktop front */
    mesh_add_quad_uv(pc,
                     v3( 0.24f, -0.56f, 0.562f), v3( 0.86f, -0.56f, 0.562f),
                     v3( 0.86f, -0.44f, 0.562f), v3( 0.24f, -0.44f, 0.562f),
                     MAT_DARK);
    mesh_add_quad_uv(pc,
                     v3( 0.32f, -0.51f, 0.578f), v3( 0.78f, -0.51f, 0.578f),
                     v3( 0.78f, -0.485f, 0.578f), v3( 0.32f, -0.485f, 0.578f),
                     MAT_CHROME);
    /* Floppy / HDD activity LED (pink!) */
    mesh_add_quad_uv(pc,
                     v3(-0.88f, -0.54f, 0.562f), v3(-0.76f, -0.54f, 0.562f),
                     v3(-0.76f, -0.46f, 0.562f), v3(-0.88f, -0.46f, 0.562f),
                     MAT_PINK);
    /* Front accent stripe (cyan) */
    mesh_add_quad_uv(pc,
                     v3(-0.66f, -0.52f, 0.562f), v3( 0.10f, -0.52f, 0.562f),
                     v3( 0.10f, -0.48f, 0.562f), v3(-0.66f, -0.48f, 0.562f),
                     MAT_CYAN);

    /* Detached sloped mechanical keyboard in front of the desktop! */
    mesh_add_frustum(pc,
                     -0.96f, 0.96f, -0.66f, -0.56f,  1.20f,
                     -0.96f, 0.96f, -0.66f, -0.48f,  0.74f,
                     MAT_BEIGE, MAT_BEIGE, MAT_BEIGE);
    /* Sculpted keycap banks (alpha keys + spacebar + numpad in dark/lavender) */
    mesh_add_frustum(pc,
                     -0.86f, 0.34f, -0.54f, -0.51f,  1.10f,
                     -0.86f, 0.34f, -0.48f, -0.44f,  0.80f,
                     MAT_DARK, MAT_DARK, MAT_LAV);
    mesh_add_frustum(pc,
                     0.44f, 0.86f, -0.54f, -0.51f,  1.10f,
                     0.44f, 0.86f, -0.48f, -0.44f,  0.80f,
                     MAT_DARK, MAT_DARK, MAT_CYAN);

    /* Cute retro 3D mouse to the right of keyboard */
    mesh_add_frustum(pc,
                     1.10f, 1.38f, -0.66f, -0.55f,  1.14f,
                     1.12f, 1.36f, -0.66f, -0.53f,  0.80f,
                     MAT_BEIGE, MAT_BEIGE, MAT_BEIGE);
    mesh_add_quad_uv(pc,
                     v3( 1.14f, -0.526f, 0.96f), v3( 1.34f, -0.526f, 0.96f),
                     v3( 1.34f, -0.526f, 0.83f), v3( 1.14f, -0.526f, 0.83f),
                     MAT_PINK);

    /* ===== 2. Solid Faceted 3D Crystal Heart Mesh (28 lit triangles) ===== */
    mesh_t *hm = &g_heart_mesh;
    hm->n = 0;
    const int HN = 14;
    vec3_t ring[14];
    for (int i = 0; i < HN; i++) {
        float th = (float)i * (2.0f * (float)M_PI / (float)HN);
        float s = sinf(th);
        float hx = 16.0f * s * s * s / 16.0f;
        float hy = (13.0f * cosf(th) - 5.0f * cosf(2.0f * th) - 2.0f * cosf(3.0f * th) - cosf(4.0f * th)) / 16.0f;
        ring[i] = v3(hx * 0.95f, hy * 0.95f, 0.0f);
    }
    vec3_t front_apex = v3(0.0f, 0.08f,  0.46f);
    vec3_t back_apex  = v3(0.0f, 0.08f, -0.46f);
    for (int i = 0; i < HN; i++) {
        int j = (i + 1) % HN;
        /* Front dome (CCW looking from +Z -> note ring goes CW in XY as th increases! so ring[j], ring[i], front_apex) */
        mesh_add_tri(hm, ring[j], ring[i], front_apex, (i & 1) ? MAT_PINK : MAT_LAV);
        /* Back dome */
        mesh_add_tri(hm, ring[i], ring[j], back_apex,  (i & 1) ? MAT_PINK : MAT_CYAN);
    }
}

static float g_crt_wave[64];

static void prep_crt_wave(float t, float bass) {
    float amp = 0.045f + bass * 0.085f;
    for (int i = 0; i < 64; i++) {
        g_crt_wave[i] = 0.80f + sinf((float)i * (18.0f / 63.0f) + t * 11.0f) * amp;
    }
}

/* Live procedural phosphor screen texture painted INSIDE the 3D CRT glass! (zero libm calls!) */
static uint8_t sample_crt_screen(float u, float v, float bass, float kick, int act) {
    float dx = u - 0.5f, dy = v - 0.5f;
    float r2 = dx * dx + dy * dy;
    if (r2 > 0.27f) return (uint8_t)(MAT_DARK * 32 + 4);

    int py = (int)(v * 40.0f);
    int scan_drop = (py & 1) ? 4 : 0;

    /* Live pulsing pixel heart in upper-center of the 3D CRT glass (polynomial, zero sqrtf!) */
    float inv_sc = 2.5f / (1.0f + kick * 0.24f + bass * 0.14f);
    float hx = dx * inv_sc;
    float hy = -(v - 0.42f) * inv_sc;
    float ahx = fabsf(hx);
    float hy_m = hy - ahx * 0.62f;
    float hd = hx * hx + hy_m * hy_m;
    if (hd < 0.34f) {
        int bank = (act == 4 || act == 5 || act == 10) ? MAT_PINK : MAT_LAV;
        int sh = 26 + (int)(kick * 5.0f) - scan_drop;
        if (hd > 0.24f) bank = MAT_CYAN;
        return (uint8_t)(bank * 32 + clamp_int(sh, 10, 31));
    }

    /* Live scrolling oscilloscope waveform along the bottom of the 3D CRT screen */
    int wi = clamp_int((int)(u * 63.0f), 0, 63);
    if (fabsf(v - g_crt_wave[wi]) < 0.034f) {
        return (uint8_t)(MAT_CYAN * 32 + clamp_int(29 - scan_drop, 12, 31));
    }

    int bg_sh = 9 - (int)(r2 * 18.0f) + (int)(kick * 3.0f) - (scan_drop >> 1);
    int bg_bank = (act == 7 || act == 8) ? MAT_GREEN : MAT_CYAN;
    return (uint8_t)(bg_bank * 32 + clamp_int(bg_sh, 1, 13));
}

/* Fast integer scanline span Z-buffer rasterizer (zero per-pixel floats on solid tris!) */
static void raster_span_solid(uint8_t *row, uint16_t *zrow, const uint8_t *bayer_row,
                              int x0, int x1, int32_t z, int32_t dz,
                              int bank_off, int base_sh) {
    if (x0 < 0) { z += dz * (-x0); x0 = 0; }
    if (x1 > STAGE_W) x1 = STAGE_W; /* clamped by caller fw too */
    for (int x = x0; x < x1; x++) {
        uint16_t zv = (uint16_t)(z >> 12);
        if (zv > zrow[x]) {
            zrow[x] = zv;
            row[x] = (uint8_t)(bank_off + base_sh + (bayer_row[x & 3] >> 3));
        }
        z += dz;
    }
}

static void raster_tri(uint8_t *fb, uint16_t *zb, int fw, int fh, const rtri_t *tr, float bass, float kick, int act) {
    /* Sort 3 vertices by Y ascending: v0.y <= v1.y <= v2.y */
    float x[3]  = { tr->x0,  tr->x1,  tr->x2 };
    float y[3]  = { tr->y0,  tr->y1,  tr->y2 };
    float iz[3] = { tr->iz0, tr->iz1, tr->iz2 };
    float u[3]  = { tr->u0,  tr->u1,  tr->u2 };
    float v[3]  = { tr->v0,  tr->v1,  tr->v2 };

    int o[3] = { 0, 1, 2 };
    if (y[o[0]] > y[o[1]]) { int t = o[0]; o[0] = o[1]; o[1] = t; }
    if (y[o[1]] > y[o[2]]) { int t = o[1]; o[1] = o[2]; o[2] = t; }
    if (y[o[0]] > y[o[1]]) { int t = o[0]; o[0] = o[1]; o[1] = t; }

    float y0 = y[o[0]], y1 = y[o[1]], y2 = y[o[2]];
    float total_h = y2 - y0;
    if (total_h < 0.5f) return;

    int iy0 = clamp_int((int)ceilf(y0 - 0.5f), 0, fh);
    int iy2 = clamp_int((int)ceilf(y2 - 0.5f), 0, fh);
    if (iy0 >= iy2) return;

    float x0 = x[o[0]], x1 = x[o[1]], x2 = x[o[2]];
    float z0 = iz[o[0]], z1 = iz[o[1]], z2 = iz[o[2]];
    float u0 = u[o[0]], u1 = u[o[1]], u2 = u[o[2]];
    float v0 = v[o[0]], v1 = v[o[1]], v2 = v[o[2]];

    float inv_th = 1.0f / total_h;
    float h_top = y1 - y0;
    float h_bot = y2 - y1;
    float inv_top = (h_top > 0.001f) ? (1.0f / h_top) : 0.0f;
    float inv_bot = (h_bot > 0.001f) ? (1.0f / h_bot) : 0.0f;

    int base_sh = clamp_int((int)(clamp_f(tr->shade, 0.0f, 1.0f) * 29.0f), 1, 29);
    int bank_off = tr->mat * 32;
    bool is_screen = (tr->mat == MAT_SCREEN);

    for (int py = iy0; py < iy2; py++) {
        float fy = (float)py + 0.5f;
        float a = clamp_f((fy - y0) * inv_th, 0.0f, 1.0f);
        float xa = x0 + (x2 - x0) * a;
        float za = z0 + (z2 - z0) * a;
        float ua = u0 + (u2 - u0) * a;
        float va = v0 + (v2 - v0) * a;

        float xb, zb_e, ub, vb;
        if (fy < y1 && inv_top > 0.0f) {
            float b = clamp_f((fy - y0) * inv_top, 0.0f, 1.0f);
            xb = x0 + (x1 - x0) * b;
            zb_e = z0 + (z1 - z0) * b;
            ub = u0 + (u1 - u0) * b;
            vb = v0 + (v1 - v0) * b;
        } else if (inv_bot > 0.0f) {
            float b = clamp_f((fy - y1) * inv_bot, 0.0f, 1.0f);
            xb = x1 + (x2 - x1) * b;
            zb_e = z1 + (z2 - z1) * b;
            ub = u1 + (u2 - u1) * b;
            vb = v1 + (v2 - v1) * b;
        } else {
            continue;
        }

        if (xa > xb) {
            float tmp;
            tmp = xa; xa = xb; xb = tmp;
            tmp = za; za = zb_e; zb_e = tmp;
            tmp = ua; ua = ub; ub = tmp;
            tmp = va; va = vb; vb = tmp;
        }

        int ix0 = (int)ceilf(xa - 0.5f);
        int ix1 = (int)ceilf(xb - 0.5f);
        if (ix0 < 0) ix0 = 0;
        if (ix1 > fw) ix1 = fw;
        if (ix0 >= ix1) continue;

        float span = xb - xa;
        float inv_span = (span > 0.001f) ? (1.0f / span) : 0.0f;
        uint8_t *row = fb + py * fw;
        uint16_t *zrow = zb + py * fw;

        if (!is_screen) {
            float pre = ((float)ix0 + 0.5f - xa) * inv_span;
            float z_start = za + (zb_e - za) * pre;
            float z_step  = (zb_e - za) * inv_span;
            int32_t z_fp  = (int32_t)(z_start * 4096.0f);
            int32_t dz_fp = (int32_t)(z_step  * 4096.0f);
            raster_span_solid(row, zrow, BAYER4[py & 3], ix0, ix1, z_fp, dz_fp, bank_off, base_sh);
        } else {
            float pre = ((float)ix0 + 0.5f - xa) * inv_span;
            float zc = za + (zb_e - za) * pre, dz = (zb_e - za) * inv_span;
            float uc = ua + (ub - ua) * pre,   du = (ub - ua) * inv_span;
            float vc = va + (vb - va) * pre,   dv = (vb - va) * inv_span;
            for (int px = ix0; px < ix1; px++) {
                uint16_t zv = (zc > 0.0f) ? (uint16_t)(zc < 65535.0f ? zc : 65535.0f) : 0;
                if (zv > zrow[px]) {
                    zrow[px] = zv;
                    row[px] = sample_crt_screen(clamp_f(uc, 0.0f, 1.0f), clamp_f(vc, 0.0f, 1.0f), bass, kick, act);
                }
                zc += dz; uc += du; vc += dv;
            }
        }
    }
}

static void render_mesh_into_fb(uint8_t *fb, uint16_t *zb, int fw, int fh,
                                const mesh_t *ms, float ox, float oy, float oz,
                                float yaw, float pitch, float scale, float cam_dist,
                                float t, float bass, float kick, int act, bool ps1_snap) {
    float cy = cosf(yaw), sy = sinf(yaw);
    float cp = cosf(pitch), sp = sinf(pitch);

    vec3_t l_key = v3_norm(v3(-0.55f + 0.25f * sinf(t * 1.4f), 0.72f, 0.65f));
    vec3_t l_rim = v3_norm(v3( 0.75f, 0.25f, 0.45f));
    vec3_t cam   = v3(0.0f, 0.0f, cam_dist);

    float cx = (float)fw * 0.5f;
    float cy_scr = (float)fh * 0.52f;
    float fov = (float)fh * 1.55f;

    for (int i = 0; i < ms->n; i++) {
        const tri3_t *st = &ms->tris[i];
        vec3_t pts[3] = { st->a, st->b, st->c };
        vec3_t wv[3];
        for (int k = 0; k < 3; k++) {
            float x = pts[k].x * scale, y = pts[k].y * scale, z = pts[k].z * scale;
            float rx = x * cy + z * sy;
            float rz = -x * sy + z * cy;
            float ry = y * cp - rz * sp;
            float rz2 = y * sp + rz * cp;
            wv[k] = v3(rx + ox, ry + oy, rz2 + oz);
        }

        /* Exact 3D perspective back-face culling */
        vec3_t e1 = v3_sub(wv[1], wv[0]);
        vec3_t e2 = v3_sub(wv[2], wv[0]);
        vec3_t n  = v3_norm(v3_cross(e1, e2));
        vec3_t to_cam = v3_sub(cam, wv[0]);
        if (v3_dot(n, to_cam) <= 0.0f) continue;

        float diff1 = fmaxf(0.0f, v3_dot(n, l_key));
        float diff2 = fmaxf(0.0f, v3_dot(n, l_rim));
        float shade = 0.22f + diff1 * 0.62f + diff2 * 0.24f + kick * 0.10f;
        int mat = st->mat;
        if (mat == MAT_BEIGE && diff2 > 0.68f && (act == 4 || act == 5 || act == 10)) {
            mat = MAT_LAV;
        }
        if (mat == MAT_GREEN || mat == MAT_PINK || mat == MAT_CYAN) {
            shade = fmaxf(shade, 0.55f + kick * 0.28f);
        }

        float sx[3], sy_p[3], iz[3];
        bool clipped = false;
        for (int k = 0; k < 3; k++) {
            float dz = cam_dist - wv[k].z;
            if (dz < 0.35f) { clipped = true; break; }
            float inv = 1.0f / dz;
            sx[k]   = cx     + wv[k].x * (fov * inv);
            sy_p[k] = cy_scr - wv[k].y * (fov * inv);
            iz[k]   = inv * 20000.0f;
            if (ps1_snap) {
                sx[k]   = floorf(sx[k] * 0.5f + 0.5f) * 2.0f;
                sy_p[k] = floorf(sy_p[k] * 0.5f + 0.5f) * 2.0f;
            }
        }
        if (clipped) continue;

        rtri_t rt;
        rt.x0 = sx[0]; rt.y0 = sy_p[0]; rt.iz0 = iz[0];
        rt.x1 = sx[1]; rt.y1 = sy_p[1]; rt.iz1 = iz[1];
        rt.x2 = sx[2]; rt.y2 = sy_p[2]; rt.iz2 = iz[2];
        rt.u0 = st->ua; rt.v0 = st->va;
        rt.u1 = st->ub; rt.v1 = st->vb;
        rt.u2 = st->uc; rt.v2 = st->vc;
        rt.shade = shade;
        rt.mat = mat;
        raster_tri(fb, zb, fw, fh, &rt, bass, kick, act);
    }
}

static void draw_stage_canvas(int fd, mv_t *m) {
    if (!m->stage_open) return;
    build_3d_meshes();

    float t  = (float)m->cur_ms / 1000.0f;
    float bf = (float)m->bass / 255.0f;
    float mf = (float)m->mid / 255.0f;
    float k  = m->kick_env;
    bool loud = (m->act == 4 || m->act == 5 || m->act == 8 || m->act == 10);
    prep_crt_wave(t, bf);

    /* 1. Render deep obsidian sky + scrolling fixed-point retro grid floor (128x72!) */
    int horizon = STAGE_H / 2 + 8;
    float scroll = t * 2.4f - floorf(t * 2.4f);
    for (int y = 0; y < STAGE_H; y++) {
        uint8_t *row = g_stage_fb + y * STAGE_W;
        if (y < horizon) {
            int sh = clamp_int((y * 10) / horizon + (int)(k * 3.0f), 0, 14);
            memset(row, (uint8_t)(MAT_BG * 32 + sh), STAGE_W);
        } else {
            float dy = (float)(y - horizon + 2) / (float)(STAGE_H - horizon + 2);
            float zf = 1.0f / (dy + 0.05f);
            float gz_v = zf * 0.45f + scroll;
            bool hline = ((gz_v - floorf(gz_v)) < 0.09f);
            uint8_t base_col = (uint8_t)(MAT_BG * 32 + clamp_int(4 + (int)(dy * 6.0f), 2, 12));
            uint8_t grid_col = (uint8_t)((loud ? MAT_PINK : MAT_LAV) * 32 + clamp_int((int)(10.0f + dy * 14.0f + k * 5.0f), 8, 28));
            if (hline) {
                memset(row, grid_col, STAGE_W);
            } else {
                uint32_t step = (uint32_t)(zf * 0.032f * 65536.0f);
                uint32_t acc = (uint32_t)(-(STAGE_W / 2) * (int32_t)step);
                for (int x = 0; x < STAGE_W; x++) {
                    row[x] = ((acc & 0xffffu) < 5200u) ? grid_col : base_col;
                    acc += step;
                }
            }
        }
    }

    /* 2. Subtle audio-reactive spectrum columns along the horizon behind the computer */
    int bars = 16;
    int bw = STAGE_W / bars;
    for (int i = 0; i < bars; i++) {
        float norm = (float)abs(i - bars / 2) / (float)(bars / 2);
        float amp = (1.0f - norm) * (bf * 0.8f + k * 0.4f) + 0.22f * mf * (0.5f + 0.5f * sinf(t * 9.0f + (float)i * 0.7f));
        int h = clamp_int((int)(amp * 19.0f), 2, 22);
        uint8_t c = (uint8_t)(((i & 1) ? MAT_CYAN : MAT_PINK) * 32 + 12);
        int x0 = i * bw + 1, x1 = x0 + bw - 2;
        for (int y = horizon - h; y < horizon; y++) {
            if (y < 0 || y >= STAGE_H) continue;
            uint8_t *row = g_stage_fb + y * STAGE_W;
            for (int x = x0; x < x1 && x < STAGE_W; x++) row[x] = c;
        }
    }

    /* 3. Render our full 3D solid lit PS1-dithered CRT Workstation + Keyboard + Mouse with per-pixel Z-buffer! */
    memset(g_zbuf, 0, sizeof(uint16_t) * STAGE_W * STAGE_H);
    float yaw = loud ? (t * 1.15f) : (sinf(t * 0.55f) * 0.68f - 0.18f);
    float pitch = 0.18f + sinf(t * 0.9f) * 0.08f;
    float sc = 0.88f + bf * 0.06f + k * 0.08f;
    float bob = sinf(t * 2.4f) * 0.05f + k * 0.06f;
    render_mesh_into_fb(g_stage_fb, g_zbuf, STAGE_W, STAGE_H,
                        &g_pc_mesh, 0.0f, bob, 0.0f,
                        yaw, pitch, sc, 4.1f,
                        t, bf, k, m->act, loud && k > 0.55f);

    /* 4. On Chorus / Drop / Euphoria: orbit a solid faceted 3D crystal heart around the workstation! */
    if (loud || m->act == 11) {
        float ha = t * 2.1f;
        float hx = cosf(ha) * 1.45f;
        float hz = sinf(ha) * 0.95f;
        float hy = 0.35f + sinf(ha * 2.0f) * 0.25f;
        render_mesh_into_fb(g_stage_fb, g_zbuf, STAGE_W, STAGE_H,
                            &g_heart_mesh, hx, hy, hz,
                            -t * 3.0f, 0.25f, 0.34f + k * 0.08f, 4.1f,
                            t, bf, k, m->act, false);
    }

    blit_canvas_fb(fd, STAGE_CV_ID, g_stage_fb, STAGE_W, STAGE_H);
}

static void draw_heart_canvas(int fd, mv_t *m) {
    if (!m->heart_open) return;
    build_3d_meshes();

    float t  = (float)m->cur_ms / 1000.0f;
    float bf = (float)m->bass / 255.0f;
    float k  = m->kick_env;

    /* Deep radial background in g_heart_fb */
    for (int y = 0; y < HEART_H; y++) {
        uint8_t *row = g_heart_fb + y * HEART_W;
        int dy = y - HEART_H / 2;
        for (int x = 0; x < HEART_W; x++) {
            int dx = x - HEART_W / 2;
            int d2 = dx * dx + dy * dy;
            int sh = clamp_int(11 - d2 / 150 + (int)(k * 4.0f), 1, 14);
            row[x] = (uint8_t)(MAT_BG * 32 + sh);
        }
    }

    memset(g_zbuf, 0, sizeof(uint16_t) * HEART_W * HEART_H);
    render_mesh_into_fb(g_heart_fb, g_zbuf, HEART_W, HEART_H,
                        &g_heart_mesh, 0.0f, 0.05f, 0.0f,
                        t * 1.9f, sinf(t * 1.4f) * 0.28f,
                        0.96f + bf * 0.14f + k * 0.18f, 3.2f,
                        t, bf, k, m->act, false);

    blit_canvas_fb(fd, HEART_CV_ID, g_heart_fb, HEART_W, HEART_H);
}

/* ==================== 30fps Directed Choreography & DVD Bounce Engine ==================== */

static void step_motion(int fd, mv_t *m, float dt) {
    if (m->act == 9) return; /* Dead silence fakeout: frozen */

    float t = (float)m->cur_ms / 1000.0f;
    float bf = (float)m->bass / 255.0f;
    float k  = m->kick_env;
    m->kick_env *= powf(0.72f, dt);

    bool dvd_mode = (m->act == 5 || m->act == 10);

    /* Subtle desktop camera kick punch on non-DVD acts only (never re-scale parent during 60fps DVD bounce!) */
    {
        float cs = 1.0f;
        if (m->act == 4) cs = 1.0f + k * 0.020f;
        else if (m->act == 11) cs = 1.0f + bf * 0.016f;
        else if (m->act == 1 || m->act == 3) cs = 1.0f + k * 0.014f;
        if (cs < 1.002f) cs = 1.0f;
        if (fabsf(cs - m->last_stage_scale) > 0.002f) {
            m->last_stage_scale = cs;
            if (cs == 1.0f) {
                send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
        m->last_stage_scale = 1.0f;
            } else {
                char sfx[128];
                snprintf(sfx, sizeof(sfx), "{\"op\":\"desktop\",\"action\":\"stageFx\",\"dx\":0,\"dy\":0,\"rot\":0,\"scale\":%.3f,\"invert\":0}\n", cs);
                send_str(fd, sfx);
            }
        }
    }

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"desktop\",\"action\":\"xform\",\"items\":[");
    bool first = true;

    for (int i = 0; i < NUM_BODIES; i++) {
        if (i == BODY_STAGE && !m->stage_open) continue;
        if (i == BODY_IRC   && !m->irc_open) continue;
        if (i == BODY_HEART && !m->heart_open) continue;
        if (i == BODY_WCRY  && !m->wcry_open) continue;
        if (i == BODY_CUPS  && !m->cups_open) continue;
        if (i == BODY_ID    && !m->id_open) continue;
        if (i == BODY_DMESG && !m->dmesg_open) continue;
        if (i == BODY_SLSK  && !m->slsk_open) continue;
        if (i == BODY_GMAIL && !m->gmail_open) continue;
        if (i == BODY_NOTE  && !m->note_open) continue;

        body_t *b = &m->bodies[i];
        float min_x = 12.0f;
        float max_x = (float)m->vp_w - b->w - 12.0f;
        if (max_x < min_x + 20.0f) max_x = min_x + 20.0f;
        float min_y = 66.0f; /* leave clean runway for top kinetic overlay typography! */
        float max_y = (float)m->vp_h - b->h - 48.0f;
        if (max_y < min_y + 20.0f) max_y = min_y + 20.0f;

        const char *glow = "";

        if (dvd_mode && i != BODY_ID) {
            /* PURE 60fps dt-SCALED DVD / CRT SCREENSAVER EDGE-TO-EDGE BOUNCE!! */
            float spd = (m->act == 10) ? 1.35f : 1.05f;
            float surge = 1.0f + k * 0.45f;
            b->px += b->vx * spd * surge * dt;
            b->py += b->vy * spd * surge * dt;

            bool bounced = false;
            if (b->px <= min_x) { b->px = min_x; b->vx =  fabsf(b->vx); bounced = true; }
            if (b->px >= max_x) { b->px = max_x; b->vx = -fabsf(b->vx); bounced = true; }
            if (b->py <= min_y) { b->py = min_y; b->vy =  fabsf(b->vy); bounced = true; }
            if (b->py >= max_y) { b->py = max_y; b->vy = -fabsf(b->vy); bounced = true; }

            if (bounced) {
                b->color_idx = (b->color_idx + 1) % NUM_DVD_COLORS;
                b->scale = 1.09f;
                b->rot = (b->vx > 0.0f) ? 4.2f : -4.2f;
            }
            float decay = powf(0.84f, dt);
            b->rot *= decay;
            if (fabsf(b->rot) < 0.08f) b->rot = 0.0f;
            b->scale = 1.0f + (b->scale - 1.0f) * powf(0.78f, dt);
            if (fabsf(b->scale - 1.0f) < 0.002f) b->scale = 1.0f;
            glow = DVD_COLORS[b->color_idx];
        } else if (m->act == 11 && i != BODY_ID) {
            /* EUPHORIA PEAK: wide, clean, non-overlapping circular orbit around centered stage */
            float lerp14 = 1.0f - powf(0.86f, dt);
            float lerp22 = 1.0f - powf(0.78f, dt);
            if (i == BODY_STAGE) {
                float cx = ((float)m->vp_w - b->w) * 0.5f;
                float cy = ((float)m->vp_h - b->h - 36.0f) * 0.5f + 16.0f;
                b->px += (cx - b->px) * lerp14;
                b->py += (cy - b->py) * lerp14;
                b->rot *= powf(0.85f, dt);
                b->scale += (1.0f + bf * 0.06f - b->scale) * lerp22;
            } else {
                int slot = (i == BODY_SLSK) ? 0 : (i == BODY_GMAIL ? 1 : (i == BODY_WCRY ? 2 : 3));
                float ang = t * 0.72f + (float)slot * 1.570796f;
                float cx = ((float)m->vp_w - b->w) * 0.5f;
                float cy = ((float)m->vp_h - b->h - 36.0f) * 0.5f + 16.0f;
                float rx = (float)m->vp_w * 0.36f;
                float ry = (float)m->vp_h * 0.30f;
                float tx = clamp_f(cx + cosf(ang) * rx, min_x, max_x);
                float ty = clamp_f(cy + sinf(ang) * ry, min_y, max_y);
                b->px += (tx - b->px) * lerp14;
                b->py += (ty - b->py) * lerp14;
                b->rot += (sinf(ang) * 4.5f - b->rot) * lerp14;
                b->scale += (1.0f + bf * 0.05f - b->scale) * lerp22;
                glow = DVD_COLORS[slot % NUM_DVD_COLORS];
            }
        } else {
            /* CLEAN EDITORIAL / SYMMETRICAL CHOREOGRAPHY (zero overlap, crisp beat pump!) */
            float tx = b->base_x;
            float ty = b->base_y;
            float trot = 0.0f;

            if (m->act == 1 || m->act == 13) {
                /* Solo centered stage */
                if (i == BODY_STAGE) {
                    tx = ((float)m->vp_w - b->w) * 0.5f;
                    ty = ((float)m->vp_h - b->h - 36.0f) * 0.5f + 12.0f - k * 8.0f;
                }
            } else if (m->act == 2 || m->act == 6 || m->act == 12) {
                /* Clean editorial: Stage left, KiwiIRC+Notepad (Act 2) / SoulseekQt (Act 6) / Chrome Gmail (Act 12) right! */
                int right_body = (m->act == 6) ? BODY_SLSK : (m->act == 12 ? BODY_GMAIL : BODY_IRC);
                float total_w = m->bodies[BODY_STAGE].w + 28.0f + m->bodies[right_body].w;
                float left0 = clamp_f(((float)m->vp_w - total_w) * 0.5f, 16.0f, (float)m->vp_w - total_w - 16.0f);
                float mid_y = ((float)m->vp_h - 36.0f) * 0.5f + 14.0f;
                if (i == BODY_STAGE) {
                    tx = left0;
                    ty = (m->act == 2) ? (mid_y - b->h * 0.5f - 62.0f - k * 6.0f) : (mid_y - b->h * 0.5f - k * 8.0f);
                } else if (i == BODY_NOTE) {
                    tx = left0 + 18.0f;
                    ty = clamp_f(mid_y + 108.0f, 340.0f, max_y) + k * 4.0f;
                } else if (i == right_body) {
                    tx = left0 + m->bodies[BODY_STAGE].w + 28.0f;
                    ty = mid_y - b->h * 0.5f + k * 6.0f;
                }
            } else if (m->act == 3) {
                /* Clean 4-piece editorial: Stage top-left, Notepad bottom-left, par_coeur top-right, KiwiIRC bottom-right */
                float total_w = m->bodies[BODY_STAGE].w + 28.0f + m->bodies[BODY_IRC].w;
                float left0 = clamp_f(((float)m->vp_w - total_w) * 0.5f, 16.0f, (float)m->vp_w - total_w - 16.0f);
                float right0 = left0 + m->bodies[BODY_STAGE].w + 28.0f;
                float pull = (m->cur_ms >= 39400) ? ((float)(m->cur_ms - 39400) / 1750.0f) * 24.0f : 0.0f;
                if (i == BODY_STAGE) {
                    tx = left0 + pull;
                    ty = 78.0f - k * 10.0f;
                } else if (i == BODY_NOTE) {
                    tx = left0 + 24.0f + pull;
                    ty = clamp_f(78.0f + m->bodies[BODY_STAGE].h + 16.0f, 360.0f, max_y) + k * 6.0f;
                } else if (i == BODY_HEART) {
                    tx = right0 + (m->bodies[BODY_IRC].w - b->w) * 0.5f - pull;
                    ty = 76.0f - k * 12.0f;
                    trot = (m->last_beat & 1) ? 4.0f * k : -4.0f * k;
                } else if (i == BODY_IRC) {
                    tx = right0 - pull;
                    ty = clamp_f(76.0f + m->bodies[BODY_HEART].h + 18.0f, 240.0f, max_y) + k * 10.0f;
                }
            } else if (m->act == 4) {
                /* CHORUS 1: Symmetrical Wana Decrypt0r Hero Altar! */
                float total_w = m->bodies[BODY_STAGE].w + 26.0f + m->bodies[BODY_WCRY].w;
                float left0 = clamp_f(((float)m->vp_w - total_w) * 0.5f, 16.0f, (float)m->vp_w - total_w - 16.0f);
                float mid_y = ((float)m->vp_h - 36.0f) * 0.5f + 22.0f;
                if (i == BODY_STAGE) {
                    tx = left0 - k * 16.0f;
                    ty = mid_y - b->h * 0.5f - k * 10.0f;
                    trot = -3.2f * k;
                    glow = "#5bcefa";
                } else if (i == BODY_WCRY) {
                    tx = left0 + m->bodies[BODY_STAGE].w + 26.0f + k * 16.0f;
                    ty = mid_y - b->h * 0.5f - k * 10.0f;
                    trot = 3.2f * k;
                    glow = "#ff2a6d";
                } else if (i == BODY_HEART) {
                    tx = ((float)m->vp_w - b->w) * 0.5f;
                    ty = clamp_f(mid_y + 150.0f, 80.0f, max_y) + k * 14.0f;
                    trot = (m->last_beat & 1) ? 6.0f * k : -6.0f * k;
                    glow = "#f5a9b8";
                }
            } else if (m->act == 7 || m->act == 8) {
                /* Build / Accelerando: dmesg -w hero centered-top, Stage bottom-left, Wana Decrypt0r bottom-right! */
                if (i == BODY_DMESG) {
                    tx = ((float)m->vp_w - b->w) * 0.5f;
                    ty = 74.0f - k * 4.0f;
                    glow = (m->act == 8) ? "#ff2a6d" : "#50fa7b";
                } else if (i == BODY_STAGE) {
                    tx = 22.0f;
                    ty = max_y;
                } else if (i == BODY_WCRY) {
                    tx = max_x - 10.0f;
                    ty = max_y;
                    glow = "#ff2a6d";
                }
            }

            float lp = 1.0f - powf(0.78f, dt);
            b->px += (clamp_f(tx, min_x, max_x) - b->px) * lp;
            b->py += (clamp_f(ty, min_y, max_y) - b->py) * lp;
            b->rot += (trot - b->rot) * lp;
            b->scale += (1.0f + k * 0.045f - b->scale) * (1.0f - powf(0.72f, dt));
        }

        float dx = b->px - b->base_x;
        float dy = b->py - b->base_y;

        if (!first) jb_raw(&j, ",");
        first = false;
        jb_printf(&j, "{\"id\":\"%s\",\"dx\":%.1f,\"dy\":%.1f,\"rot\":%.2f,\"scale\":%.3f,\"opacity\":1,\"glow\":\"%s\"}",
                  BODY_IDS[i], dx, dy, b->rot, clamp_f(b->scale, 0.85f, 1.18f), glow);
    }

    jb_raw(&j, "]}");
    send_jb(fd, &j);
}

/* ==================== Act Transitions ==================== */

static void apply_act(int fd, mv_t *m, int next_act) {
    int prev = m->act;
    m->act = next_act;

    if (prev == 9 && next_act != 9 && m->silence_open) {
        unmount_id(fd, "fmo-silence");
        m->silence_open = false;
    }
    if (prev == 13 && next_act != 13 && m->end_open) {
        unmount_id(fd, "fmo-end");
        m->end_open = false;
    }
    if ((prev == 7 || prev == 8) && next_act != 7 && next_act != 8) {
        clear_all_pops(fd, m);
        if (m->dmesg_open) { unmount_id(fd, "fmo-dmesg"); m->dmesg_open = false; }
    }

    if (next_act == 9) {
        /* ACT 9: PURE PITCH-BLACK DEAD SILENCE FAKEOUT (2:01.80 -> 2:03.45) */
        clear_all_pops(fd, m);
        set_overlay_type(fd, m, NULL, 0);
        set_computer_banner(fd, m, -1);
        if (m->id_open)    { unmount_id(fd, "fmo-id");    m->id_open = false; }
        if (m->dmesg_open) { unmount_id(fd, "fmo-dmesg"); m->dmesg_open = false; }
        if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
        if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
        if (m->note_open)  { unmount_id(fd, "fmo-note");  m->note_open = false; }
        if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
        if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
        if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
        if (m->irc_open)   { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
        if (m->stage_open) { unmount_id(fd, "fmo-stage"); m->stage_open = false; }

        send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
        m->last_stage_scale = 1.0f;
        hide_builtin_desktop(fd);
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"shader\",\"preset\":\"calm\",\"customFrag\":null,\"glitch\":0,\"panic\":false}\n");
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ffffff\",\"bg\":\"#000000\"}\n");
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"...\"}\n");
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"...\"}\n");
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":0}\n");
        show_silence_dialog(fd, m);
        return;
    }

    bool opened_stage = false;
    bool opened_heart = false;
    if (!m->stage_open) {
        m->stage_open = true;
        render_stage_window(fd, m, true);
        opened_stage = true;
    }

    switch (next_act) {
        case 1: /* Intro: solo stark CRT */
            push_shader(fd, SHADER_VOID, 0.14f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#06050a\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"06\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"138.0\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":0}\n");
            if (m->irc_open)   { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (m->note_open)  { unmount_id(fd, "fmo-note");  m->note_open = false; }
            break;

        case 2: /* Verse 1A: editorial (CRT + KiwiIRC + live-typing Windows Notepad!) */
            push_shader(fd, SHADER_HEARTBEAT, 0.10f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#06040c\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"mon ordinateur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"par coeur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (!m->irc_open)  { m->irc_open = true;  render_irc_window(fd, m, true); }
            if (!m->note_open) { m->note_open = true; render_note_window(fd, m, true); }
            if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            break;

        case 6: /* Verse 2: eye of the storm (CRT + SoulseekQt live FLAC transfers!) */
            push_shader(fd, SHADER_HEARTBEAT, 0.10f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\",\"bg\":\"#06050e\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"SoulseekQt\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"1411k\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (!m->slsk_open) { m->slsk_open = true; render_slsk_window(fd, m, true); }
            if (m->irc_open)   { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (m->note_open)  { unmount_id(fd, "fmo-note");  m->note_open = false; }
            break;

        case 12: /* Final groove: clean 2-col strip-back (CRT + Chrome Gmail inbox!) */
            push_shader(fd, SHADER_HEARTBEAT, 0.10f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#06040c\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Inbox (138)\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"par coeur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (!m->gmail_open) { m->gmail_open = true; render_gmail_window(fd, m, true); }
            if (m->irc_open)    { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->heart_open)  { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->wcry_open)   { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->cups_open)   { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->note_open)   { unmount_id(fd, "fmo-note");  m->note_open = false; }
            break;

        case 3: /* Verse 1B: 4-piece editorial (+ par_coeur.exe + Notepad) */
            push_shader(fd, SHADER_HEARTBEAT, 0.16f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\",\"bg\":\"#060510\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":4}\n");
            if (!m->irc_open)   { m->irc_open = true;   render_irc_window(fd, m, true); }
            if (!m->heart_open) { m->heart_open = true; render_heart_window(fd, m, true); opened_heart = true; }
            if (!m->note_open)  { m->note_open = true;  render_note_window(fd, m, true); }
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            break;

        case 4: /* CHORUS 1: Symmetrical Wana Decrypt0r Hero Altar */
            push_shader(fd, SHADER_TUNNEL, 0.25f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\",\"bg\":\"#0a0208\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Wana Decrypt0r 2.0\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"COEUR\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":6}\n");
            if (m->irc_open)    { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->cups_open)   { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (m->note_open)   { unmount_id(fd, "fmo-note");  m->note_open = false; }
            if (!m->wcry_open)  { m->wcry_open = true;  render_wcry_window(fd, m, true); }
            if (!m->heart_open) { m->heart_open = true; render_heart_window(fd, m, true); opened_heart = true; }
            break;

        case 5: /* POST-CHORUS 1: 5-window 60fps DVD screensaver bounce (+ SoulseekQt!) */
            push_shader(fd, SHADER_TUNNEL, 0.30f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#05d9e8\",\"bg\":\"#050810\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":6}\n");
            if (m->irc_open)    { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (!m->wcry_open)  { m->wcry_open = true;  render_wcry_window(fd, m, true); }
            if (!m->heart_open) { m->heart_open = true; render_heart_window(fd, m, true); opened_heart = true; }
            if (!m->cups_open)  { m->cups_open = true;  render_cups_window(fd, m, true); }
            if (!m->slsk_open)  { m->slsk_open = true;  render_slsk_window(fd, m, true); }
            break;

        case 7: /* Stutter Build (1:22 -> 1:49): scrolling live dmesg -w hero console! */
            push_shader(fd, SHADER_CASCADE, 0.32f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#50fa7b\",\"bg\":\"#060a08\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"dmesg\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":4}\n");
            if (m->irc_open)   { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (!m->wcry_open) { m->wcry_open = true; render_wcry_window(fd, m, true); }
            if (!m->dmesg_open) {
                m->dmesg_open = true;
                if (m->dmesg_n == 0) {
                    dmesg_push_next(m);
                    dmesg_push_next(m);
                }
                render_dmesg_window(fd, m, true);
            }
            break;

        case 8: /* Accelerando (1:49 -> 2:01.80): dmesg kernel panic double-time + flanking alerts! */
            push_shader(fd, SHADER_CASCADE, 0.85f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\",\"bg\":\"#0f0206\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"PANIC\"}\n");
            if (!m->dmesg_open) {
                m->dmesg_open = true;
                if (m->dmesg_script_idx < 20) m->dmesg_script_idx = 20;
                dmesg_push_next(m);
                render_dmesg_window(fd, m, true);
            }
            break;

        case 10: /* CHORUS 2 CLIMAX: 5-window 60fps DVD bounce (Stage + Wana + SoulseekQt + Chrome Gmail + KiwiIRC!) */
            push_shader(fd, SHADER_TUNNEL, 0.40f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\",\"bg\":\"#0c0208\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"mon ordinateur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"<3\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":10}\n");
            if (m->cups_open)   { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->heart_open)  { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (!m->irc_open)   { m->irc_open = true;   render_irc_window(fd, m, true); }
            if (!m->wcry_open)  { m->wcry_open = true;  render_wcry_window(fd, m, true); }
            if (!m->slsk_open)  { m->slsk_open = true;  render_slsk_window(fd, m, true); }
            if (!m->gmail_open) { m->gmail_open = true; render_gmail_window(fd, m, true); }
            break;

        case 11: /* Euphoria Peak (2:17): wide synchronized orbital galaxy (SoulseekQt + Chrome Gmail + Wana + Heart!) */
            push_shader(fd, SHADER_PRISM, 0.10f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#080612\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"catmod.ing\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"par coeur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":6}\n");
            if (m->irc_open)    { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->cups_open)   { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (!m->heart_open) { m->heart_open = true; render_heart_window(fd, m, true); opened_heart = true; }
            if (!m->wcry_open)  { m->wcry_open = true;  render_wcry_window(fd, m, true); }
            if (!m->slsk_open)  { m->slsk_open = true;  render_slsk_window(fd, m, true); }
            if (!m->gmail_open) { m->gmail_open = true; render_gmail_window(fd, m, true); }
            break;

        case 13: /* Outro: strip back to solo stage */
            clear_all_pops(fd, m);
            set_overlay_type(fd, m, NULL, 0);
            if (m->irc_open)   { unmount_id(fd, "fmo-irc");   m->irc_open = false; }
            if (m->heart_open) { unmount_id(fd, "fmo-heart"); m->heart_open = false; }
            if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->cups_open)  { unmount_id(fd, "fmo-cups");  m->cups_open = false; }
            if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (m->note_open)  { unmount_id(fd, "fmo-note");  m->note_open = false; }
            if (m->id_open)    { unmount_id(fd, "fmo-id");    m->id_open = false; }
            push_shader(fd, SHADER_VOID, 0.12f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#06050a\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"06\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            break;
    }

    render_stage_window(fd, m, false);
    if (opened_stage) {
        send_canvas_palette(fd, STAGE_CV_ID);
        draw_stage_canvas(fd, m);
    }
    if (opened_heart) {
        send_canvas_palette(fd, HEART_CV_ID);
        draw_heart_canvas(fd, m);
    }
}

static void restore_desktop(int fd) {
    send_str(fd, "{\"op\":\"audio\",\"action\":\"mediaStop\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"xformReset\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#F5A9B8\",\"bg\":\"#0d0d0f\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"catmod.ing\"}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":null}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"shader\",\"preset\":\"kitty\",\"customFrag\":null,\"glitch\":0.14,\"panic\":false}\n");
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
}

/* ==================== Beat & Timeline Update ==================== */

static void step_timeline(int fd, mv_t *m) {
    int next_act = act_for_ms(m->cur_ms);
    if (next_act != m->act) {
        apply_act(fd, m, next_act);
    }

    /* Lyric cues -> KiwiIRC + kinetic overlay typography */
    int target_cue = 0;
    for (int i = 0; i < NUM_CUES; i++) {
        if (m->cur_ms >= CUES[i].ms) target_cue = i;
        else break;
    }
    if (target_cue != m->cue_idx) {
        m->cue_idx = target_cue;
        const cue_t *c = &CUES[target_cue];
        irc_add(m, c->nick, c->color, c->line);
        if (m->act != 9) {
            m->last_type_len = -1;
            if (m->irc_open)   render_irc_window(fd, m, false);
            if (m->slsk_open)  render_slsk_window(fd, m, false);
            if (m->gmail_open) render_gmail_window(fd, m, false);
            if (m->note_open)  render_note_window(fd, m, false);
            if (c->overlay_text) {
                set_overlay_type(fd, m, c->overlay_text, (m->act == 1) ? 1800 : 3200);
            }
            if (c->trigger_id) {
                show_id_popup(fd, m);
                send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\"}\n");
            }
        }
    }

    if (m->overlay_open && (m->cur_ms >= m->overlay_until_ms || m->cur_ms < m->overlay_until_ms - 6000)) {
        set_overlay_type(fd, m, NULL, 0);
    }
    int want_banner = (m->act != 9) ? banner_idx_for_ms(m->cur_ms) : -1;
    if (want_banner != m->banner_idx) {
        set_computer_banner(fd, m, want_banner);
    }
    if (m->id_open && (m->cur_ms >= m->id_until_ms || m->cur_ms < m->id_until_ms - 4000)) {
        unmount_id(fd, "fmo-id");
        m->id_open = false;
    }
    if (m->act == 13 && m->cur_ms >= 182600 && !m->end_open) {
        show_end_dialog(fd, m);
    }

    /* Smooth character-by-character live typing in Windows Notepad & Gmail Compose during calm editorial acts! */
    if ((m->note_open || (m->gmail_open && m->act == 12)) && m->act != 9) {
        const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
        int full_len = (int)strlen(cur->line);
        int elapsed = m->cur_ms - cur->ms;
        int cur_len = (elapsed < 0) ? 1 : clamp_int(elapsed / 52 + 1, 1, full_len);
        /* Step by 2 chars (~9Hz) so typing feels brisk & organic without thrashing Preact */
        int step_len = (cur_len >= full_len) ? full_len : (cur_len & ~1);
        if (step_len != m->last_type_len) {
            m->last_type_len = step_len;
            if (m->note_open) render_note_window(fd, m, false);
            if (m->gmail_open && m->act == 12) render_gmail_window(fd, m, false);
        }
    }

    /* 138.0 BPM beats */
    int beat = (int)((double)m->cur_ms / BEAT_MS);
    if (beat != m->last_beat) {
        m->last_beat = beat;
        m->kick_env = 1.0f;

        if (m->act == 4 || m->act == 5 || m->act == 10) {
            if ((beat % 4) == 0) {
                send_str(fd, (beat & 4)
                    ? "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\"}\n"
                    : "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#05d9e8\"}\n");
            }
            if (m->wcry_open) {
                m->wcry_count += 47 + (beat & 15) * 7;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
            if (m->cups_open) {
                m->cups_page = (m->cups_page + 19) % 999;
                render_cups_window(fd, m, false);
            }
        }
        /* Keep SoulseekQt & Chrome Gmail live without thrashing Preact during 60fps DVD bounce */
        if ((beat % 4) == 0) {
            if (m->slsk_open)  render_slsk_window(fd, m, false);
            if (m->gmail_open) render_gmail_window(fd, m, false);
        }

        if (m->act == 7) {
            bool fire = (m->cur_ms < 92000) ? ((beat % 2) == 0) : true;
            if (fire && m->dmesg_open) {
                dmesg_push_next(m);
                render_dmesg_window(fd, m, false);
            }
            if (m->wcry_open && (beat % 2) == 0) {
                m->wcry_count += 93;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
        }
    }

    /* Half-beats on Act 8 accelerando -> double-time dmesg kernel panic + flanking edge alerts! */
    int hb = (int)((double)m->cur_ms / (BEAT_MS * 0.5));
    if (hb != m->last_hb) {
        m->last_hb = hb;
        if (m->act == 8) {
            m->kick_env = 0.85f;
            if (m->dmesg_open) {
                if (m->dmesg_script_idx < 20) m->dmesg_script_idx = 20;
                dmesg_push_next(m);
                render_dmesg_window(fd, m, false);
            }
            if ((hb % 2) == 0) spawn_solitaire_step(fd, m, (hb / 2) % MAX_POPS);
            if (m->wcry_open) {
                m->wcry_count += 181;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
        }
    }

    /* Up to 60fps dt-scaled GPU window motion + staggered 15fps 3D software canvases + 1Hz transport */
    uint64_t now = mono_ms();
    if (m->act != 9 && (m->last_motion_ms == 0 || now - m->last_motion_ms >= 14)) {
        float dt = (m->last_motion_ms == 0)
            ? 1.0f
            : clamp_f((float)(now - m->last_motion_ms) / 33.333f, 0.35f, 2.2f);
        m->last_motion_ms = now;
        step_motion(fd, m, dt);
    }
    /* Stagger stage & heart 3D rasterizers by 33ms so both never spike the same frame! */
    if (m->act != 9 && now - m->last_stage_cv_ms >= 66) {
        m->last_stage_cv_ms = now;
        draw_stage_canvas(fd, m);
    } else if (m->act != 9 && m->heart_open && now - m->last_heart_cv_ms >= 66 && now - m->last_stage_cv_ms >= 28) {
        m->last_heart_cv_ms = now;
        draw_heart_canvas(fd, m);
    }
    int disp_sec = m->cur_ms / 1000;
    if (m->stage_open && disp_sec != m->last_disp_sec) {
        m->last_disp_sec = disp_sec;
        render_stage_window(fd, m, false);
    }
}

/* ==================== Event Dispatch ==================== */

static void irc_rebuild_for_ms(mv_t *m, int ms) {
    m->irc_n = 0;
    int target = 0;
    for (int i = 0; i < NUM_CUES; i++) {
        if (ms >= CUES[i].ms) {
            target = i;
            const cue_t *c = &CUES[i];
            if (m->irc_n >= MAX_IRC_LINES) {
                memmove(&m->irc[0], &m->irc[1], sizeof(irc_msg_t) * (MAX_IRC_LINES - 1));
                m->irc_n = MAX_IRC_LINES - 1;
            }
            irc_msg_t *it = &m->irc[m->irc_n++];
            fmt_mmss(c->ms, it->ts, sizeof(it->ts));
            it->nick = c->nick;
            it->color = c->color;
            it->text = c->line;
        } else break;
    }
    m->cue_idx = target;
}

static void handle_event(int fd, mv_t *m, const char *line) {
    char ev[32] = {0}, id[64] = {0}, surf[64] = {0};
    json_get_str(line, "event", ev, sizeof(ev));
    json_get_str(line, "id", id, sizeof(id));
    json_get_str(line, "surfaceId", surf, sizeof(surf));

    if (strcmp(ev, "media") == 0) {
        int ms = 0, dur = 0, b = 0, md = 0, hi = 0, pk = 0;
        if (json_get_int(line, "ms", &ms)) m->cur_ms = ms;
        if (json_get_int(line, "durationMs", &dur) && dur > 0) m->dur_ms = dur;
        if (json_get_int(line, "bass", &b)) m->bass = b;
        if (json_get_int(line, "mid", &md)) m->mid = md;
        if (json_get_int(line, "high", &hi)) m->high = hi;
        if (json_get_int(line, "peak", &pk)) m->peak = pk;
        if (strstr(line, "\"ended\":true") != NULL) {
            m->ended = true;
            g_stop = 1;
        }
        return;
    }

    if (strcmp(ev, "close") == 0) {
        if (strcmp(surf, "fmo-stage") == 0 || strcmp(surf, "fmo-silence") == 0 || strcmp(surf, "fmo-end") == 0) {
            g_stop = 1;
        } else if (strcmp(surf, "fmo-irc") == 0)   { m->irc_open = false; }
        else if (strcmp(surf, "fmo-heart") == 0)   { m->heart_open = false; }
        else if (strcmp(surf, "fmo-wcry") == 0)    { m->wcry_open = false; }
        else if (strcmp(surf, "fmo-cups") == 0)    { m->cups_open = false; }
        else if (strcmp(surf, "fmo-id") == 0)      { m->id_open = false; }
        else if (strcmp(surf, "fmo-dmesg") == 0)   { m->dmesg_open = false; }
        else if (strcmp(surf, "fmo-slsk") == 0)    { m->slsk_open = false; }
        else if (strcmp(surf, "fmo-gmail") == 0)   { m->gmail_open = false; }
        else if (strcmp(surf, "fmo-note") == 0)    { m->note_open = false; }
        return;
    }

    if (strcmp(ev, "resize") == 0 && strcmp(surf, "fmo-stage") == 0) {
        int w = 0, h = 0;
        if (json_get_int(line, "width", &w) && w > 100) m->bodies[BODY_STAGE].w = (float)w;
        if (json_get_int(line, "height", &h) && h > 100) m->bodies[BODY_STAGE].h = (float)h;
        return;
    }

    if (strcmp(ev, "click") == 0) {
        if (strcmp(id, "fmo:stop") == 0) {
            g_stop = 1;
            return;
        }
        if (strcmp(id, "fmo:toggle") == 0) {
            m->paused = !m->paused;
            send_str(fd, m->paused
                ? "{\"op\":\"audio\",\"action\":\"mediaPause\"}\n"
                : "{\"op\":\"audio\",\"action\":\"mediaResume\"}\n");
            render_stage_window(fd, m, false);
            return;
        }
        if (strcmp(id, "fmo:seek") == 0) {
            int cx = 0, cw = 0;
            json_get_int(line, "x", &cx);
            if (!json_get_int(line, "w", &cw) || cw <= 0) cw = (int)m->bodies[BODY_STAGE].w;
            cx = clamp_int(cx, 0, cw);
            int target_ms = (int)(((int64_t)cx * TRACK_DUR_MS) / cw);
            m->cur_ms = target_ms;
            m->last_beat = -1;
            m->last_hb = -1;
            m->last_disp_sec = -1;
            irc_rebuild_for_ms(m, target_ms);
            if (target_ms < 109900) { m->dmesg_n = 0; m->dmesg_script_idx = 0; }
            char sk[96];
            snprintf(sk, sizeof(sk), "{\"op\":\"audio\",\"action\":\"mediaSeek\",\"ms\":%d}\n", target_ms);
            send_str(fd, sk);
            step_timeline(fd, m);
            if (m->irc_open)   render_irc_window(fd, m, false);
            if (m->slsk_open)  render_slsk_window(fd, m, false);
            if (m->gmail_open) render_gmail_window(fd, m, false);
            render_stage_window(fd, m, false);
            return;
        }
        if (strncmp(id, "fmo:jump:", 9) == 0) {
            int target_ms = atoi(id + 9);
            m->cur_ms = target_ms;
            m->last_beat = -1;
            m->last_hb = -1;
            m->last_disp_sec = -1;
            irc_rebuild_for_ms(m, target_ms);
            if (target_ms <= 82350) { m->dmesg_n = 0; m->dmesg_script_idx = 0; }
            char sk[96];
            snprintf(sk, sizeof(sk), "{\"op\":\"audio\",\"action\":\"mediaSeek\",\"ms\":%d}\n", target_ms);
            send_str(fd, sk);
            if (m->paused) {
                m->paused = false;
                send_str(fd, "{\"op\":\"audio\",\"action\":\"mediaResume\"}\n");
            }
            step_timeline(fd, m);
            if (m->irc_open)   render_irc_window(fd, m, false);
            if (m->slsk_open)  render_slsk_window(fd, m, false);
            if (m->gmail_open) render_gmail_window(fd, m, false);
            render_stage_window(fd, m, false);
            return;
        }
    }
}

int main(void) {
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    signal(SIGPIPE, SIG_IGN);

    int fd = open("/dev/dom0", O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "fmo: cannot open /dev/dom0: %s\n", strerror(errno));
        return 1;
    }

    int vp_w = 1440, vp_h = 900;
    send_str(fd, "{\"op\":\"query\",\"reqId\":\"fmo\"}\n");
    {
        struct pollfd qfd = { .fd = fd, .events = POLLIN };
        if (poll(&qfd, 1, 150) > 0 && (qfd.revents & POLLIN)) {
            char qbuf[8192];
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

    mv_t m;
    memset(&m, 0, sizeof(m));
    m.vp_w = vp_w > 320 ? vp_w : 1440;
    m.vp_h = vp_h > 240 ? vp_h : 900;
    m.dur_ms = TRACK_DUR_MS;
    m.cue_idx = 0;
    m.last_beat = -1;
    m.last_hb = -1;
    m.last_disp_sec = -1;
    m.last_stage_scale = 1.0f;
    m.banner_idx = -1;
    m.wcry_count = 138;
    m.cups_page = 1;

    float sx = clamp_f(((float)m.vp_w - 480.0f) * 0.5f, 16.0f, (float)m.vp_w - 496.0f);
    float sy = clamp_f(((float)m.vp_h - 310.0f) * 0.5f, 68.0f, (float)m.vp_h - 360.0f);

    /* Clean base boxes + distinct diagonal DVD-bounce velocities */
    init_body(&m, BODY_STAGE, sx, sy,                                      480.0f, 308.0f,  6.2f,  4.7f, 2);
    init_body(&m, BODY_IRC,   clamp_f((float)m.vp_w - 450.0f, 16.0f, 990.0f), sy, 430.0f, 282.0f, -7.4f,  5.6f, 1);
    init_body(&m, BODY_HEART, clamp_f((float)m.vp_w - 260.0f, 16.0f, 1180.0f), 80.0f, 216.0f, 202.0f, -9.2f,  7.0f, 0);
    init_body(&m, BODY_WCRY,  36.0f, 76.0f,                                498.0f, 272.0f,  7.8f,  6.1f, 0);
    init_body(&m, BODY_CUPS,  clamp_f((float)m.vp_w - 310.0f, 16.0f, 1130.0f), clamp_f((float)m.vp_h - 190.0f, 90.0f, 720.0f), 286.0f, 118.0f, -8.4f, -6.4f, 3);
    init_body(&m, BODY_ID,    clamp_f(((float)m.vp_w - 270.0f) * 0.5f, 16.0f, 1140.0f), 220.0f, 270.0f, 148.0f, 0.0f, 0.0f, 1);
    init_body(&m, BODY_DMESG, clamp_f(((float)m.vp_w - 660.0f) * 0.5f, 16.0f, 760.0f), 74.0f, 660.0f, 368.0f, 0.0f, 0.0f, 3);
    init_body(&m, BODY_SLSK,  clamp_f((float)m.vp_w - 548.0f, 16.0f, 890.0f), 92.0f, 524.0f, 286.0f, -6.8f, 5.2f, 4);
    init_body(&m, BODY_GMAIL, 42.0f, clamp_f((float)m.vp_h - 360.0f, 84.0f, 520.0f), 506.0f, 318.0f, 7.1f, -5.8f, 5);
    init_body(&m, BODY_NOTE,  48.0f, clamp_f((float)m.vp_h - 270.0f, 180.0f, 600.0f), 436.0f, 206.0f, 5.5f, -4.4f, 2);

    irc_add(&m, CUES[0].nick, CUES[0].color, CUES[0].line);

    printf("fmo: playing %s over /dev/dom0 (ctrl-c or close window to stop)\n", AUDIO_URL);
    fflush(stdout);

    /* Clear built-in desktop clutter cleanly so the MV owns the stage */
    hide_builtin_desktop(fd);

    char play_cmd[160];
    snprintf(play_cmd, sizeof(play_cmd), "{\"op\":\"audio\",\"action\":\"mediaPlay\",\"url\":\"%s\"}\n", AUDIO_URL);
    send_str(fd, play_cmd);
    apply_act(fd, &m, 1);

    /* Switch /dev/dom0 to O_NONBLOCK so we drain ALL queued packets per wakeup (zero RX backlog!) */
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) fcntl(fd, F_SETFL, fl | O_NONBLOCK);

    char rbuf[8192];
    size_t rlen = 0;

    while (!g_stop) {
        struct pollfd pfd = { .fd = fd, .events = POLLIN, .revents = 0 };
        int pr = poll(&pfd, 1, 200);
        if (pr < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (pr > 0 && (pfd.revents & POLLIN)) {
            bool got_media = false;
            for (;;) {
                ssize_t r = read(fd, rbuf + rlen, sizeof(rbuf) - 1 - rlen);
                if (r > 0) {
                    rlen += (size_t)r;
                    rbuf[rlen] = '\0';
                    char *start = rbuf, *nl;
                    while ((nl = strchr(start, '\n')) != NULL) {
                        *nl = '\0';
                        if (nl > start) {
                            if (strstr(start, "\"event\":\"media\"") != NULL) got_media = true;
                            handle_event(fd, &m, start);
                        }
                        start = nl + 1;
                    }
                    size_t rem = (size_t)((rbuf + rlen) - start);
                    if (rem > 0 && start != rbuf) memmove(rbuf, start, rem);
                    rlen = rem;
                } else {
                    if (r == 0) g_stop = 1;
                    break; /* EAGAIN/EWOULDBLOCK: RX ring completely drained! */
                }
            }
            /* Coalesce ALL drained media ticks: step/render ONCE for the exact latest timestamp! */
            if (got_media && !g_stop) {
                step_timeline(fd, &m);
            }
        }
    }

    restore_desktop(fd);
    close(fd);
    return 0;
}
