/*
 * fmo — directed /dev/dom0 music video for
 *       Ninajirachi & Cannelle — "Fuck Mon Ordinateur" (138.0 BPM, 185.47s)
 *
 * Multi-act native-OS & internet-collage architecture:
 *   - Act 0  (0:00.0): Pure black STROBE WARNING card
 *   - Act 1  (0:02.1): Lived-in desktop snaps in (Discord + Notepad + Wikipedia/Userboxes) + 0:05.10 banner
 *   - Act 2  (0:13.7): Verse 1A — Discord live chat, live-typing Notepad, Wikipedia/Userboxes, Google/Dictionary on "il sait"
 *   - Act 3  (0:27.5): Verse 1B — Escalating desktop + beat-synced internet collage cards
 *   - Act 4  (0:41.1): Chorus 1 — Wana Decrypt0r + 8-slot rapid-fire kinetic collage word-slam storm + banners
 *   - Act 5  (0:54.9): Post-Chorus 1 — 60fps DVD wall-bounce (Discord, SoulseekQt, Wana, Wikipedia, Notepad) + collage stabs
 *   - Act 6  (1:08.5): Verse 2 — Eye of the storm (SoulseekQt live FLAC selection + Chrome // Gmail live inbox/compose)
 *   - Act 7  (1:22.3): Stutter Build — Stark dark dmesg -w kernel log console + Wana Decrypt0r + collage stabs
 *   - Act 8  (1:49.9): Accelerando — Double-time dmesg kernel panic + cascading Win10 Red-X error dialogs
 *   - Act 9  (2:01.8): Pure #000000 dead-silence blackout ("ca va ? _")
 *   - Act 10 (2:03.4): Chorus 2 Climax — 60fps bouncing full OS suite + double-density 8-slot collage storm + banners
 *   - Act 11 (2:17.2): World Shift (Euphoria Peak) — All windows vanish -> full-bleed luminous shader + razor-thin telemetry HUD + banners
 *   - Act 12 (2:30.9): Final Groove — Clean Chrome // Gmail live-compose + Discord + SoulseekQt
 *   - Act 13 (2:57.5): Hard cut to raw 60fps GPU B&W analog TV static snow
 *   - Act 14 (2:59.5): Pitch-black Windows XP boot screen outro ("Ordinateur XP Professional")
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

#define AUDIO_URL "/vm/assets/fmo.m4a"
#define TRACK_DUR_MS 185470
#define BEAT_MS 434.7826087 /* 138.0 BPM */

#define JBUF_CAP 131072
#define MAX_COLS 8
#define MAX_CHAT_LINES 16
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

/* ==================== 5 Distinct Multi-Act WebGL2 Shaders ==================== */

/* 1. Desktop backdrop: deep slate-midnight monitor canvas so crisp native OS windows pop */
static const char *SHADER_DESKTOP =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=uv-0.5;\n"
    "  vec3 col=mix(vec3(0.032,0.036,0.062),vec3(0.065,0.048,0.095),1.0-uv.y);\n"
    "  float halo=exp(-dot(p-vec2(0.0,0.08),p-vec2(0.0,0.08))*4.2);\n"
    "  col+=vec3(0.10,0.16,0.28)*halo*(0.55+u_bass*0.45);\n"
    "  col+=vec3(0.18,0.07,0.14)*exp(-dot(p+vec2(0.28,-0.18),p+vec2(0.28,-0.18))*5.5)*(0.4+u_energy*0.4);\n"
    "  float gx=smoothstep(0.994,1.0,fract(uv.x*24.0));\n"
    "  float gy=smoothstep(0.994,1.0,fract(uv.y*14.0));\n"
    "  col+=vec3(0.06,0.08,0.14)*(gx+gy)*0.45;\n"
    "  float scan=sin(gl_FragCoord.y*3.14159)*0.5+0.5;\n"
    "  col*=1.0-0.08*scan;\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 2. Collage Storm & DVD Drop: stark brutalist obsidian grid + sharp monochrome/crimson beat flashes (no synthwave tunnel!) */
static const char *SHADER_COLLAGE =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=uv-0.5;\n"
    "  float gx=smoothstep(0.992,1.0,fract(uv.x*16.0));\n"
    "  float gy=smoothstep(0.992,1.0,fract(uv.y*9.0));\n"
    "  float crossX=exp(-abs(p.x)*220.0);\n"
    "  float crossY=exp(-abs(p.y)*140.0);\n"
    "  float hit=smoothstep(0.55,0.95,u_bass);\n"
    "  vec3 col=vec3(0.022,0.024,0.032);\n"
    "  col+=vec3(0.07,0.08,0.12)*(gx+gy)*(0.65+hit*0.8);\n"
    "  col+=vec3(0.18,0.22,0.34)*(crossX+crossY)*(0.35+hit*0.65);\n"
    "  float edge=smoothstep(0.46,0.50,max(abs(p.x),abs(p.y)));\n"
    "  col+=mix(vec3(0.85,0.06,0.22),vec3(0.75,0.85,1.0),step(0.5,fract(u_time*1.15)))*edge*hit*0.45;\n"
    "  float scan=sin(gl_FragCoord.y*3.14159)*0.5+0.5;\n"
    "  col*=1.0-0.08*scan;\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 3. Build / Accelerando: stark obsidian-to-crimson critical alert backdrop */
static const char *SHADER_CASCADE =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=uv-0.5;\n"
    "  float gx=smoothstep(0.992,1.0,fract(uv.x*18.0));\n"
    "  float gy=smoothstep(0.992,1.0,fract(uv.y*10.0));\n"
    "  float r=length(p);\n"
    "  float edge=smoothstep(0.32,0.78,r);\n"
    "  vec3 col=mix(vec3(0.024,0.026,0.036),vec3(0.08,0.012,0.022),u_glitch);\n"
    "  col+=mix(vec3(0.08,0.12,0.22),vec3(0.55,0.08,0.16),u_glitch)*(gx+gy)*(0.6+u_bass*0.7);\n"
    "  col+=vec3(0.75,0.06,0.16)*edge*(0.15+u_glitch*0.38)*(0.5+0.5*u_bass);\n"
    "  float scan=sin(gl_FragCoord.y*3.14159)*0.5+0.5;\n"
    "  col*=1.0-0.08*scan;\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 4. Act 11 World Shift (Euphoria Peak HUD): luminous sunlit sky / lens-flare volumetric horizon! */
static const char *SHADER_HUD_EUPHORIA =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "void main(){\n"
    "  vec2 uv=gl_FragCoord.xy/u_res;\n"
    "  vec2 p=(uv-0.5)*vec2(u_res.x/u_res.y,1.0);\n"
    "  vec2 sun=vec2(0.18*sin(u_time*0.42),0.14+0.05*cos(u_time*0.65));\n"
    "  vec2 d=p-sun;\n"
    "  float dist=length(d);\n"
    "  float ang=atan(d.y,d.x);\n"
    "  float rays=pow(0.5+0.5*sin(ang*10.0+u_time*0.9),3.0)*exp(-dist*1.9);\n"
    "  float rays2=pow(0.5+0.5*cos(ang*6.0-u_time*0.6),4.0)*exp(-dist*1.4);\n"
    "  vec3 skyTop=vec3(0.05,0.09,0.24);\n"
    "  vec3 skyMid=vec3(0.16,0.28,0.56);\n"
    "  vec3 horizon=vec3(0.54,0.46,0.72);\n"
    "  vec3 col=mix(horizon,skyMid,smoothstep(0.15,0.55,uv.y));\n"
    "  col=mix(col,skyTop,smoothstep(0.52,1.0,uv.y));\n"
    "  float cloud=sin(uv.x*7.0+u_time*0.35)*cos(uv.y*9.0-u_time*0.22)+0.5*sin(uv.x*15.0-uv.y*11.0+u_time*0.5);\n"
    "  col+=vec3(0.28,0.34,0.52)*smoothstep(0.2,1.2,cloud)*0.28;\n"
    "  float flare=exp(-dist*4.8)*(0.75+u_bass*0.55);\n"
    "  float streak=exp(-abs(d.y)*42.0)*exp(-abs(d.x)*1.8)*(0.45+u_energy*0.5);\n"
    "  float vbeam=exp(-abs(p.x-sun.x*0.3)*85.0)*0.32;\n"
    "  col+=vec3(0.95,0.92,1.0)*flare;\n"
    "  col+=vec3(0.74,0.88,1.0)*(rays*0.55+rays2*0.35)*(0.6+u_bass*0.6);\n"
    "  col+=vec3(0.96,0.54,0.82)*streak;\n"
    "  col+=vec3(0.92,0.38,0.88)*vbeam;\n"
    "  float hz=exp(-abs(uv.y-0.22)*36.0)*(0.35+u_bass*0.35);\n"
    "  col+=vec3(0.50,0.82,1.0)*hz;\n"
    "  float gx=smoothstep(0.992,1.0,fract(uv.x*18.0));\n"
    "  float gy=smoothstep(0.992,1.0,fract(uv.y*10.0));\n"
    "  col+=vec3(0.45,0.62,0.98)*(gx+gy)*0.12;\n"
    "  col*=1.0-0.18*length(uv-0.5);\n"
    "  fragColor=vec4(clamp(col,0.0,1.0),1.0);\n"
    "}\n";

/* 5. Act 13 Raw Analog TV Static Snow (hard cut straight before XP boot screen!) */
static const char *SHADER_STATIC =
    "#version 300 es\nprecision highp float;\n"
    "uniform vec2 u_res; uniform float u_time; uniform float u_glitch;\n"
    "uniform float u_bass; uniform float u_energy; out vec4 fragColor;\n"
    "float hash(vec2 p){return fract(sin(dot(p,vec2(127.1,311.7)))*43758.5453123);}\n"
    "void main(){\n"
    "  vec2 px=floor(gl_FragCoord.xy*0.5);\n"
    "  float t=floor(u_time*48.0);\n"
    "  float n=hash(px+vec2(t*13.7,t*7.3));\n"
    "  float tear=step(0.92,hash(vec2(floor(gl_FragCoord.y*0.18),t)));\n"
    "  float bar=smoothstep(0.06,0.0,abs(fract(gl_FragCoord.y/u_res.y-u_time*1.4)-0.5));\n"
    "  float v=step(0.46,n)*0.92 + tear*0.45 + bar*0.25;\n"
    "  float scan=0.82+0.18*sin(gl_FragCoord.y*3.14159);\n"
    "  v=clamp(v*scan,0.0,1.0);\n"
    "  fragColor=vec4(vec3(v),1.0);\n"
    "}\n";

/* ==================== Raw Lyrics & Assets (Zero Slop) ==================== */

typedef struct {
    int ms;
    const char *nick;
    const char *color;
    const char *line;
    const char *slam_word; /* giant cropped collage slam word on cue (or NULL) */
    bool trigger_search;
} cue_t;

static const cue_t CUES[] = {
    {      0, "*",          "#8be9fd", "fuck mon ordinateur", NULL, false },
    {   2100, "ordinateur", "#f5a9b8", "fuck mon ordinateur", NULL, false },
    {   5100, "ordinateur", "#05d9e8", "i love my computer", NULL, false },
    {   6900, "ordinateur", "#5bcefa", "j'ai envie de fuck...", NULL, false },
    {  10400, "ordinateur", "#f5a9b8", "qu'est-ce que tu veux ecouter ?", "PAR COEUR", false },

    {  13750, "kitty",      "#f5a9b8", "j'ai envie de fuck mon ordinateur", NULL, false },
    {  17200, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    {  20650, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  24100, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    {  27550, "kitty",      "#f5a9b8", "j'ai envie de fuck mon ordinateur", "MON ORDINATEUR", false },
    {  31000, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", "PAR COEUR", false },
    {  34500, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  37900, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", "MON COEUR", false },

    {  41150, "ordinateur", "#ff5555", "fuck mon ordinateur", "ORDINATEUR", false },
    {  44600, "ordinateur", "#ff2a6d", "personne d'autre ne me connait par coeur", "PAR COEUR", false },
    {  48050, "kitty",      "#f5a9b8", "mon ordinateur", "MON ORDINATEUR", false },
    {  54900, "ordinateur", "#05d9e8", "i love my computer", NULL, false },
    {  61800, "ordinateur", "#f5a9b8", "all my friends are inside it", "ALL MY FRIENDS", false },

    {  68550, "kitty",      "#f5a9b8", "j'ai envie de fuck mon ordinateur", NULL, false },
    {  72000, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    {  75500, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    {  78950, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    {  82350, "ordinateur", "#ff2a6d", "j'ai envie de -- j'ai envie de --", "J'AI ENVIE", false },
    {  96150, "ordinateur", "#ff5555", "personne d'autre", "PAR COEUR", false },
    { 109900, "ordinateur", "#ff2a6d", "mon ordi / mon ordi / mon ordi", "MON ORDI", false },

    { 121800, "ordinateur", "#ffffff", "ca va ?", NULL, false },

    { 123450, "ordinateur", "#ff2a6d", "mon ordinateur", "MON ORDINATEUR", false },
    { 126900, "ordinateur", "#05d9e8", "car personne d'autre ne me connait par coeur", "PAR COEUR", false },
    { 130350, "kitty",      "#f5a9b8", "i love my computer", NULL, false },
    { 137250, "ordinateur", "#f5a9b8", "all my friends are inside it", NULL, false },

    { 150900, "kitty",      "#f5a9b8", "j'ai envie de fuck mon ordinateur", NULL, false },
    { 154350, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    { 157800, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    { 161250, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },
    { 164700, "kitty",      "#f5a9b8", "j'ai envie de fuck mon ordinateur", NULL, false },
    { 168150, "kitty",      "#f5a9b8", "car personne d'autre ne me connait par coeur", NULL, false },
    { 171600, "ordinateur", "#5bcefa", "comment je m'appelle -- il sait", "IL SAIT", true },
    { 175050, "kitty",      "#f5a9b8", "et personne d'autre ne peut avoir mon coeur", NULL, false },

    { 177500, "ordinateur", "#f5a9b8", "j'ai envie de fuck...", NULL, false },
    { 179500, "ordinateur", "#ffffff", "qu'est-ce que tu veux ecouter ?", NULL, false },
};
static const int NUM_CUES = (int)(sizeof(CUES) / sizeof(CUES[0]));

static const char *WCRY_FILES[] = {
    "/home/kitty/Documents/coeur.txt.WNCRY",
    "/home/kitty/Music/06_fmo.flac.WNCRY",
    "/home/kitty/Pictures/friends.png.WNCRY",
    "/home/kitty/.ssh/known_hosts.WNCRY",
    "/etc/nix/nix.conf.WNCRY",
    "/home/kitty/.config/discord/settings.json.WNCRY",
    "/home/kitty/Desktop/notes.txt.WNCRY",
    "/etc/hostname.WNCRY",
};
static const int NUM_WCRY_FILES = (int)(sizeof(WCRY_FILES) / sizeof(WCRY_FILES[0]));

/* Cropped editorial dictionary / encyclopedia collage vocabulary */
typedef struct {
    const char *big;
    const char *sub;
    const char *bg;
    const char *fg;
    const char *accent;
} slam_card_t;

static const slam_card_t SLAM_CARDS[] = {
    { "MON",            "possessive · /mɔ̃/",                       "#ffffff", "#111111", "#3366cc" },
    { "ORDINATEUR",     "noun (m.) · /ɔʁ.di.na.tœʁ/",             "#f8f9fa", "#000000", "#d93025" },
    { "IL SAIT",        "savoir · 3rd person singular",           "#0b0d14", "#5bcefa", "#ff2a6d" },
    { "PAR COEUR",      "by heart · [citation needed]",           "#fff7fa", "#1a0812", "#ff2a6d" },
    { "J'AI ENVIE",     "About 138,000,000 results (0.31 s)",     "#ffffff", "#202124", "#1a73e8" },
    { "PERSONNE",       "pronoun · nobody",                       "#111318", "#ffffff", "#f5a9b8" },
    { "MON COEUR",      "noun (m.) · /kœʁ/",                      "#1a0510", "#ff85b3", "#5bcefa" },
    { "ALL MY FRIENDS", "are inside it",                          "#090e1c", "#ffffff", "#50fa7b" },
    { "I LOVE MY",      "computer",                               "#fefce8", "#111111", "#ea580c" },
    { "CA VA ?",        "interjection · how are you?",            "#05070a", "#ffffff", "#5bcefa" },
};
static const int NUM_SLAM_CARDS = (int)(sizeof(SLAM_CARDS) / sizeof(SLAM_CARDS[0]));

/* Authentic Wikipedia Userboxes */
typedef struct {
    const char *id;
    const char *id_bg;
    const char *id_fg;
    const char *body;
    const char *body_bg;
    const char *border;
} userbox_t;

static const userbox_t USERBOXES[] = {
    { "???", "#222222", "#ffffff", "This user may be alive or dead.",         "#f0f0f0", "#555555" },
    { "<3",  "#ff2a6d", "#ffffff", "This user loves their computer.",         "#fff0f5", "#ff2a6d" },
    { "fr",  "#1a4d8f", "#ffffff", "Cet utilisateur parle francais.",         "#eef4ff", "#1a4d8f" },
    { "!",   "#0c7792", "#ffffff", "This user is inside your computer.",      "#e6f9ff", "#0c7792" },
    { "?",   "#4a1d6a", "#ffffff", "This user knows your name.",              "#f6efff", "#4a1d6a" },
    { "06",  "#2a62d8", "#ffffff", "All of this user's friends are online.",  "#edf3ff", "#2a62d8" },
};
static const int NUM_USERBOXES = (int)(sizeof(USERBOXES) / sizeof(USERBOXES[0]));

static const char *ERR_TITLES[] = {
    "ordinateur.exe - Application Error",
    "coeur.dll",
    "explorer.exe",
    "svchost.exe",
    "C:\\Users\\kitty\\coeur.txt",
    "System32",
};
static const char *ERR_TEXTS[] = {
    "The instruction at 0x00007ff8 referenced memory at 0x00000000. The memory could not be read.",
    "personne d'autre ne me connait par coeur",
    "comment je m'appelle -- il sait",
    "Cannot access C:\\Users\\kitty\\coeur.txt: Access is denied.",
    "All my friends are inside it.",
    "mon ordi / mon ordi / mon ordinateur",
    "A fatal exception 0E has occurred at 0028:C0011E36.",
    "ca va ?",
};

/* Authentic Windows Event Viewer (eventvwr.msc) System log escalation for Act 7 & Act 8 */
typedef struct {
    int level; /* 0 = Information, 1 = Warning, 2 = Error, 3 = Critical */
    int event_id;
    const char *source;
    const char *msg;
} dmesg_entry_t;

static const dmesg_entry_t DMESG_SCRIPT[] = {
    { 0, 6005, "EventLog",                "The Event log service was started on CATMOD-PC." },
    { 0, 7036, "Service Control Manager", "j'ai envie de -- j'ai envie de --" },
    { 0, 4624, "Security-Auditing",       "An account was successfully logged on. Account Name: kitty" },
    { 0, 7036, "Service Control Manager", "The Ordinateur Audio service entered the running state." },
    { 0,  138, "Ordinateur",              "car personne d'autre ne me connait par coeur" },
    { 0,   12, "Kernel-General",          "The operating system started at system time 2026-12-24." },
    { 0,  138, "Ordinateur",              "comment je m'appelle -- il sait" },
    { 0, 4201, "Tcpip",                   "Network adapter connected (1000 Mbps full-duplex)." },
    { 1, 1014, "DNS Client Events",       "Name resolution for ordinateur.local timed out after none of the configured servers responded." },
    { 0,  138, "Ordinateur",              "et personne d'autre ne peut avoir mon coeur" },
    { 1,  153, "disk",                    "The IO operation at logical block address 0x00000006 for Disk 0 was retried." },
    { 0,  138, "Ordinateur",              "mon ordi -- mon ordinateur" },
    { 1,   50, "Ntfs",                    "Delayed Write Failed for C:\\Users\\kitty\\Documents\\coeur.txt." },
    { 1, 2004, "Resource-Exhaustion",     "Windows successfully diagnosed a low virtual memory condition: ordinateur.exe." },
    { 1, 7031, "Service Control Manager", "The coeur.dll service terminated unexpectedly. It has done this 6 time(s)." },
    { 0,  138, "Ordinateur",              "personne d'autre -- personne d'autre" },
    { 1,  129, "storahci",                "Reset to device, \\Device\\RaidPort0, was issued." },
    { 1, 4101, "Display",                 "Display driver stopped responding and has successfully recovered." },
    { 1, 7009, "Service Control Manager", "A timeout was reached (30000 ms) while waiting for ordinateur.exe." },
    { 1,  138, "Ordinateur",              "j'ai envie de fuck mon ordinateur" },
    { 2, 1000, "Application Error",       "Faulting application name: ordinateur.exe, version: 0.6.138.0, faulting module: coeur.dll." },
    { 2, 1000, "Application Error",       "Exception code: 0xc0000005. Fault offset: 0x0000000000000006." },
    { 2, 7034, "Service Control Manager", "The Ordinateur Core service terminated unexpectedly." },
    { 2, 1001, "Windows Error Reporting", "Fault bucket 0x06_PAR_COEUR, type 0: mon_ordinateur.exe" },
    { 2,   55, "Ntfs",                    "A corruption was discovered in the file system structure on volume C:." },
    { 2, 1000, "Application Error",       "Faulting process id: 0x2a. Faulting path: C:\\Users\\kitty\\ordinateur.exe" },
    { 2,  138, "Ordinateur",              "mon ordi / mon ordi / mon ordinateur" },
    { 2, 6008, "EventLog",                "The previous system shutdown at 01:55:06 was unexpected." },
    { 3,   41, "Kernel-Power",            "The system has rebooted without cleanly shutting down first (BugcheckCode 0x06)." },
    { 3, 1001, "BugCheck",                "The computer has rebooted from a bugcheck: 0x00000006 (par_coeur.sys)." },
    { 3,   41, "Kernel-Power",            "Critical: personne d'autre ne peut avoir mon coeur." },
    { 3,   41, "Kernel-Power",            "System halted: mon ordinateur." },
};
static const int NUM_DMESG_SCRIPT = (int)(sizeof(DMESG_SCRIPT) / sizeof(DMESG_SCRIPT[0]));

/* ==================== Bodies (All Authentic Native-OS / Web Windows) ==================== */

#define BODY_DISCORD 0
#define BODY_NOTE    1
#define BODY_WIKI    2
#define BODY_SEARCH  3
#define BODY_SLSK    4
#define BODY_GMAIL   5
#define BODY_WCRY    6
#define BODY_DMESG   7
#define NUM_BODIES   8

static const char *BODY_IDS[NUM_BODIES] = {
    "fmo-discord", "fmo-note", "fmo-wiki", "fmo-search", "fmo-slsk", "fmo-gmail", "fmo-wcry", "fmo-dmesg",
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
} chat_msg_t;

typedef struct {
    char ts[24];
    int level;
    int event_id;
    const char *source;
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
    int banner_idx;

    int col_step;
    int col_mask;
    int col_clear_ms;
    int search_until_ms;
    uint64_t invert_until_ms;
    bool invert_on;

    int wcry_count;
    int wcry_file_idx;

    chat_msg_t chat[MAX_CHAT_LINES];
    int chat_n;

    dmesg_line_t dmesg[MAX_DMESG_LINES];
    int dmesg_n;
    int dmesg_script_idx;

    bool ctrl_open;
    bool strobe_open;
    bool discord_open;
    bool note_open;
    bool wiki_open;
    bool search_open;
    bool slsk_open;
    bool gmail_open;
    bool wcry_open;
    bool dmesg_open;
    bool silence_open;
    bool hud_open;
    bool xp_open;

    int last_type_len;
    int last_disp_sec;
    float kick_env;
    float last_stage_scale;
    body_t bodies[NUM_BODIES];
    uint64_t last_motion_ms;
} mv_t;

static char g_jbuf[JBUF_CAP];

static int act_for_ms(int ms) {
    if (ms < 2100)   return 0;  /* strobe warning card on pure black */
    if (ms < 13750)  return 1;  /* intro: real desktop snaps in + 0:05.10 banner */
    if (ms < 27550)  return 2;  /* verse 1a: Discord + Notepad + Wikipedia + Google on il sait */
    if (ms < 41150)  return 3;  /* verse 1b: escalating desktop + collage stabs */
    if (ms < 54900)  return 4;  /* chorus 1: Wana Decrypt0r + 8-slot Infohazard collage storm */
    if (ms < 68550)  return 5;  /* post-chorus 1: 60fps DVD bounce + collage stabs */
    if (ms < 82350)  return 6;  /* verse 2: eye of the storm (SoulseekQt + Chrome Gmail) */
    if (ms < 109900) return 7;  /* stutter build: dmesg -w hero + Wana + collage stabs */
    if (ms < 121800) return 8;  /* accelerando: double-time dmesg panic + Win10 Red-X cascade */
    if (ms < 123450) return 9;  /* dead silence blackout ("ca va ? _") */
    if (ms < 137250) return 10; /* chorus 2 climax: 60fps DVD bounce + double-density collage storm */
    if (ms < 150900) return 11; /* world shift: full-bleed luminous shader + razor-thin telemetry HUD */
    if (ms < 177500) return 12; /* final groove: Chrome Gmail live compose + Discord + SoulseekQt */
    if (ms < 179500) return 13; /* raw analog TV static snow */
    return 14;                  /* Windows XP boot screen outro */
}

/* ==================== Desktop / Window Helpers ==================== */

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

static void clear_all_collages(int fd, mv_t *m) {
    for (int i = 0; i < MAX_COLS; i++) {
        if (m->col_mask & (1 << i)) {
            char cid[32];
            snprintf(cid, sizeof(cid), "fmo-col-%d", i);
            unmount_id(fd, cid);
        }
    }
    m->col_mask = 0;
}

static void close_all_app_windows(int fd, mv_t *m) {
    if (m->discord_open) { unmount_id(fd, "fmo-discord"); m->discord_open = false; }
    if (m->note_open)    { unmount_id(fd, "fmo-note");    m->note_open = false; }
    if (m->wiki_open)    { unmount_id(fd, "fmo-wiki");    m->wiki_open = false; }
    if (m->search_open)  { unmount_id(fd, "fmo-search");  m->search_open = false; }
    if (m->slsk_open)    { unmount_id(fd, "fmo-slsk");    m->slsk_open = false; }
    if (m->gmail_open)   { unmount_id(fd, "fmo-gmail");   m->gmail_open = false; }
    if (m->wcry_open)    { unmount_id(fd, "fmo-wcry");    m->wcry_open = false; }
    if (m->dmesg_open)   { unmount_id(fd, "fmo-dmesg");   m->dmesg_open = false; }
}

static void fmt_mmss(int ms, char *out, size_t cap) {
    if (ms < 0) ms = 0;
    int s = ms / 1000;
    snprintf(out, cap, "%02d:%02d", s / 60, s % 60);
}

static void chat_add(mv_t *m, const char *nick, const char *color, const char *text) {
    if (m->chat_n >= MAX_CHAT_LINES) {
        memmove(&m->chat[0], &m->chat[1], sizeof(chat_msg_t) * (MAX_CHAT_LINES - 1));
        m->chat_n = MAX_CHAT_LINES - 1;
    }
    chat_msg_t *it = &m->chat[m->chat_n++];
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

static void get_typed_lyric(const mv_t *m, char *out, size_t cap, int *out_col) {
    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    int full_len = (int)strlen(cur->line);
    int elapsed = m->cur_ms - cur->ms;
    int n = (elapsed < 0) ? 1 : clamp_int(elapsed / 48 + 1, 1, full_len);
    if (n > (int)cap - 4) n = (int)cap - 4;
    memcpy(out, cur->line, (size_t)n);
    out[n] = '|';
    out[n + 1] = '\0';
    if (out_col) *out_col = n + 1;
}

/* ==================== 9 Vocal-Synced "I LOVE MY COMPUTER" Banners ==================== */

static const int BANNER_STARTS_MS[] = {
      5100, /* 0:05.10 — intro */
     46250, /* 0:46.25 — chorus 1a */
     53110, /* 0:53.11 — chorus 1b */
     59970, /* 0:59.97 — post-chorus 1a (dvd) */
     66830, /* 1:06.83 — post-chorus 1b (dvd) */
    128300, /* 2:08.30 — chorus 2a (dvd climax) */
    135160, /* 2:15.16 — chorus 2b */
    142020, /* 2:22.02 — euphoria peak HUD a */
    148880, /* 2:28.88 — euphoria peak HUD b */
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
    if (m->banner_idx >= 0) unmount_id(fd, "fmo-banner");
    m->banner_idx = idx;
    m->kick_env = 1.0f;

    char css[4096];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));

    switch (idx % 9) {
        case 0: { /* 0:05.10 — True Letter-by-Letter Cut-Out Magazine Ransom Note! */
            static const char *RN_CH[15] = {
                "I", "L", "O", "V", "E", "M", "Y", "C", "O", "M", "P", "U", "T", "E", "R"
            };
            static const char *RN_BG[15] = {
                "#111111", "#f4ecd8", "#d61f2c", "#ffe135", "#1b263b",
                "#f8f5ee", "#111111", "#e63946", "#faf3dd", "#141414",
                "#ffd166", "#2b2d42", "#f1ebe1", "#c1121f", "#181818"
            };
            static const char *RN_FG[15] = {
                "#ffffff", "#161412", "#fff7e6", "#111111", "#f8f9fa",
                "#b80c09", "#ffe135", "#ffffff", "#111111", "#f5f0e1",
                "#111111", "#ffffff", "#111111", "#fffdf5", "#ffffff"
            };
            static const char *RN_FF[15] = {
                "Georgia,serif", "Impact,sans-serif", "'Courier New',monospace", "'Times New Roman',serif", "'Arial Black',sans-serif",
                "Georgia,serif", "'Helvetica Neue',sans-serif", "'Courier New',monospace", "Impact,sans-serif", "Georgia,serif",
                "'Arial Black',sans-serif", "'Times New Roman',serif", "'Courier New',monospace", "Georgia,serif", "Impact,sans-serif"
            };
            static const int RN_ROT[15] = { -8, 6, -5, 9, -4, 7, -9, -6, 5, -7, 8, -4, 6, -8, 5 };
            static const int RN_DY[15]  = { -6, 5, -4, 7, -2, 6, -7, 4, -6, 5, -5, 7, -3, 6, -4 };

            snprintf(css, sizeof(css),
                "@keyframes fmoBn0{0%%{opacity:0;transform:scale(1.14)}9%%{opacity:1;transform:scale(1)}85%%{opacity:1;transform:scale(1)}100%%{opacity:0;transform:scale(0.95)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;background:rgba(0,0,0,0.34);pointer-events:none;z-index:960;padding:12px}"
                ".bn-rn{display:flex;flex-wrap:wrap;align-items:center;justify-content:center;gap:14px 20px;max-width:96vw;animation:fmoBn0 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".rn-wd{display:inline-flex;align-items:center;gap:3px}"
                ".rn-l{display:inline-flex;align-items:center;justify-content:center;line-height:0.95;box-shadow:3px 4px 0 rgba(0,0,0,0.52),0 6px 18px rgba(0,0,0,0.42);user-select:none}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-rn\"},\"c\":[");
            /* Group into 4 words: [0..0] I, [1..4] LOVE, [5..6] MY, [7..14] COMPUTER */
            static const int W_START[4] = { 0, 1, 5, 7 };
            static const int W_END[4]   = { 1, 5, 7, 15 };
            for (int w = 0; w < 4; w++) {
                if (w > 0) jb_raw(&j, ",");
                jb_raw(&j, "{\"t\":\"span\",\"p\":{\"className\":\"rn-wd\"},\"c\":[");
                for (int k = W_START[w]; k < W_END[w]; k++) {
                    if (k > W_START[w]) jb_raw(&j, ",");
                    const char *fs = (k % 3 == 0) ? "clamp(2.2rem,5.8vw,5rem)" : ((k % 3 == 1) ? "clamp(1.85rem,4.7vw,4.1rem)" : "clamp(2.4rem,6.3vw,5.4rem)");
                    const char *pad = (k % 2 == 0) ? "6px 11px 5px 10px" : "4px 9px 7px 12px";
                    const char *bdr = (k % 4 == 0) ? "2px solid #fff" : ((k % 4 == 2) ? "2px dashed #111" : "1px solid rgba(0,0,0,0.45)");
                    const char *it = (k == 3 || k == 9 || k == 13) ? "italic" : "normal";
                    jb_printf(&j, "{\"t\":\"span\",\"p\":{\"className\":\"rn-l\",\"style\":{\"background\":\"%s\",\"color\":\"%s\",\"fontFamily\":\"%s\",\"fontSize\":\"%s\",\"fontStyle\":\"%s\",\"fontWeight\":\"900\",\"padding\":\"%s\",\"border\":\"%s\",\"transform\":\"translateY(%dpx) rotate(%ddeg)\"}},\"c\":[\"%s\"]}",
                              RN_BG[k], RN_FG[k], RN_FF[k], fs, it, pad, bdr, RN_DY[k], RN_ROT[k], RN_CH[k]);
                }
                jb_raw(&j, "]}");
            }
            jb_raw(&j, "]}]}}");
            break;
        }

        case 1: /* 0:46.25 — Authentic Classic Win98 Critical Dialog (Punchy Centerpiece!) */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn1{0%%{opacity:0;transform:scale(0.88)}8%%{opacity:1;transform:scale(1.03)}15%%{opacity:1;transform:scale(1)}86%%{opacity:1;transform:scale(1)}100%%{opacity:0;transform:scale(0.96)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;background:rgba(0,0,0,0.48);pointer-events:none;z-index:960}"
                ".bn-98{width:min(640px,92vw);background:#c0c0c0;color:#000;font-family:'MS Sans Serif',Tahoma,Arial,sans-serif;border-top:2px solid #ffffff;border-left:2px solid #ffffff;border-right:2px solid #000000;border-bottom:2px solid #000000;box-shadow:inset 1px 1px 0 #dfdfdf,inset -1px -1px 0 #808080,14px 14px 0 rgba(0,0,0,0.58);padding:4px;animation:fmoBn1 1.32s ease-out forwards}"
                ".bn-98t{background:linear-gradient(90deg,#000080 0%%,#1084d0 100%%);color:#fff;font-weight:700;font-size:0.86rem;padding:4px 6px 4px 8px;display:flex;justify-content:space-between;align-items:center}"
                ".bn-98bs{display:flex;gap:3px}"
                ".bn-98x{width:19px;height:17px;background:#c0c0c0;color:#000;border-top:1px solid #fff;border-left:1px solid #fff;border-right:1px solid #000;border-bottom:1px solid #000;box-shadow:inset -1px -1px 0 #808080;display:flex;align-items:center;justify-content:center;font-weight:900;font-size:0.7rem;line-height:1}"
                ".bn-98b{display:flex;align-items:center;gap:20px;padding:28px 26px 22px}"
                ".bn-98tx{display:flex;flex-direction:column;gap:5px}"
                ".bn-98m{font-size:clamp(1.5rem,3.4vw,2.45rem);font-weight:700;letter-spacing:0.01em;color:#000;line-height:1.1}"
                ".bn-98s{font-size:0.84rem;color:#222}"
                ".bn-98f{display:flex;justify-content:center;gap:12px;padding:0 18px 18px}"
                ".bn-98k{min-width:96px;text-align:center;background:#c0c0c0;color:#000;border-top:2px solid #fff;border-left:2px solid #fff;border-right:2px solid #000;border-bottom:2px solid #000;box-shadow:inset -1px -1px 0 #808080;padding:5px 18px;font-size:0.82rem}"
                ".bn-98k.def{outline:1px dotted #000;outline-offset:-5px;font-weight:700}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98t\"},\"c\":[{\"t\":\"span\",\"c\":[\"ordinateur.exe\"]},{\"t\":\"div\",\"p\":{\"className\":\"bn-98bs\"},\"c\":[{\"t\":\"span\",\"p\":{\"className\":\"bn-98x\"},\"c\":[\"?\"]},{\"t\":\"span\",\"p\":{\"className\":\"bn-98x\"},\"c\":[\"x\"]}]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98b\"},\"c\":["
                       "{\"t\":\"svg\",\"p\":{\"width\":38,\"height\":38,\"viewBox\":\"0 0 32 32\"},\"c\":["
                       "{\"t\":\"circle\",\"p\":{\"cx\":16,\"cy\":16,\"r\":14,\"fill\":\"#ff0000\",\"stroke\":\"#800000\",\"stroke-width\":1.5}},"
                       "{\"t\":\"path\",\"p\":{\"d\":\"M10 10 L22 22 M22 10 L10 22\",\"stroke\":\"#ffffff\",\"stroke-width\":3.4,\"stroke-linecap\":\"square\"}}"
                       "]},{\"t\":\"div\",\"p\":{\"className\":\"bn-98tx\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98m\"},\"c\":[\"I LOVE MY COMPUTER\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98s\"},\"c\":[\"All my friends are inside it.\"]}"
                       "]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-98f\"},\"c\":["
                       "{\"t\":\"span\",\"p\":{\"className\":\"bn-98k def\"},\"c\":[\"OK\"]},"
                       "{\"t\":\"span\",\"p\":{\"className\":\"bn-98k\"},\"c\":[\"Cancel\"]}"
                       "]}]}]}}");
            break;

        case 2: /* 0:53.11 — Wikipedia Serif Headline + [citation needed] */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn2{0%%{opacity:0;transform:scaleY(0.1)}10%%{opacity:1;transform:scaleY(1)}85%%{opacity:1}100%%{opacity:0}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:960}"
                ".bn-wk{width:100vw;background:#ffffff;color:#000;border-top:3px solid #000;border-bottom:3px solid #000;padding:18px 28px;text-align:center;box-shadow:0 16px 48px rgba(0,0,0,0.65);animation:fmoBn2 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-wkh{font-family:Georgia,'Linux Libertine','Times New Roman',serif;font-size:clamp(1.6rem,5.2vw,4.8rem);font-weight:400;line-height:1.05;border-bottom:1px solid #a2a9b1;padding-bottom:6px;display:inline-block}"
                ".bn-wkc{font-family:Arial,sans-serif;font-size:clamp(0.7rem,1.2vw,1rem);color:#0645ad;vertical-align:super;margin-left:8px;font-style:italic}"
                ".bn-wks{font-family:Arial,sans-serif;font-size:0.78rem;color:#54595d;margin-top:6px}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-wk\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-wkh\"},\"c\":[\"I Love My Computer\",{\"t\":\"span\",\"p\":{\"className\":\"bn-wkc\"},\"c\":[\"[citation needed]\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-wks\"},\"c\":[\"From Wikipedia, the free encyclopedia\"]}"
                       "]}]}}");
            break;

        case 3: /* 0:59.97 — Giant Real Google Search Autocomplete Dropdown! */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn3{0%%{opacity:0;transform:translateY(14px) scale(0.95)}10%%{opacity:1;transform:translateY(0) scale(1)}85%%{opacity:1;transform:translateY(0) scale(1)}100%%{opacity:0;transform:translateY(-8px) scale(0.98)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;background:rgba(0,0,0,0.44);pointer-events:none;z-index:960}"
                ".bn-gs{width:min(760px,92vw);background:#ffffff;color:#202124;font-family:Arial,Roboto,-apple-system,sans-serif;border-radius:26px;box-shadow:0 18px 60px rgba(0,0,0,0.58),0 0 0 1px rgba(0,0,0,0.08);overflow:hidden;animation:fmoBn3 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-gsq{display:flex;align-items:center;gap:14px;padding:16px 22px;border-bottom:1px solid #e8eaed}"
                ".bn-gst{font-size:clamp(1.3rem,3.4vw,2.6rem);font-weight:400;color:#202124;letter-spacing:-0.01em}"
                ".bn-gsc{color:#1a73e8;font-weight:300}"
                ".bn-gsl{display:flex;flex-direction:column;padding:8px 0 14px}"
                ".bn-gsi{display:flex;align-items:center;gap:14px;padding:8px 22px;font-size:clamp(0.92rem,1.8vw,1.32rem);color:#202124}"
                ".bn-gsi.hi{background:#f1f3f4}"
                ".bn-gsi b{font-weight:700}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gs\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gsq\"},\"c\":["
                       "{\"t\":\"svg\",\"p\":{\"width\":24,\"height\":24,\"viewBox\":\"0 0 24 24\"},\"c\":["
                       "{\"t\":\"circle\",\"p\":{\"cx\":10.5,\"cy\":10.5,\"r\":6.5,\"fill\":\"none\",\"stroke\":\"#5f6368\",\"stroke-width\":2.2}},"
                       "{\"t\":\"line\",\"p\":{\"x1\":15.5,\"y1\":15.5,\"x2\":21,\"y2\":21,\"stroke\":\"#5f6368\",\"stroke-width\":2.2,\"stroke-linecap\":\"round\"}}"
                       "]},{\"t\":\"div\",\"p\":{\"className\":\"bn-gst\"},\"c\":[\"i love my computer\",{\"t\":\"span\",\"p\":{\"className\":\"bn-gsc\"},\"c\":[\"|\"]}]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gsl\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gsi hi\"},\"c\":[\"i love my computer \",{\"t\":\"b\",\"c\":[\"all my friends are inside it\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gsi\"},\"c\":[\"i love my computer \",{\"t\":\"b\",\"c\":[\"par coeur\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-gsi\"},\"c\":[\"i love my computer \",{\"t\":\"b\",\"c\":[\"comment je m'appelle\"]}]}"
                       "]}]}]}}");
            break;

        case 4: /* 1:06.83 — Giant Crisp iMessage Blue Speech Bubble! */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn4{0%%{opacity:0;transform:translateY(22px) scale(0.86)}12%%{opacity:1;transform:translateY(0) scale(1.02)}20%%{opacity:1;transform:translateY(0) scale(1)}85%%{opacity:1;transform:scale(1)}100%%{opacity:0;transform:translateY(-10px) scale(0.96)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:960}"
                ".bn-im{display:flex;flex-direction:column;align-items:flex-end;gap:7px;max-width:92vw;animation:fmoBn4 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-imb{background:#007aff;color:#ffffff;font-family:-apple-system,'SF Pro Display','Helvetica Neue',Arial,sans-serif;font-size:clamp(1.5rem,4.6vw,4rem);font-weight:600;letter-spacing:-0.015em;padding:18px 34px;border-radius:36px 36px 8px 36px;box-shadow:0 16px 48px rgba(0,122,255,0.48),0 6px 20px rgba(0,0,0,0.45);white-space:nowrap}"
                ".bn-imd{font-family:-apple-system,'Helvetica Neue',Arial,sans-serif;font-size:0.84rem;font-weight:600;color:rgba(255,255,255,0.88);text-shadow:0 1px 6px rgba(0,0,0,0.8);padding-right:6px}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-im\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-imb\"},\"c\":[\"i love my computer\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-imd\"},\"c\":[\"Delivered · 01:06\"]}"
                       "]}]}}");
            break;

        case 5: /* 2:08.30 — Crisp Thermal Shipping Label + Real SVG Barcode! */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn5{0%%{opacity:0;transform:rotate(-2deg) scale(1.1)}9%%{opacity:1;transform:rotate(-1.2deg) scale(1)}85%%{opacity:1;transform:rotate(-1.2deg) scale(1)}100%%{opacity:0;transform:rotate(-1.2deg) scale(0.95)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;background:rgba(0,0,0,0.44);pointer-events:none;z-index:960}"
                ".bn-lb{width:min(820px,94vw);background:#f4f3ee;color:#111111;font-family:'Helvetica Neue',Arial,sans-serif;border:3px solid #111111;box-shadow:0 20px 60px rgba(0,0,0,0.72);display:flex;flex-direction:column;animation:fmoBn5 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-lbh{display:grid;grid-template-columns:82px minmax(0,1fr) 128px;border-bottom:3px solid #111}"
                ".bn-lbb{background:#111;color:#f4f3ee;font-size:2.2rem;font-weight:900;display:flex;align-items:center;justify-content:center;padding:8px}"
                ".bn-lbm{padding:8px 12px;font-size:0.72rem;font-weight:700;line-height:1.35;border-right:2px solid #111;display:flex;flex-direction:column;justify-content:center}"
                ".bn-lbr{padding:8px 10px;font-family:Consolas,monospace;font-size:0.68rem;font-weight:700;display:flex;flex-direction:column;justify-content:center;text-align:right}"
                ".bn-lbt{padding:16px 20px;font-size:clamp(1.6rem,5.2vw,4.6rem);font-weight:900;letter-spacing:-0.03em;line-height:0.96;text-align:center;border-bottom:3px solid #111;white-space:nowrap}"
                ".bn-lbc{padding:10px 22px 8px;display:flex;flex-direction:column;align-items:center;gap:4px}"
                ".bn-lbn{font-family:Consolas,monospace;font-size:0.7rem;letter-spacing:0.28em;font-weight:700}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lb\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbh\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbb\"},\"c\":[\"06\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbm\"},\"c\":[\"PRIORITY PAR COEUR\",{\"t\":\"span\",\"p\":{\"style\":{\"fontWeight\":\"400\"}},\"c\":[\"DEST: ORDINATEUR / CATMOD.ING\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbr\"},\"c\":[\"02:08.30\",{\"t\":\"span\",\"c\":[\"WT 0.06 KG\"]}]}"
                       "]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbt\"},\"c\":[\"I LOVE MY COMPUTER\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-lbc\"},\"c\":["
                       "{\"t\":\"svg\",\"p\":{\"width\":440,\"height\":36,\"viewBox\":\"0 0 220 36\",\"preserveAspectRatio\":\"none\"},\"c\":["
                       "{\"t\":\"rect\",\"p\":{\"x\":2,\"y\":0,\"width\":4,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":9,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":14,\"y\":0,\"width\":6,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":24,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":29,\"y\":0,\"width\":4,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":37,\"y\":0,\"width\":7,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":48,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":53,\"y\":0,\"width\":5,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":62,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":67,\"y\":0,\"width\":3,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":74,\"y\":0,\"width\":6,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":84,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":90,\"y\":0,\"width\":4,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":98,\"y\":0,\"width\":7,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":109,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":115,\"y\":0,\"width\":5,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":124,\"y\":0,\"width\":3,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":131,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":137,\"y\":0,\"width\":6,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":147,\"y\":0,\"width\":4,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":155,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":161,\"y\":0,\"width\":7,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":172,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":178,\"y\":0,\"width\":5,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":187,\"y\":0,\"width\":3,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":194,\"y\":0,\"width\":6,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":204,\"y\":0,\"width\":2,\"height\":36,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":210,\"y\":0,\"width\":6,\"height\":36,\"fill\":\"#111\"}}"
                       "]},{\"t\":\"div\",\"p\":{\"className\":\"bn-lbn\"},\"c\":[\"0600 1380 4347 8200 COEUR\"]}"
                       "]}]}]}}");
            break;

        case 6: /* 2:15.16 — Stark Editorial Crimson Swiss Poster Slab */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn6{0%%{opacity:0;transform:scaleY(0.08)}9%%{opacity:1;transform:scaleY(1)}85%%{opacity:1;transform:scaleY(1)}100%%{opacity:0;transform:scaleY(0.06)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:960}"
                ".bn-cr{width:100vw;background:#d90429;color:#ffffff;padding:20px 28px;border-top:2px solid #ffffff;border-bottom:2px solid #ffffff;box-shadow:0 0 80px rgba(217,4,41,0.72);display:flex;flex-direction:column;gap:8px;animation:fmoBn6 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-crm{display:flex;justify-content:space-between;font-family:'Helvetica Neue',Arial,sans-serif;font-size:0.7rem;font-weight:700;letter-spacing:0.18em;opacity:0.9}"
                ".bn-crt{font-family:'Helvetica Neue',Helvetica,Arial,sans-serif;font-weight:900;font-size:clamp(1.6rem,6.1vw,5.9rem);letter-spacing:-0.04em;line-height:0.92;text-align:center;white-space:nowrap}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-cr\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-crm\"},\"c\":[{\"t\":\"span\",\"c\":[\"+ 02:15.16\"]},{\"t\":\"span\",\"c\":[\"PAR COEUR +\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-crt\"},\"c\":[\"I LOVE MY COMPUTER\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-crm\"},\"c\":[{\"t\":\"span\",\"c\":[\"+ MON ORDINATEUR\"]},{\"t\":\"span\",\"c\":[\"06 +\"]}]}"
                       "]}]}}");
            break;

        case 7: /* 2:22.02 — Translucent Architectural HUD Wireframe (Act 11 Sky!) */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn7{0%%{opacity:0;letter-spacing:0.55em}16%%{opacity:1;letter-spacing:0.26em}84%%{opacity:1;letter-spacing:0.28em}100%%{opacity:0;letter-spacing:0.42em}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:960}"
                ".bn-hd{width:min(94vw,1120px);padding:24px 22px;background:rgba(12,18,44,0.44);backdrop-filter:blur(10px);border:1px solid rgba(154,180,255,0.88);box-shadow:0 0 42px rgba(122,152,255,0.38);display:flex;flex-direction:column;gap:8px}"
                ".bn-hdc{display:flex;justify-content:space-between;font-family:Consolas,monospace;font-size:0.68rem;color:rgba(196,214,255,0.9)}"
                ".bn-hdm{font-family:'Helvetica Neue',Arial,sans-serif;font-weight:300;font-size:clamp(1.2rem,3.9vw,3.6rem);color:#ffffff;text-align:center;white-space:nowrap;text-shadow:0 0 24px rgba(164,196,255,0.9);animation:fmoBn7 1.32s cubic-bezier(0.16,1,0.3,1) forwards}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-hd\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-hdc\"},\"c\":[{\"t\":\"span\",\"c\":[\"+ // 02:22\"]},{\"t\":\"span\",\"c\":[\"+\"]}]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-hdm\"},\"c\":[\"I LOVE MY COMPUTER\"]},"
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-hdc\"},\"c\":[{\"t\":\"span\",\"c\":[\"+\"]},{\"t\":\"span\",\"c\":[\"NODE N77 +\"]}]}"
                       "]}]}}");
            break;

        default: /* 2:28.88 — Stark Inverted Swiss Brutalist Black-on-White Flash */
            snprintf(css, sizeof(css),
                "@keyframes fmoBn8{0%%{opacity:0;transform:scale(1.08)}8%%{opacity:1;transform:scale(1)}85%%{opacity:1}100%%{opacity:0;transform:scale(0.96)}}"
                ".bn-w{position:fixed;inset:0;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:960}"
                ".bn-sw{width:100vw;padding:24px 16px;background:#ffffff;color:#000000;box-shadow:0 0 90px rgba(255,255,255,0.85);animation:fmoBn8 1.32s cubic-bezier(0.16,1,0.3,1) forwards}"
                ".bn-swm{font-family:'Helvetica Neue',Helvetica,Arial,sans-serif;font-weight:900;font-size:clamp(1.6rem,6.1vw,6rem);letter-spacing:-0.04em;line-height:0.95;text-align:center;white-space:nowrap;text-shadow:-3px 0 #5bcefa,3px 0 #ff2a6d}");
            jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-banner\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
            jb_str(&j, css);
            jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bn-w\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-sw\"},\"c\":["
                       "{\"t\":\"div\",\"p\":{\"className\":\"bn-swm\"},\"c\":[\"I LOVE MY COMPUTER\"]}"
                       "]}]}}");
            break;
    }

    send_jb(fd, &j);
}

/* ==================== Minimal Floating Transport Strip (Replaces Old 3D Stage!) ==================== */

static void render_ctrl_bar(int fd, mv_t *m) {
    double pct = clamp_f((float)(100.0 * (double)m->cur_ms / (double)TRACK_DUR_MS), 0.0f, 100.0f);
    char tcur[16], ttot[16];
    fmt_mmss(m->cur_ms, tcur, sizeof(tcur));
    fmt_mmss(TRACK_DUR_MS, ttot, sizeof(ttot));

    const char *accent = (m->act == 4 || m->act == 5 || m->act == 8 || m->act == 10)
        ? "#ff2a6d"
        : (m->act == 11 ? "#7a98ff" : "#5bcefa");
    bool subtle = (m->act == 0 || m->act == 9 || m->act == 11 || m->act == 13 || m->act == 14);

    static const char *CSS =
        ".fc-wrap{position:fixed;left:50%;bottom:44px;transform:translateX(-50%);width:min(610px,94vw);z-index:980;pointer-events:auto;background:rgba(10,11,17,0.88);border:1px solid rgba(255,255,255,0.18);backdrop-filter:blur(8px);display:flex;flex-direction:column;user-select:none;transition:opacity 0.2s}"
        ".fc-wrap.sub{opacity:0.26}"
        ".fc-wrap.sub:hover{opacity:0.96}"
        ".fc-scr{height:6px;background:#161824;cursor:pointer;pointer-events:auto}"
        ".fc-fl{height:100%;pointer-events:none}"
        ".fc-row{display:flex;align-items:center;justify-content:space-between;gap:6px;padding:4px 8px;flex-wrap:wrap}"
        ".fc-l{display:flex;align-items:center;gap:4px;flex-wrap:wrap}"
        ".fc-tag{font-size:0.62rem;font-weight:700;color:#f5a9b8;margin-right:4px;letter-spacing:0.04em}"
        ".fc-b{background:#181b26;border:1px solid #30354a;color:#e6e8f2;padding:1px 6px;font-family:inherit;font-size:0.61rem;cursor:pointer;pointer-events:auto}"
        ".fc-b:hover{border-color:#ff2a6d;color:#fff}"
        ".fc-tm{font-size:0.61rem;color:#9aa2b8;font-variant-numeric:tabular-nums;white-space:nowrap}"
        ".fc-tm b{color:#fff;font-weight:600}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-ctrl\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"fc-wrap%s\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"fc-scr\",\"onClick\":\"fmo:seek\"},\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"fc-fl\",\"style\":{\"width\":\"%.2f%%\",\"background\":\"%s\"}}}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"fc-row\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"fc-l\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"fc-tag\"},\"c\":[\"06\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:toggle\"},\"c\":[\"%s\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:2100\"},\"c\":[\"intro\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:41150\"},\"c\":[\"collage\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:54900\"},\"c\":[\"tile\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:82350\"},\"c\":[\"logs\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:137250\"},\"c\":[\"hud\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:jump:177500\"},\"c\":[\"outro\"]},"
                  "{\"t\":\"button\",\"p\":{\"type\":\"button\",\"className\":\"fc-b\",\"onClick\":\"fmo:stop\"},\"c\":[\"stop\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"fc-tm\"},\"c\":[{\"t\":\"b\",\"c\":[\"%s\"]},\" / %s\"]}"
                  "]}]}}",
              subtle ? " sub" : "",
              pct, accent,
              m->paused ? "play" : "pause",
              tcur, ttot);
    send_jb(fd, &j);
    m->ctrl_open = true;
}

/* ==================== Full-Screen Setpiece Overlays (Strobe, Silence, Act 11 HUD, Act 14 XP) ==================== */

static void show_strobe_warning(int fd, mv_t *m) {
    static const char *CSS =
        ".st-w{position:fixed;inset:0;background:#000;color:#fff;display:flex;flex-direction:column;align-items:center;justify-content:center;gap:10px;font-family:'Helvetica Neue',Arial,sans-serif;text-align:center;pointer-events:none;z-index:920}"
        ".st-h{font-size:clamp(1.3rem,3vw,2.3rem);font-weight:800;letter-spacing:0.18em;color:#fff}"
        ".st-p{font-size:clamp(0.75rem,1.2vw,0.92rem);color:#9aa0ad;letter-spacing:0.04em;max-width:460px;line-height:1.5}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-strobe\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"st-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"st-h\"},\"c\":[\"STROBE WARNING\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"st-p\"},\"c\":[\"This video contains flashing lights and rapid visual cuts.\"]}"
               "]}}");
    send_jb(fd, &j);
    m->strobe_open = true;
}

static void show_silence_overlay(int fd, mv_t *m) {
    static const char *CSS =
        "@keyframes fmoBlk{0%,49%{opacity:1}50%,100%{opacity:0}}"
        ".si-w{position:fixed;inset:0;background:#000;color:#fff;display:flex;align-items:center;justify-content:center;pointer-events:none;z-index:930}"
        ".si-t{font-family:Consolas,'Courier New',monospace;font-size:clamp(1.2rem,2.4vw,1.9rem);letter-spacing:0.08em;color:#fff}"
        ".si-c{animation:fmoBlk 0.7s step-end infinite}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-silence\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"si-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"si-t\"},\"c\":[\"ca va ? \",{\"t\":\"span\",\"p\":{\"className\":\"si-c\"},\"c\":[\"_\"]}]}"
               "]}}");
    send_jb(fd, &j);
    m->silence_open = true;
}

/* ACT 11 WORLD SHIFT: Razor-thin blue-violet Infohazard-style telemetry HUD frame over full-bleed shader! */
static void render_hud_overlay(int fd, mv_t *m) {
    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    char ts[16];
    fmt_mmss(m->cur_ms, ts, sizeof(ts));

    char l0[96], l1[96], l2[96];
    snprintf(l0, sizeof(l0), "// RV64GC node N77");
    snprintf(l1, sizeof(l1), "// connected to host");
    snprintf(l2, sizeof(l2), "0xffffffff8000%04x  %s.%03d",
             (m->cur_ms * 13) & 0xffff, ts, m->cur_ms % 1000);

    static const char *CSS =
        ".hd-w{position:fixed;inset:12px 12px 46px 12px;border:1px solid rgba(116,144,255,0.72);box-shadow:inset 0 0 28px rgba(96,128,255,0.16);pointer-events:none;display:flex;flex-direction:column;justify-content:space-between;padding:10px 14px;font-family:Consolas,'SF Mono',monospace;color:rgba(232,240,255,0.92);text-shadow:0 1px 6px rgba(0,0,0,0.72);z-index:910}"
        ".hd-top{display:flex;justify-content:space-between;align-items:flex-start;gap:12px}"
        ".hd-logs{display:flex;flex-direction:column;gap:2px;font-size:0.64rem;line-height:1.35}"
        ".hd-dim{color:rgba(182,202,255,0.78);font-size:0.58rem}"
        ".hd-mid{align-self:center;text-align:center;font-size:clamp(0.85rem,1.6vw,1.25rem);letter-spacing:0.22em;color:rgba(255,255,255,0.9);text-transform:lowercase}"
        ".hd-bot{display:flex;justify-content:space-between;align-items:flex-end;font-size:0.6rem;color:rgba(196,214,255,0.82);letter-spacing:0.08em}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-hud\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"hd-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"hd-top\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"hd-logs\"},\"c\":["
               "{\"t\":\"div\",\"c\":[");
    jb_str(&j, l0);
    jb_raw(&j, "]},{\"t\":\"div\",\"c\":[");
    jb_str(&j, l1);
    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"hd-dim\"},\"c\":[");
    jb_str(&j, l2);
    jb_raw(&j, "]}]},"
               "{\"t\":\"svg\",\"p\":{\"width\":22,\"height\":22,\"viewBox\":\"0 0 24 24\"},\"c\":["
               "{\"t\":\"polygon\",\"p\":{\"points\":\"12,2 22,10 12,22 2,10\",\"fill\":\"rgba(255,255,255,0.9)\",\"stroke\":\"#7a98ff\",\"stroke-width\":1.2}}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"hd-mid\"},\"c\":[");
    jb_str(&j, cur->line);
    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"hd-bot\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"catmod.ing\"]},"
               "{\"t\":\"span\",\"c\":[\"6.18.68-rv64gc\"]}"
               "]}]}}");
    send_jb(fd, &j);
    m->hud_open = true;
}

/* ACT 14 FINALE: Iconic Pitch-Black Windows XP Boot Screen Parody! */
static void show_xp_outro(int fd, mv_t *m) {
    static const char *CSS =
        "@keyframes xpBar{0%{transform:translateX(-48px)}100%{transform:translateX(176px)}}"
        "@keyframes xpScan{0%,100%{opacity:0.06}50%{opacity:0.13}}"
        ".xp-w{position:fixed;inset:0;background:#000000;color:#ffffff;display:flex;flex-direction:column;align-items:center;justify-content:center;font-family:'Segoe UI',Tahoma,Arial,sans-serif;pointer-events:none;z-index:930;overflow:hidden}"
        ".xp-w::after{content:'';position:fixed;inset:0;background:repeating-linear-gradient(0deg,rgba(255,255,255,0.06) 0px,rgba(255,255,255,0.06) 1px,transparent 1px,transparent 3px);animation:xpScan 0.18s linear infinite;pointer-events:none}"
        ".xp-core{display:flex;flex-direction:column;align-items:center;gap:26px}"
        ".xp-brand{display:flex;align-items:center;gap:16px}"
        ".xp-txt{display:flex;flex-direction:column;line-height:1}"
        ".xp-sup{font-size:0.74rem;color:#c8cdd8;letter-spacing:0.04em;margin-bottom:2px}"
        ".xp-main{font-size:clamp(2rem,4.6vw,3.4rem);font-weight:700;letter-spacing:-0.02em;display:flex;align-items:flex-start;gap:4px}"
        ".xp-tag{font-size:clamp(1.05rem,2.1vw,1.6rem);font-weight:800;color:#ff6a1a;margin-top:-2px}"
        ".xp-sub{font-size:clamp(0.85rem,1.4vw,1.1rem);font-weight:400;color:#d6dce8;letter-spacing:0.03em;margin-top:4px}"
        ".xp-tr{width:176px;height:14px;border:1px solid #6b7280;border-radius:4px;padding:2px;background:#050608;overflow:hidden;box-shadow:inset 0 1px 3px rgba(0,0,0,0.9)}"
        ".xp-blks{display:flex;gap:3px;width:44px;height:100%;animation:xpBar 1.55s linear infinite}"
        ".xp-b{flex:1;border-radius:1px;background:linear-gradient(180deg,#8bb8ff 0%,#2b6be6 52%,#1642a8 100%)}"
        ".xp-ft{position:fixed;left:24px;right:24px;bottom:56px;display:flex;justify-content:space-between;font-size:0.68rem;color:#788092;letter-spacing:0.03em}";

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-xp\",\"target\":\"overlay\",\"x\":0,\"y\":0,\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"xp-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-core\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-brand\"},\"c\":["
               "{\"t\":\"svg\",\"p\":{\"width\":62,\"height\":56,\"viewBox\":\"0 0 64 58\"},\"c\":["
               "{\"t\":\"path\",\"p\":{\"d\":\"M6 12 Q18 6 30 11 L26 27 Q14 23 2 28 Z\",\"fill\":\"#f25022\"}},"
               "{\"t\":\"path\",\"p\":{\"d\":\"M34 12 Q46 17 58 12 L54 28 Q42 33 30 28 Z\",\"fill\":\"#7fba00\"}},"
               "{\"t\":\"path\",\"p\":{\"d\":\"M2 32 Q14 27 26 31 L22 48 Q10 43 -2 48 Z\",\"fill\":\"#00a4ef\"}},"
               "{\"t\":\"path\",\"p\":{\"d\":\"M30 32 Q42 37 54 32 L50 48 Q38 53 26 48 Z\",\"fill\":\"#ffb900\"}}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-txt\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-sup\"},\"c\":[\"catmod.ing\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-main\"},\"c\":[\"Ordinateur\",{\"t\":\"span\",\"p\":{\"className\":\"xp-tag\"},\"c\":[\"06\"]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-sub\"},\"c\":[\"Professional\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-tr\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-blks\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-b\"}},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-b\"}},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-b\"}}"
               "]}]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"xp-ft\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"qu'est-ce que tu veux ecouter ?\"]},"
               "{\"t\":\"span\",\"c\":[\"catmod.ing\"]}"
               "]}]}}");
    send_jb(fd, &j);
    m->xp_open = true;
}

/* ==================== Authentic Frameless Native-OS Windows ==================== */

/* 1. Real Dark Discord Client (replaces KiwiIRC completely!) */
static void render_discord_window(int fd, mv_t *m, bool include_geom) {
    if (!m->discord_open) return;

    static const char *CSS =
        ".dc-w{background:#313338;color:#dbdee1;font-family:'Helvetica Neue',Arial,sans-serif;font-size:0.64rem;border:1px solid #1a1b1e;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".dc-tb{background:#1e1f22;color:#949ba4;height:22px;display:flex;align-items:center;justify-content:space-between;padding-left:8px;font-size:0.6rem;font-weight:700}"
        ".dc-cap{display:flex;height:100%}"
        ".dc-cb{width:26px;display:flex;align-items:center;justify-content:center;color:#949ba4;font-size:0.64rem}"
        ".dc-cb.x:hover{background:#da373c;color:#fff}"
        ".dc-bd{display:grid;grid-template-columns:44px 124px minmax(0,1fr);height:262px;min-height:0}"
        ".dc-sr{background:#1e1f22;display:flex;flex-direction:column;align-items:center;gap:7px;padding:7px 0}"
        ".dc-si{width:30px;height:30px;border-radius:15px;background:#313338;color:#dbdee1;display:flex;align-items:center;justify-content:center;font-weight:700;font-size:0.62rem;position:relative}"
        ".dc-si.on{border-radius:10px;background:#5865f2;color:#fff}"
        ".dc-si.pk{background:#2d1a26;color:#f5a9b8;border:1px solid #f5a9b8}"
        ".dc-ch{background:#2b2d31;display:flex;flex-direction:column;justify-content:space-between;border-right:1px solid #1f2023}"
        ".dc-sh{padding:7px 9px;font-weight:700;color:#f2f3f5;border-bottom:1px solid #1f2023;font-size:0.66rem;display:flex;justify-content:space-between}"
        ".dc-cl{padding:6px 5px;display:flex;flex-direction:column;gap:2px;flex:1}"
        ".dc-cat{font-size:0.53rem;font-weight:700;color:#949ba4;padding:4px 4px 2px;letter-spacing:0.04em}"
        ".dc-ci{padding:3px 6px;border-radius:4px;color:#949ba4;font-size:0.62rem;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".dc-ci.on{background:#404249;color:#fff;font-weight:600}"
        ".dc-me{background:#232428;padding:5px 7px;display:flex;align-items:center;gap:6px}"
        ".dc-av{width:22px;height:22px;border-radius:50%;display:flex;align-items:center;justify-content:center;font-weight:700;font-size:0.62rem;flex-shrink:0}"
        ".dc-mn{display:flex;flex-direction:column;min-width:0;min-height:0;background:#313338}"
        ".dc-mh{padding:6px 10px;border-bottom:1px solid #26272c;display:flex;align-items:center;gap:6px;font-weight:700;color:#f2f3f5;font-size:0.67rem}"
        ".dc-mhd{color:#949ba4;font-weight:400;font-size:0.58rem;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".dc-log{flex:1;min-height:0;overflow:hidden;padding:6px 10px;display:flex;flex-direction:column-reverse;gap:7px}"
        ".dc-msg{display:flex;gap:8px;align-items:flex-start}"
        ".dc-mc{min-width:0;flex:1}"
        ".dc-mtop{display:flex;align-items:baseline;gap:6px}"
        ".dc-un{font-weight:600;font-size:0.65rem}"
        ".dc-ts{color:#949ba4;font-size:0.54rem}"
        ".dc-tx{color:#dbdee1;font-size:0.65rem;line-height:1.34;word-break:break-word}"
        ".dc-ft{padding:4px 10px 6px;display:flex;flex-direction:column;gap:3px}"
        ".dc-in{background:#383a40;border-radius:6px;padding:5px 9px;color:#949ba4;font-size:0.61rem}"
        ".dc-typ{font-size:0.55rem;color:#b5bac1}";

    body_t *db = &m->bodies[BODY_DISCORD];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-discord\",\"flush\":true,\"frameless\":true,\"title\":\"Discord - #ordinateur\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)db->base_x, (int)db->base_y, (int)db->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"dc-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-tb os-drag\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"Discord\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-cap\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"dc-cb\"},\"c\":[\"-\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"dc-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"dc-cb x\"},\"c\":[\"x\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-bd\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-sr\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-si on\"},\"c\":[\"cm\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-si pk\"},\"c\":[\"06\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-si\"},\"c\":[\"t4t\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-si\"},\"c\":[\"rv\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-si\"},\"c\":[\"+\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ch\"},\"c\":["
               "{\"t\":\"div\",\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-sh\"},\"c\":[{\"t\":\"span\",\"c\":[\"catmod.ing\"]},{\"t\":\"span\",\"c\":[\"v\"]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-cl\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-cat\"},\"c\":[\"TEXT CHANNELS\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ci\"},\"c\":[\"# general\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ci on\"},\"c\":[\"# ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ci\"},\"c\":[\"# music\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ci\"},\"c\":[\"# pics\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-cat\"},\"c\":[\"VOICE CHANNELS\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-ci\"},\"c\":[\"> Lounge\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-me\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-av\",\"style\":{\"background\":\"#f5a9b8\",\"color\":\"#1a0812\"}},\"c\":[\"K\"]},"
               "{\"t\":\"div\",\"c\":[{\"t\":\"div\",\"p\":{\"style\":{\"fontWeight\":\"700\",\"fontSize\":\"0.61rem\",\"color\":\"#fff\"}},\"c\":[\"kitty\"]},{\"t\":\"div\",\"p\":{\"style\":{\"fontSize\":\"0.53rem\",\"color\":\"#23a55a\"}},\"c\":[\"Online\"]}]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-mn\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-mh\"},\"c\":[\"# ordinateur\",{\"t\":\"span\",\"p\":{\"className\":\"dc-mhd\"},\"c\":[\"| all my friends are inside it\"]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-log\"},\"c\":[");

    int shown = 0;
    for (int i = m->chat_n - 1; i >= 0 && shown < 6; i--) {
        const chat_msg_t *ln = &m->chat[i];
        if (shown > 0) jb_raw(&j, ",");
        bool is_kitty = (strcmp(ln->nick, "kitty") == 0);
        bool is_sys   = (strcmp(ln->nick, "*") == 0);
        const char *av_bg = is_kitty ? "#f5a9b8" : (is_sys ? "#ed4245" : "#5865f2");
        const char *av_fg = is_kitty ? "#1a0812" : "#ffffff";
        const char *av_ch = is_kitty ? "K" : (is_sys ? "!" : "O");
        const char *un_nm = is_sys ? "system" : ln->nick;

        jb_printf(&j, "{\"t\":\"div\",\"p\":{\"className\":\"dc-msg\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"dc-av\",\"style\":{\"background\":\"%s\",\"color\":\"%s\"}},\"c\":[\"%s\"]},"
                      "{\"t\":\"div\",\"p\":{\"className\":\"dc-mc\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"dc-mtop\"},\"c\":["
                      "{\"t\":\"span\",\"p\":{\"className\":\"dc-un\",\"style\":{\"color\":\"%s\"}},\"c\":[",
                  av_bg, av_fg, av_ch, ln->color);
        jb_str(&j, un_nm);
        jb_raw(&j, "]},{\"t\":\"span\",\"p\":{\"className\":\"dc-ts\"},\"c\":[\"Today at ");
        jb_raw(&j, ln->ts);
        jb_raw(&j, "\"]}]},{\"t\":\"div\",\"p\":{\"className\":\"dc-tx\"},\"c\":[");
        jb_str(&j, ln->text);
        jb_raw(&j, "]}]}]}");
        shown++;
    }

    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"dc-ft\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-in\"},\"c\":[\"Message #ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"dc-typ\"},\"c\":[\"ordinateur is typing...\"]}"
               "]}]}]}]}}");
    send_jb(fd, &j);
}

/* 2. Real Wikipedia Article + Infohazard-Style Userbox Stack ("Ordinateur - Wikipedia") */
static void render_wiki_window(int fd, mv_t *m, bool include_geom) {
    if (!m->wiki_open) return;
    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    int hi_ub = (m->last_beat >= 0 ? m->last_beat : 0) % 4;

    static const char *CSS =
        ".wk-w{background:#fff;color:#202122;font-family:Arial,sans-serif;font-size:0.62rem;border:1px solid #888;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".wk-tabs{display:flex;align-items:flex-end;justify-content:space-between;padding:4px 0 0 6px;background:#dee1e6}"
        ".wk-tab{background:#fff;color:#202124;padding:4px 10px;border-radius:7px 7px 0 0;font-size:0.59rem;font-weight:600;display:inline-flex;align-items:center;gap:5px}"
        ".wk-cap{display:flex;align-self:stretch;margin-top:-4px}"
        ".wk-cb{width:26px;display:flex;align-items:center;justify-content:center;color:#333;font-size:0.64rem}"
        ".wk-url{padding:3px 9px;background:#fff;border-bottom:1px solid #dadce0;display:flex;align-items:center;gap:6px}"
        ".wk-ub{flex:1;background:#f1f3f4;border-radius:10px;padding:2px 9px;font-size:0.58rem;color:#3c4043}"
        ".wk-bd{display:grid;grid-template-columns:minmax(0,1fr) 196px;gap:10px;padding:10px 12px;background:#fff}"
        ".wk-h1{font-family:Georgia,'Times New Roman',serif;font-size:1.15rem;border-bottom:1px solid #a2a9b1;padding-bottom:3px;margin-bottom:5px;color:#000}"
        ".wk-sub{font-size:0.54rem;color:#54595d;margin-bottom:6px}"
        ".wk-p{font-size:0.63rem;line-height:1.45;color:#202122;margin:0 0 6px}"
        ".wk-lk{color:#0645ad;text-decoration:underline}"
        ".wk-qt{background:#f8f9fa;border-left:3px solid #36c;padding:4px 7px;font-family:Georgia,serif;font-style:italic;font-size:0.64rem;color:#111}"
        ".wk-ubs{display:flex;flex-direction:column;gap:5px;border:1px solid #c8ccd1;background:#f8f9fa;padding:5px}"
        ".wk-ubh{font-size:0.56rem;font-weight:700;text-align:center;color:#202122;background:#eaecf0;padding:2px}"
        ".wk-box{display:grid;grid-template-columns:38px minmax(0,1fr);border:1px solid;font-size:0.56rem;line-height:1.25}"
        ".wk-box.hi{outline:2px solid #ff2a6d}"
        ".wk-bi{display:flex;align-items:center;justify-content:center;font-weight:800;font-size:0.62rem;padding:4px 2px}"
        ".wk-bt{padding:4px 5px;color:#111}";

    body_t *wb = &m->bodies[BODY_WIKI];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-wiki\",\"flush\":true,\"frameless\":true,\"title\":\"Ordinateur - Wikipedia\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)wb->base_x, (int)wb->base_y, (int)wb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"wk-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-tabs os-drag\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-tab\"},\"c\":[\"W  Ordinateur - Wikipedia\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-cap\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"wk-cb\"},\"c\":[\"-\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"wk-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"wk-cb\"},\"c\":[\"x\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-url\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-ub\"},\"c\":[\"en.wikipedia.org/wiki/Ordinateur\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-bd\"},\"c\":["
               "{\"t\":\"div\",\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-h1\"},\"c\":[\"Ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-sub\"},\"c\":[\"From Wikipedia, the free encyclopedia\"]},"
               "{\"t\":\"p\",\"p\":{\"className\":\"wk-p\"},\"c\":[\"An \",{\"t\":\"b\",\"c\":[\"ordinateur\"]},\" (/ɔʁ.di.na.tœʁ/) is a programmable electronic machine that executes sequences of \",{\"t\":\"span\",\"p\":{\"className\":\"wk-lk\"},\"c\":[\"arithmetic\"]},\" or \",{\"t\":\"span\",\"p\":{\"className\":\"wk-lk\"},\"c\":[\"logical operations\"]},\" automatically.\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-qt\"},\"c\":[");
    jb_str(&j, cur->line);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"wk-ubs\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wk-ubh\"},\"c\":[\"Userboxes\"]}");
    for (int i = 0; i < 4; i++) {
        const userbox_t *u = &USERBOXES[(i + (m->cue_idx % 2)) % NUM_USERBOXES];
        jb_printf(&j, ",{\"t\":\"div\",\"p\":{\"className\":\"wk-box%s\",\"style\":{\"borderColor\":\"%s\",\"background\":\"%s\"}},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"wk-bi\",\"style\":{\"background\":\"%s\",\"color\":\"%s\"}},\"c\":[",
                  (i == hi_ub) ? " hi" : "", u->border, u->body_bg, u->id_bg, u->id_fg);
        jb_str(&j, u->id);
        jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"wk-bt\"},\"c\":[");
        jb_str(&j, u->body);
        jb_raw(&j, "]}]}");
    }
    jb_raw(&j, "]}]}]}}");
    send_jb(fd, &j);
}

/* 3. Real Google Search + Synced French Dictionary + Authentic Web Results (zero gradient boxes!) */
static void render_search_window(int fd, mv_t *m, bool include_geom) {
    if (!m->search_open) return;
    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];

    const char *word = "il sait";
    const char *phon = "/il sɛ/  ·  third-person singular of savoir";
    const char *defn = "1. he knows; it knows.  2. see also: comment je m'appelle.";
    if (strstr(cur->line, "ordinateur") != NULL || strstr(cur->line, "ordi") != NULL) {
        word = "ordinateur";
        phon = "/ɔʁ.di.na.tœʁ/  ·  noun · masculine";
        defn = "1. computer; personal electronic machine.";
    } else if (strstr(cur->line, "par coeur") != NULL) {
        word = "par coeur";
        phon = "/paʁ kœʁ/  ·  adverbial phrase";
        defn = "1. by heart; memorized completely.";
    } else if (strstr(cur->line, "mon coeur") != NULL) {
        word = "mon coeur";
        phon = "/mɔ̃ kœʁ/  ·  noun phrase · masculine";
        defn = "1. my heart; nobody else can have it.";
    }

    static const char *CSS =
        ".gs-w{background:#fff;color:#202124;font-family:Arial,sans-serif;font-size:0.62rem;border:1px solid #888;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".gs-tb{display:flex;align-items:center;justify-content:space-between;background:#dee1e6;padding:4px 0 0 6px}"
        ".gs-tab{background:#fff;color:#202124;padding:3px 9px;border-radius:7px 7px 0 0;font-size:0.58rem;font-weight:600;max-width:260px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".gs-cap{display:flex;margin-top:-4px}"
        ".gs-cb{width:26px;height:22px;display:flex;align-items:center;justify-content:center;color:#333;font-size:0.64rem}"
        ".gs-top{display:flex;align-items:center;gap:8px;padding:7px 10px;border-bottom:1px solid #ebebeb}"
        ".gs-g{font-size:0.9rem;font-weight:800;letter-spacing:-0.04em}"
        ".gs-q{flex:1;background:#fff;border:1px solid #dfe1e5;border-radius:16px;padding:4px 10px;font-size:0.64rem;color:#202124;box-shadow:0 1px 3px rgba(32,33,36,0.12);white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".gs-bd{padding:8px 11px;display:flex;flex-direction:column;gap:8px}"
        ".gs-dic{border:1px solid #dadce0;border-radius:8px;padding:7px 9px;background:#fff}"
        ".gs-wd{font-size:0.94rem;font-weight:700;color:#202124}"
        ".gs-ph{color:#5f6368;font-size:0.58rem;margin-bottom:3px}"
        ".gs-df{font-size:0.61rem;color:#3c4043;line-height:1.36}"
        ".gs-res{display:flex;flex-direction:column;gap:7px}"
        ".gs-r{display:flex;flex-direction:column;gap:1px}"
        ".gs-ru{font-size:0.54rem;color:#4d5156}"
        ".gs-rt{font-size:0.68rem;color:#1a0dab;font-weight:500}"
        ".gs-rs{font-size:0.58rem;color:#4d5156;line-height:1.32}";

    body_t *sb = &m->bodies[BODY_SEARCH];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-search\",\"flush\":true,\"frameless\":true,\"title\":\"Google Search\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)sb->base_x, (int)sb->base_y, (int)sb->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"gs-w\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-tb os-drag\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-tab\"},\"c\":[");
    jb_str(&j, word);
    jb_raw(&j, ",\" - Google Search\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-cap\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"gs-cb\"},\"c\":[\"-\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"gs-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"gs-cb\"},\"c\":[\"x\"]}"
               "]}]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-top\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-g\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#4285f4\"}},\"c\":[\"G\"]},"
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#ea4335\"}},\"c\":[\"o\"]},"
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#fbbc05\"}},\"c\":[\"o\"]},"
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#4285f4\"}},\"c\":[\"g\"]},"
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#34a853\"}},\"c\":[\"l\"]},"
               "{\"t\":\"span\",\"p\":{\"style\":{\"color\":\"#ea4335\"}},\"c\":[\"e\"]}"
               "]},{\"t\":\"div\",\"p\":{\"className\":\"gs-q\"},\"c\":[");
    jb_str(&j, cur->line);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"gs-bd\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-dic\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-wd\"},\"c\":[");
    jb_str(&j, word);
    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"gs-ph\"},\"c\":[");
    jb_str(&j, phon);
    jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"gs-df\"},\"c\":[");
    jb_str(&j, defn);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"gs-res\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-r\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-ru\"},\"c\":[\"en.wiktionary.org > wiki > savoir\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-rt\"},\"c\":[\"savoir - Wiktionary, the free dictionary\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-rs\"},\"c\":[\"French verb. il sait (third-person singular present): he knows, it knows.\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-r\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-ru\"},\"c\":[\"en.wikipedia.org > wiki > Ordinateur\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-rt\"},\"c\":[\"Ordinateur - Wikipedia\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"gs-rs\"},\"c\":[\"Car personne d'autre ne me connait par coeur.\"]}"
               "]}"
               "]}]}]}}");
    send_jb(fd, &j);
}

/* 4. Real Win10 Notepad (*coeur.txt) — live character-by-character typing */
static void render_note_window(int fd, mv_t *m, bool include_geom) {
    if (!m->note_open) return;

    char typed[160];
    int col = 1;
    get_typed_lyric(m, typed, sizeof(typed), &col);

    char doc[1024];
    size_t dlen = 0;
    doc[0] = '\0';
    int start = m->chat_n > 5 ? m->chat_n - 5 : 0;
    int end = m->chat_n > 0 ? m->chat_n - 1 : 0;
    int line_no = 1;
    for (int i = start; i < end && dlen + 96 < sizeof(doc); i++) {
        int w = snprintf(doc + dlen, sizeof(doc) - dlen, "%s\n", m->chat[i].text);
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
               "{\"t\":\"span\",\"p\":{\"className\":\"np-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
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

/* 5. Real Win10 SoulseekQt build 2024.2.1 [kitty] */
static void render_slsk_window(int fd, mv_t *m, bool include_geom) {
    if (!m->slsk_open) return;

    const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
    int dl_cnt = clamp_int(1 + (m->cue_idx % 8), 1, 9);
    int ks_int = 3810 + ((m->cur_ms / 400) * 97) % 1420;
    int ks_dec = ((m->cur_ms / 200) * 3) % 10;

    int active_row = -1;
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
        ".sq-hd,.sq-tr{display:grid;grid-template-columns:62px 22px 38px 88px minmax(150px,1fr) 60px 76px;gap:4px;align-items:center;padding:1.5px 5px;font-size:0.57rem;white-space:nowrap}"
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
                  "{\"t\":\"span\",\"p\":{\"className\":\"sq-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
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
                  "{\"t\":\"span\",\"c\":[\"v cannelle\"]},{\"t\":\"span\",\"c\":[\"Y\"]},{\"t\":\"span\",\"c\":[\"%d.%d\"]},"
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"  v\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"[2025] I Love My Computer/...\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"sq-tr%s\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},{\"t\":\"span\",\"c\":[\"\"]},"
                  "{\"t\":\"span\",\"c\":[\"01 j'ai envie de fuck mon ordinateur.flac\"]},{\"t\":\"span\",\"p\":{\"className\":\"sq-sz\"},\"c\":[\"38,409,216\"]},{\"t\":\"span\",\"c\":[\"16/44.1, 3m05s\"]}"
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

/* 6. Real Chrome // Gmail (live lyric inbox + live-typing Compose box) */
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
                  "{\"t\":\"span\",\"p\":{\"className\":\"gm-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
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

    int shown = 0;
    for (int i = m->chat_n - 1; i >= 0 && shown < 4; i--) {
        const chat_msg_t *ln = &m->chat[i];
        bool is_latest = (shown == 0);
        bool from_ordi = (strcmp(ln->nick, "ordinateur") == 0);
        const char *cls = is_latest ? "gm-row hi" : (from_ordi ? "gm-row un" : "gm-row");
        const char *sender = from_ordi ? "ordinateur" : (strcmp(ln->nick, "kitty") == 0 ? "me, ordinateur" : "system");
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
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-sbj\"},\"c\":[\"fuck mon ordinateur\"]},"
                   "{\"t\":\"span\",\"p\":{\"className\":\"gm-tm\"},\"c\":[\"00:00\"]}]}");
    }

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

/* 7. Real Win32 Wana Decrypt0r 2.0 */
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
                  "{\"t\":\"span\",\"p\":{\"className\":\"wc-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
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
                  "{\"t\":\"p\",\"p\":{\"className\":\"wc-dp\"},\"c\":[\"Many of your documents, photos, videos, databases and other files are no longer accessible because they have been encrypted.\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-dh\"},\"c\":[\"Can I Recover My Files?\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"wc-df\"},\"c\":[",
              tmr1, bar_pct, tmr2);
    jb_str(&j, files_ln);
    jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"wc-sb\"},\"c\":[\"^\",{\"t\":\"div\",\"p\":{\"className\":\"wc-sbt\"}},\"v\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-btc\"},\"c\":["
               "{\"t\":\"span\",\"c\":[\"BTC:\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-addr\"},\"c\":[\"13AM4VW2dhxYgXeQepoHkHSQuy6NgaEb94\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Copy\"]}"
               "]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-acts\"},\"c\":["
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Check Payment\"]},"
               "{\"t\":\"div\",\"p\":{\"className\":\"wc-bt\"},\"c\":[\"Decrypt\"]}"
               "]}"
               "]}]}]}}");
    send_jb(fd, &j);
}

/* 8. Authentic Windows Event Viewer (eventvwr.msc) */
static void dmesg_push_next(mv_t *m) {
    const dmesg_entry_t *e = &DMESG_SCRIPT[m->dmesg_script_idx % NUM_DMESG_SCRIPT];
    if (m->dmesg_script_idx < NUM_DMESG_SCRIPT - 1) m->dmesg_script_idx++;
    if (m->dmesg_n >= MAX_DMESG_LINES) {
        memmove(&m->dmesg[0], &m->dmesg[1], sizeof(dmesg_line_t) * (MAX_DMESG_LINES - 1));
        m->dmesg_n = MAX_DMESG_LINES - 1;
    }
    dmesg_line_t *ln = &m->dmesg[m->dmesg_n++];
    int sec = m->cur_ms / 1000;
    snprintf(ln->ts, sizeof(ln->ts), "12/24/2026 %02d:%02d:%02d", 1 + (sec / 3600), (sec / 60) % 60, sec % 60);
    ln->level = e->level;
    ln->event_id = e->event_id;
    ln->source = e->source;
    ln->msg = e->msg;
}

static void render_dmesg_window(int fd, mv_t *m, bool include_geom) {
    if (!m->dmesg_open) return;

    const dmesg_line_t *sel = (m->dmesg_n > 0) ? &m->dmesg[m->dmesg_n - 1] : NULL;
    int total_ev = 1380 + m->dmesg_script_idx;

    static const char *CSS =
        ".ev-w{background:#f0f0f0;color:#111;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.6rem;border:1px solid #8c8c8c;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
        ".ev-tb{background:#fff;color:#111;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:7px;font-size:0.62rem;border-bottom:1px solid #e4e4e4}"
        ".ev-tl{display:flex;align-items:center;gap:6px}"
        ".ev-cap{display:flex;height:100%}"
        ".ev-cb{width:28px;display:flex;align-items:center;justify-content:center;color:#222;font-size:0.65rem}"
        ".ev-cb.x:hover{background:#e81123;color:#fff}"
        ".ev-mn{display:flex;gap:12px;padding:2px 8px 3px;background:#f5f6f7;border-bottom:1px solid #d4d4d4;font-size:0.58rem;color:#111}"
        ".ev-bd{display:grid;grid-template-columns:132px minmax(0,1fr);height:352px;background:#fff}"
        ".ev-tr{background:#fff;border-right:1px solid #d0d0d0;padding:6px 4px;display:flex;flex-direction:column;gap:2px;font-size:0.58rem;color:#111}"
        ".ev-ti{padding:2px 5px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}"
        ".ev-ti.in1{padding-left:14px}"
        ".ev-ti.in2{padding-left:24px}"
        ".ev-ti.on{background:#cce8ff;border:1px solid #99d1ff;font-weight:600}"
        ".ev-mn2{display:flex;flex-direction:column;min-width:0;min-height:0;background:#fff}"
        ".ev-sh{background:#f5f6f7;border-bottom:1px solid #d0d0d0;padding:4px 8px;display:flex;justify-content:space-between;align-items:baseline}"
        ".ev-sh b{font-size:0.68rem;color:#111}"
        ".ev-sh span{font-size:0.55rem;color:#555}"
        ".ev-tbl{flex:1;min-height:0;overflow:hidden;display:flex;flex-direction:column;border-bottom:3px solid #e4e4e4}"
        ".ev-hd,.ev-row{display:grid;grid-template-columns:78px 116px 136px 52px minmax(0,1fr);gap:5px;align-items:center;padding:2px 6px;font-size:0.57rem;white-space:nowrap}"
        ".ev-hd{background:#f4f4f4;border-bottom:1px solid #d0d0d0;color:#222}"
        ".ev-hd span{border-right:1px solid #dcdcdc;padding-right:4px;overflow:hidden;text-overflow:ellipsis}"
        ".ev-hd span:last-child{border-right:none}"
        ".ev-row{border-bottom:1px solid #f0f0f0;color:#111;font-variant-numeric:tabular-nums}"
        ".ev-row.sel{background:#0078d7;color:#fff;font-weight:600}"
        ".ev-row span{overflow:hidden;text-overflow:ellipsis}"
        ".ev-lv{display:inline-flex;align-items:center;gap:4px}"
        ".ev-det{height:132px;background:#fff;display:flex;flex-direction:column;overflow:hidden}"
        ".ev-dh{background:#f5f6f7;border-bottom:1px solid #d8d8d8;padding:3px 8px;font-weight:600;font-size:0.6rem;color:#111}"
        ".ev-dtabs{display:flex;gap:2px;padding:4px 8px 0;background:#f5f6f7;border-bottom:1px solid #c8c8c8}"
        ".ev-dtab{padding:2px 8px;background:#e8e8e8;border:1px solid #c0c0c0;border-bottom:none;font-size:0.56rem}"
        ".ev-dtab.on{background:#fff;margin-bottom:-1px;padding-bottom:3px;font-weight:600}"
        ".ev-dmsg{padding:6px 8px;font-size:0.63rem;line-height:1.38;color:#111;border-bottom:1px solid #e6e6e6;min-height:46px;background:#fff}"
        ".ev-dmeta{padding:4px 8px;display:grid;grid-template-columns:1fr 1fr;gap:2px 12px;font-size:0.56rem;color:#333;background:#fafafa;flex:1}";

    body_t *db = &m->bodies[BODY_DMESG];
    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));
    jb_raw(&j, "{\"op\":\"mount\",\"id\":\"fmo-dmesg\",\"flush\":true,\"frameless\":true,\"title\":\"Event Viewer\"");
    if (include_geom) {
        jb_printf(&j, ",\"x\":%d,\"y\":%d,\"width\":%d", (int)db->base_x, (int)db->base_y, (int)db->w);
    }
    jb_raw(&j, ",\"css\":");
    jb_str(&j, CSS);
    jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"ev-w\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-tb os-drag\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-tl\"},\"c\":["
                  "{\"t\":\"svg\",\"p\":{\"width\":13,\"height\":13,\"viewBox\":\"0 0 16 16\"},\"c\":["
                  "{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":2,\"width\":13,\"height\":12,\"rx\":1,\"fill\":\"#2b6cb0\"}},"
                  "{\"t\":\"rect\",\"p\":{\"x\":3.5,\"y\":4.5,\"width\":9,\"height\":1.4,\"fill\":\"#fff\"}},"
                  "{\"t\":\"rect\",\"p\":{\"x\":3.5,\"y\":7.5,\"width\":9,\"height\":1.4,\"fill\":\"#fff\"}},"
                  "{\"t\":\"rect\",\"p\":{\"x\":3.5,\"y\":10.5,\"width\":6,\"height\":1.4,\"fill\":\"#ffd43b\"}}"
                  "]},\"Event Viewer\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-cap\"},\"c\":["
                  "{\"t\":\"span\",\"p\":{\"className\":\"ev-cb\"},\"c\":[\"-\"]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"ev-cb\"},\"c\":[{\"t\":\"svg\",\"p\":{\"width\":9,\"height\":9,\"viewBox\":\"0 0 10 10\"},\"c\":[{\"t\":\"rect\",\"p\":{\"x\":1.5,\"y\":1.5,\"width\":7,\"height\":7,\"fill\":\"none\",\"stroke\":\"currentColor\",\"stroke-width\":1.2}}]}]},"
                  "{\"t\":\"span\",\"p\":{\"className\":\"ev-cb x\"},\"c\":[\"x\"]}"
                  "]}]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-mn\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"File\"]},{\"t\":\"span\",\"c\":[\"Action\"]},{\"t\":\"span\",\"c\":[\"View\"]},{\"t\":\"span\",\"c\":[\"Help\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-bd\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-tr\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti\"},\"c\":[\"v Event Viewer (Local)\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in1\"},\"c\":[\"> Custom Views\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in1\"},\"c\":[\"v Windows Logs\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in2\"},\"c\":[\"Application\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in2\"},\"c\":[\"Security\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in2\"},\"c\":[\"Setup\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in2 on\"},\"c\":[\"System\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in2\"},\"c\":[\"Forwarded Events\"]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-ti in1\"},\"c\":[\"> Applications and Services\"]}"
                  "]},"
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-mn2\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-sh\"},\"c\":[{\"t\":\"b\",\"c\":[\"System\"]},{\"t\":\"span\",\"c\":[\"Number of events: %d\"]}]}"
                  ",{\"t\":\"div\",\"p\":{\"className\":\"ev-tbl\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-hd\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"Level\"]},{\"t\":\"span\",\"c\":[\"Date and Time\"]},{\"t\":\"span\",\"c\":[\"Source\"]},{\"t\":\"span\",\"c\":[\"Event ID\"]},{\"t\":\"span\",\"c\":[\"Message\"]}"
                  "]}",
              total_ev);

    int shown = 0;
    for (int i = m->dmesg_n - 1; i >= 0 && shown < 7; i--) {
        const dmesg_line_t *ln = &m->dmesg[i];
        bool is_sel = (shown == 0);
        const char *lv_name = (ln->level == 3) ? "Critical" : (ln->level == 2 ? "Error" : (ln->level == 1 ? "Warning" : "Information"));
        jb_printf(&j, ",{\"t\":\"div\",\"p\":{\"className\":\"ev-row%s\"},\"c\":["
                      "{\"t\":\"span\",\"p\":{\"className\":\"ev-lv\"},\"c\":[",
                  is_sel ? " sel" : "");
        if (ln->level >= 2) {
            jb_raw(&j, "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 14 14\"},\"c\":["
                       "{\"t\":\"circle\",\"p\":{\"cx\":7,\"cy\":7,\"r\":6,\"fill\":\"#d93025\"}},"
                       "{\"t\":\"path\",\"p\":{\"d\":\"M4.5 4.5 L9.5 9.5 M9.5 4.5 L4.5 9.5\",\"stroke\":\"#fff\",\"stroke-width\":1.8}}"
                       "]},");
        } else if (ln->level == 1) {
            jb_raw(&j, "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 14 14\"},\"c\":["
                       "{\"t\":\"polygon\",\"p\":{\"points\":\"7,1 13,12.5 1,12.5\",\"fill\":\"#f5c518\",\"stroke\":\"#8a6d00\",\"stroke-width\":0.8}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":6.3,\"y\":4.8,\"width\":1.4,\"height\":4.2,\"fill\":\"#111\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":6.3,\"y\":9.8,\"width\":1.4,\"height\":1.4,\"fill\":\"#111\"}}"
                       "]},");
        } else {
            jb_raw(&j, "{\"t\":\"svg\",\"p\":{\"width\":11,\"height\":11,\"viewBox\":\"0 0 14 14\"},\"c\":["
                       "{\"t\":\"circle\",\"p\":{\"cx\":7,\"cy\":7,\"r\":6,\"fill\":\"#0078d7\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":6.3,\"y\":6,\"width\":1.4,\"height\":4.5,\"fill\":\"#fff\"}},"
                       "{\"t\":\"rect\",\"p\":{\"x\":6.3,\"y\":3.6,\"width\":1.4,\"height\":1.4,\"fill\":\"#fff\"}}"
                       "]},");
        }
        jb_str(&j, lv_name);
        jb_raw(&j, "]},{\"t\":\"span\",\"c\":[");
        jb_str(&j, ln->ts);
        jb_raw(&j, "]},{\"t\":\"span\",\"c\":[");
        jb_str(&j, ln->source);
        jb_printf(&j, "]},{\"t\":\"span\",\"c\":[\"%d\"]},{\"t\":\"span\",\"c\":[", ln->event_id);
        jb_str(&j, ln->msg);
        jb_raw(&j, "]}]}");
        shown++;
    }

    const char *sel_src = sel ? sel->source : "EventLog";
    const char *sel_msg = sel ? sel->msg : "The Event log service was started.";
    const char *sel_ts  = sel ? sel->ts : "12/24/2026 01:22:00";
    int sel_id = sel ? sel->event_id : 6005;
    const char *sel_lv = (sel && sel->level == 3) ? "Critical" : ((sel && sel->level == 2) ? "Error" : ((sel && sel->level == 1) ? "Warning" : "Information"));

    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"ev-det\"},\"c\":["
                  "{\"t\":\"div\",\"p\":{\"className\":\"ev-dh\"},\"c\":[\"Event %d, ",
              sel_id);
    jb_raw(&j, sel_src);
    jb_raw(&j, "\"]},{\"t\":\"div\",\"p\":{\"className\":\"ev-dtabs\"},\"c\":["
               "{\"t\":\"span\",\"p\":{\"className\":\"ev-dtab on\"},\"c\":[\"General\"]},"
               "{\"t\":\"span\",\"p\":{\"className\":\"ev-dtab\"},\"c\":[\"Details\"]}"
               "]},{\"t\":\"div\",\"p\":{\"className\":\"ev-dmsg\"},\"c\":[");
    jb_str(&j, sel_msg);
    jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"ev-dmeta\"},\"c\":["
                  "{\"t\":\"span\",\"c\":[\"Log Name:  System\"]},"
                  "{\"t\":\"span\",\"c\":[\"Logged:  %s\"]},"
                  "{\"t\":\"span\",\"c\":[\"Source:  %s\"]},"
                  "{\"t\":\"span\",\"c\":[\"Event ID:  %d\"]},"
                  "{\"t\":\"span\",\"c\":[\"Level:  %s\"]},"
                  "{\"t\":\"span\",\"c\":[\"Computer:  CATMOD-PC\"]}"
                  "]}]}]}]}]}}",
              sel_ts, sel_src, sel_id, sel_lv);
    send_jb(fd, &j);
}

static const slam_card_t *find_slam_card(const char *word, int fallback_idx) {
    if (word) {
        for (int i = 0; i < NUM_SLAM_CARDS; i++) {
            if (strcmp(SLAM_CARDS[i].big, word) == 0) return &SLAM_CARDS[i];
        }
        if (strstr(word, "ORDINATEUR") != NULL || strstr(word, "ORDI") != NULL) return &SLAM_CARDS[1];
        if (strstr(word, "COEUR") != NULL) return &SLAM_CARDS[3];
        if (strstr(word, "SAIT") != NULL) return &SLAM_CARDS[2];
        if (strstr(word, "ENVIE") != NULL) return &SLAM_CARDS[4];
        if (strstr(word, "FRIENDS") != NULL) return &SLAM_CARDS[7];
    }
    return &SLAM_CARDS[fallback_idx % NUM_SLAM_CARDS];
}

/* ==================== 6-Archetype Authentic Internet Collage Engine ==================== */
/*
 * Archetypes:
 *   0 = Cropped Dictionary / Editorial Print Cutout (NO fake colored browser bar, exact matched sub!)
 *   1 = Wikipedia Userbox Card
 *   2 = Varied macOS Spotlight Search Bar
 *   3 = Varied YouTube Comment Card
 *   4 = Win10 Red-X System Error Dialog
 *   5 = Authentic Bluesky / Microblog Post Card
 */
static void spawn_collage(int fd, mv_t *m, int slot, int force_kind, const char *override_word) {
    slot = slot & 7;
    int idx = m->col_step++;
    int kind = (force_kind >= 0) ? force_kind : (idx % 6);

    static const float POS_X[8] = { 0.06f, 0.56f, 0.28f, 0.64f, 0.10f, 0.44f, 0.20f, 0.50f };
    static const float POS_Y[8] = { 0.08f, 0.10f, 0.36f, 0.46f, 0.54f, 0.18f, 0.24f, 0.56f };

    int w = (kind == 0) ? 400 : (kind == 2 ? 396 : (kind == 1 ? 290 : (kind == 3 ? 336 : (kind == 5 ? 344 : 308))));
    int jitter_x = ((idx * 53) % 64) - 32;
    int jitter_y = ((idx * 37) % 44) - 22;
    int x = clamp_int((int)(POS_X[slot] * (float)m->vp_w) + jitter_x, 12, clamp_int(m->vp_w - w - 14, 14, 1500));
    int y = clamp_int((int)(POS_Y[slot] * (float)m->vp_h) + jitter_y, 14, clamp_int(m->vp_h - 190, 40, 820));

    jbuf_t j;
    jb_init(&j, g_jbuf, sizeof(g_jbuf));

    if (kind == 0) {
        /* Authentic Cropped Dictionary / Editorial Cutout (zero fake browser chrome, exact matched definition!) */
        const slam_card_t *sc = find_slam_card(override_word, idx);
        const char *big = override_word ? override_word : sc->big;
        bool dark = ((idx & 1) == 1);
        const char *bg = dark ? "#0c0d11" : "#ffffff";
        const char *fg = dark ? "#ffffff" : "#111111";
        const char *bd = dark ? "#2e313d" : "#111111";

        static const char *CSS =
            "@keyframes fmoSl{0%{transform:scale(1.12);opacity:0.3}100%{transform:scale(1);opacity:1}}"
            ".cs-w{border:1px solid;font-family:Georgia,'Times New Roman',serif;padding:14px 18px 12px;display:flex;flex-direction:column;gap:5px;user-select:none;overflow:hidden;box-shadow:0 12px 32px rgba(0,0,0,0.55);animation:fmoSl 0.11s ease-out}"
            ".cs-big{font-size:clamp(1.75rem,3.3vw,2.65rem);font-weight:700;line-height:0.96;letter-spacing:-0.03em}"
            ".cs-hr{height:1px;background:currentColor;opacity:0.22;margin:2px 0}"
            ".cs-sub{font-family:Arial,sans-serif;font-size:0.61rem;opacity:0.74;display:flex;justify-content:space-between;gap:8px}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":\"Wiktionary\",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":",
                  slot, x, y, w);
        jb_str(&j, CSS);
        jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"cs-w os-drag\",\"style\":{\"background\":\"%s\",\"color\":\"%s\",\"borderColor\":\"%s\"}},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"cs-big\"},\"c\":[",
                  bg, fg, bd);
        jb_str(&j, big);
        jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"cs-hr\"}},"
                   "{\"t\":\"div\",\"p\":{\"className\":\"cs-sub\"},\"c\":[{\"t\":\"span\",\"c\":[");
        jb_str(&j, sc->sub);
        jb_raw(&j, "]},{\"t\":\"span\",\"c\":[\"[edit]\"]}]}]}}");
    } else if (kind == 1) {
        /* Authentic Wikipedia Userbox Floating Card */
        const userbox_t *u = &USERBOXES[idx % NUM_USERBOXES];
        static const char *CSS =
            ".cu-w{background:#fff;border:1px solid #9aa0a6;padding:6px;font-family:Arial,sans-serif;user-select:none}"
            ".cu-hd{font-size:0.55rem;color:#54595d;margin-bottom:4px;display:flex;justify-content:space-between}"
            ".cu-b{display:grid;grid-template-columns:46px minmax(0,1fr);border:1px solid}"
            ".cu-id{display:flex;align-items:center;justify-content:center;font-weight:900;font-size:0.86rem;padding:8px 4px}"
            ".cu-tx{padding:7px 8px;font-size:0.66rem;line-height:1.35;color:#111}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":\"Userbox\",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":",
                  slot, x, y, w);
        jb_str(&j, CSS);
        jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"cu-w os-drag\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"cu-hd\"},\"c\":[{\"t\":\"span\",\"c\":[\"Wikipedia:Userboxes\"]},{\"t\":\"span\",\"c\":[\"x\"]}]},"
                      "{\"t\":\"div\",\"p\":{\"className\":\"cu-b\",\"style\":{\"borderColor\":\"%s\",\"background\":\"%s\"}},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"cu-id\",\"style\":{\"background\":\"%s\",\"color\":\"%s\"}},\"c\":[",
                  u->border, u->body_bg, u->id_bg, u->id_fg);
        jb_str(&j, u->id);
        jb_raw(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"cu-tx\"},\"c\":[");
        jb_str(&j, u->body);
        jb_raw(&j, "]}]}]}}");
    } else if (kind == 2) {
        /* Varied macOS Spotlight Quick-Search Bar */
        static const char *SP_HITS[4] = {
            "coeur.txt",
            "06 Fuck Mon Ordinateur.flac",
            "Ordinateur — Wikipedia",
            "il_sait.txt",
        };
        static const char *SP_CATS[4] = {
            "Documents", "Music", "Safari", "Notes",
        };
        const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
        static const char *CSS =
            ".sp-w{background:rgba(28,30,36,0.96);color:#f5f6fa;font-family:-apple-system,'Helvetica Neue',Arial,sans-serif;border:1px solid rgba(255,255,255,0.22);border-radius:10px;overflow:hidden;user-select:none}"
            ".sp-in{display:flex;align-items:center;gap:10px;padding:10px 13px;border-bottom:1px solid rgba(255,255,255,0.12);font-size:0.94rem;font-weight:500}"
            ".sp-r{padding:6px 13px 8px;display:flex;justify-content:space-between;align-items:center;font-size:0.62rem;color:#aeb4c0;background:rgba(88,101,242,0.28)}"
            ".sp-rt{color:#fff;font-weight:600}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":\"Spotlight\",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":",
                  slot, x, y, w);
        jb_str(&j, CSS);
        jb_raw(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"sp-w os-drag\"},\"c\":["
                   "{\"t\":\"div\",\"p\":{\"className\":\"sp-in\"},\"c\":["
                   "{\"t\":\"svg\",\"p\":{\"width\":16,\"height\":16,\"viewBox\":\"0 0 16 16\"},\"c\":["
                   "{\"t\":\"circle\",\"p\":{\"cx\":7,\"cy\":7,\"r\":5,\"fill\":\"none\",\"stroke\":\"#9aa2b8\",\"stroke-width\":1.8}},"
                   "{\"t\":\"line\",\"p\":{\"x1\":11,\"y1\":11,\"x2\":14.5,\"y2\":14.5,\"stroke\":\"#9aa2b8\",\"stroke-width\":1.8}}"
                   "]},{\"t\":\"span\",\"c\":[");
        jb_str(&j, override_word ? override_word : cur->line);
        jb_raw(&j, "]}]},{\"t\":\"div\",\"p\":{\"className\":\"sp-r\"},\"c\":["
                   "{\"t\":\"span\",\"p\":{\"className\":\"sp-rt\"},\"c\":[\"Top Hit — ");
        jb_raw(&j, SP_HITS[idx & 3]);
        jb_raw(&j, "\"]},{\"t\":\"span\",\"c\":[\"");
        jb_raw(&j, SP_CATS[idx & 3]);
        jb_raw(&j, "\"]}]}]}}");
    } else if (kind == 3) {
        /* Varied YouTube Comment Card */
        static const char *YT_HND[4] = { "@ordinateur", "@cannelle", "@kitty", "@par_coeur" };
        static const char *YT_AV[4]  = { "O", "C", "K", "P" };
        static const char *YT_COL[4] = { "#ff2a6d", "#3b82f6", "#ec4899", "#8b5cf6" };
        static const char *YT_AGO[4] = { "2 minutes ago", "14 minutes ago", "1 hour ago", "3 days ago" };
        static const char *YT_LK[4]  = { "138", "412", "64", "2.1K" };
        int v = idx & 3;
        const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
        static const char *CSS =
            ".yt-w{background:#0f0f0f;color:#f1f1f1;font-family:Roboto,Arial,sans-serif;border:1px solid #303030;border-radius:8px;padding:10px 12px;display:flex;gap:10px;user-select:none}"
            ".yt-av{width:28px;height:28px;border-radius:50%;color:#fff;font-weight:700;font-size:0.72rem;display:flex;align-items:center;justify-content:center;flex-shrink:0}"
            ".yt-bd{display:flex;flex-direction:column;gap:4px;min-width:0;flex:1}"
            ".yt-hd{font-size:0.59rem;color:#aaaaaa;display:flex;gap:6px}"
            ".yt-hd b{color:#f1f1f1}"
            ".yt-tx{font-size:0.74rem;line-height:1.35;color:#fff}"
            ".yt-ac{font-size:0.57rem;color:#aaaaaa;display:flex;gap:12px;margin-top:2px}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":\"YouTube\",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":",
                  slot, x, y, w);
        jb_str(&j, CSS);
        jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"yt-w os-drag\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"yt-av\",\"style\":{\"background\":\"%s\"}},\"c\":[\"%s\"]},"
                      "{\"t\":\"div\",\"p\":{\"className\":\"yt-bd\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"yt-hd\"},\"c\":[{\"t\":\"b\",\"c\":[\"%s\"]},{\"t\":\"span\",\"c\":[\"%s\"]}]},"
                      "{\"t\":\"div\",\"p\":{\"className\":\"yt-tx\"},\"c\":[",
                  YT_COL[v], YT_AV[v], YT_HND[v], YT_AGO[v]);
        jb_str(&j, cur->line);
        jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"yt-ac\"},\"c\":[{\"t\":\"span\",\"c\":[\"^ %s\"]},{\"t\":\"span\",\"c\":[\"v\"]},{\"t\":\"span\",\"c\":[\"Reply\"]}]}]}]}}",
                  YT_LK[v]);
    } else if (kind == 5) {
        /* Authentic Microblog / Bluesky Post Card */
        static const char *BS_NM[3]  = { "kitty", "ordinateur", "cannelle" };
        static const char *BS_HD[3]  = { "@kitty.catmod.ing", "@ordinateur.bsky.social", "@cannelle.fr" };
        static const char *BS_TM[3]  = { "1:38 AM", "2:06 AM", "3:14 AM" };
        int v = idx % 3;
        const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
        static const char *CSS =
            ".bs-w{background:#ffffff;color:#0f1419;font-family:-apple-system,'Helvetica Neue',Arial,sans-serif;border:1px solid #cfd9de;border-radius:12px;padding:11px 13px;display:flex;flex-direction:column;gap:6px;box-shadow:0 10px 28px rgba(0,0,0,0.45);user-select:none}"
            ".bs-top{display:flex;align-items:center;gap:8px}"
            ".bs-av{width:28px;height:28px;border-radius:50%;background:#0085ff;color:#fff;font-weight:700;font-size:0.72rem;display:flex;align-items:center;justify-content:center;flex-shrink:0}"
            ".bs-nm{font-weight:700;font-size:0.68rem;line-height:1.15}"
            ".bs-hd{font-size:0.59rem;color:#536471}"
            ".bs-tx{font-size:0.82rem;line-height:1.35;color:#0f1419}"
            ".bs-ft{display:flex;justify-content:space-between;padding-top:5px;border-top:1px solid #eff3f4;font-size:0.58rem;color:#536471}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":\"Bluesky\",\"x\":%d,\"y\":%d,\"width\":%d,\"css\":",
                  slot, x, y, w);
        jb_str(&j, CSS);
        jb_printf(&j, ",\"tree\":{\"t\":\"div\",\"p\":{\"className\":\"bs-w os-drag\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"bs-top\"},\"c\":["
                      "{\"t\":\"div\",\"p\":{\"className\":\"bs-av\"},\"c\":[\"%c\"]},"
                      "{\"t\":\"div\",\"c\":[{\"t\":\"div\",\"p\":{\"className\":\"bs-nm\"},\"c\":[\"%s\"]},{\"t\":\"div\",\"p\":{\"className\":\"bs-hd\"},\"c\":[\"%s\"]}]}]},"
                      "{\"t\":\"div\",\"p\":{\"className\":\"bs-tx\"},\"c\":[",
                  (char)toupper((unsigned char)BS_NM[v][0]), BS_NM[v], BS_HD[v]);
        jb_str(&j, cur->line);
        jb_printf(&j, "]},{\"t\":\"div\",\"p\":{\"className\":\"bs-ft\"},\"c\":[{\"t\":\"span\",\"c\":[\"%s\"]},{\"t\":\"span\",\"c\":[\"14 reposts · 138 likes\"]}]}]}}",
                  BS_TM[v]);
    } else {
        /* Authentic Win10 Red-X System Error Dialog */
        const char *title = ERR_TITLES[idx % 6];
        const char *txt   = ERR_TEXTS[idx % 8];

        static const char *CSS =
            ".we-w{background:#fff;color:#111;font-family:'Segoe UI',Tahoma,Arial,sans-serif;font-size:0.68rem;border:1px solid #777;display:flex;flex-direction:column;user-select:none;overflow:hidden}"
            ".we-tb{background:#fff;height:24px;display:flex;align-items:center;justify-content:space-between;padding-left:8px;font-size:0.64rem;color:#111}"
            ".we-x{width:28px;height:100%;display:flex;align-items:center;justify-content:center;color:#333}"
            ".we-bd{display:flex;align-items:center;gap:10px;padding:12px 14px;background:#fff}"
            ".we-tx{font-size:0.69rem;color:#111;line-height:1.35}"
            ".we-ft{display:flex;justify-content:flex-end;padding:7px 10px;background:#f0f0f0;border-top:1px solid #dfdfdf}"
            ".we-ok{background:#e1e1e1;border:1px solid #0078d7;outline:1px dotted #333;outline-offset:-3px;padding:2px 22px;color:#111;font-size:0.65rem}";

        jb_printf(&j, "{\"op\":\"mount\",\"id\":\"fmo-col-%d\",\"flush\":true,\"frameless\":true,\"focus\":true,\"title\":", slot);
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
    }

    send_jb(fd, &j);
    m->col_mask |= (1 << slot);
    if (m->act == 1 || m->act == 2) {
        m->col_clear_ms = m->cur_ms + 2200;
    }
}

/* ==================== Beat-Synced Tiling-WM & Directed Choreography Engine ==================== */

static void step_motion(int fd, mv_t *m, float dt) {
    if (m->act == 0 || m->act == 9 || m->act == 11 || m->act == 13 || m->act == 14) return;

    float k = m->kick_env;
    m->kick_env *= powf(0.72f, dt);

    /* Crisp bar-downbeat invert pulse on Act 10 (75ms once per 4 beats) or subtle kick scale on Act 4/8 */
    uint64_t now = mono_ms();
    if (m->invert_on && now >= m->invert_until_ms) {
        m->invert_on = false;
        m->last_stage_scale = 1.0f;
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
    } else if (!m->invert_on) {
        float cs = 1.0f;
        if (m->act == 4) cs = 1.0f + k * 0.020f;
        else if (m->act == 3 || m->act == 8) cs = 1.0f + k * 0.014f;
        if (cs < 1.002f) cs = 1.0f;
        if (fabsf(cs - m->last_stage_scale) > 0.002f) {
            m->last_stage_scale = cs;
            if (cs == 1.0f) {
                send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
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

    int beat = (m->last_beat >= 0) ? m->last_beat : 0;

    for (int i = 0; i < NUM_BODIES; i++) {
        if (i == BODY_DISCORD && !m->discord_open) continue;
        if (i == BODY_NOTE    && !m->note_open) continue;
        if (i == BODY_WIKI    && !m->wiki_open) continue;
        if (i == BODY_SEARCH  && !m->search_open) continue;
        if (i == BODY_SLSK    && !m->slsk_open) continue;
        if (i == BODY_GMAIL   && !m->gmail_open) continue;
        if (i == BODY_WCRY    && !m->wcry_open) continue;
        if (i == BODY_DMESG   && !m->dmesg_open) continue;

        body_t *b = &m->bodies[i];
        float min_x = 12.0f;
        float max_x = (float)m->vp_w - b->w - 12.0f;
        if (max_x < min_x + 20.0f) max_x = min_x + 20.0f;
        float min_y = 14.0f;
        float max_y = (float)m->vp_h - b->h - 94.0f;
        if (max_y < min_y + 20.0f) max_y = min_y + 20.0f;
        float cx = ((float)m->vp_w - b->w) * 0.5f;
        float cy = ((float)m->vp_h - b->h - 86.0f) * 0.5f;

        float tx = b->base_x;
        float ty = b->base_y;
        float tscale = 1.0f + k * 0.028f;
        float op = 1.0f;
        bool hard_snap = false;

        if (m->act == 5) {
            /* ACT 5: PERCUSSIVE TILING-WM BEAT SNAP-CUTS (8 razor-sharp layouts locked to 138 BPM!) */
            hard_snap = true;
            int pat = beat & 7;
            float gap = 14.0f;
            float span_x = max_x - min_x;
            float span_y = max_y - min_y;
            tscale = 1.0f + k * 0.022f;

            if (pat == 0) {
                /* 2x2 Corners + Wana Decrypt0r Dead Center */
                if (i == BODY_DISCORD)      { tx = min_x; ty = min_y; }
                else if (i == BODY_SLSK)    { tx = max_x; ty = min_y; }
                else if (i == BODY_NOTE)    { tx = min_x; ty = max_y; }
                else if (i == BODY_WIKI)    { tx = max_x; ty = max_y; }
                else if (i == BODY_WCRY)    { tx = cx;    ty = cy; tscale = 1.05f + k * 0.03f; }
            } else if (pat == 1) {
                /* Master Left (SoulseekQt) + Tight Right Stack */
                if (i == BODY_SLSK)         { tx = min_x + gap; ty = cy; tscale = 1.06f + k * 0.025f; }
                else if (i == BODY_DISCORD) { tx = max_x; ty = min_y; }
                else if (i == BODY_WIKI)    { tx = max_x - 40.0f; ty = cy; }
                else if (i == BODY_NOTE)    { tx = max_x; ty = max_y; }
                else if (i == BODY_WCRY)    { tx = cx;    ty = min_y; }
            } else if (pat == 2) {
                /* Master Right (Wana Decrypt0r) + Tight Left Stack */
                if (i == BODY_WCRY)         { tx = max_x - gap; ty = cy; tscale = 1.06f + k * 0.025f; }
                else if (i == BODY_DISCORD) { tx = min_x; ty = min_y; }
                else if (i == BODY_NOTE)    { tx = min_x; ty = max_y; }
                else if (i == BODY_WIKI)    { tx = cx;    ty = max_y; }
                else if (i == BODY_SLSK)    { tx = cx - 40.0f; ty = min_y; }
            } else if (pat == 3) {
                /* Crisp Diagonal Step Cascade (TL -> BR) */
                int idx5 = (i == BODY_DISCORD) ? 0 : (i == BODY_WIKI ? 1 : (i == BODY_WCRY ? 2 : (i == BODY_SLSK ? 3 : 4)));
                tx = min_x + span_x * ((float)idx5 * 0.25f);
                ty = min_y + span_y * ((float)idx5 * 0.25f);
            } else if (pat == 4) {
                /* Top Cinema Strip + Bottom Symmetrical Split */
                if (i == BODY_WIKI)         { tx = min_x; ty = min_y; }
                else if (i == BODY_DISCORD) { tx = cx;    ty = min_y; }
                else if (i == BODY_SLSK)    { tx = max_x; ty = min_y; }
                else if (i == BODY_WCRY)    { tx = min_x + span_x * 0.16f; ty = max_y; }
                else if (i == BODY_NOTE)    { tx = max_x - span_x * 0.16f; ty = max_y; }
            } else if (pat == 5) {
                /* 1-Beat Solo Hero Cut: SoulseekQt dead-center! */
                if (i == BODY_SLSK)         { tx = cx; ty = cy; tscale = 1.12f + k * 0.03f; op = 1.0f; }
                else if (i == BODY_DISCORD) { tx = min_x; ty = min_y; op = 0.15f; }
                else if (i == BODY_WIKI)    { tx = max_x; ty = min_y; op = 0.15f; }
                else if (i == BODY_NOTE)    { tx = min_x; ty = max_y; op = 0.15f; }
                else if (i == BODY_WCRY)    { tx = max_x; ty = max_y; op = 0.15f; }
            } else if (pat == 6) {
                /* Reverse Diagonal Step Cascade (TR -> BL) */
                int idx5 = (i == BODY_SLSK) ? 0 : (i == BODY_WCRY ? 1 : (i == BODY_DISCORD ? 2 : (i == BODY_WIKI ? 3 : 4)));
                tx = max_x - span_x * ((float)idx5 * 0.25f);
                ty = min_y + span_y * ((float)idx5 * 0.25f);
            } else {
                /* 1-Beat Solo Hero Cut #2: Wana Decrypt0r dead-center! */
                if (i == BODY_WCRY)         { tx = cx; ty = cy; tscale = 1.12f + k * 0.03f; op = 1.0f; }
                else if (i == BODY_DISCORD) { tx = min_x; ty = min_y; op = 0.15f; }
                else if (i == BODY_SLSK)    { tx = max_x; ty = min_y; op = 0.15f; }
                else if (i == BODY_NOTE)    { tx = min_x; ty = max_y; op = 0.15f; }
                else if (i == BODY_WIKI)    { tx = max_x; ty = max_y; op = 0.15f; }
            }
        } else if (m->act == 10) {
            /* ACT 10: MAXIMUM-DENSITY HARD-CUT MONTAGE (all 5 real OS apps hard-snap every 2 beats under 8-slot collage!) */
            hard_snap = true;
            int pat = (beat / 2) & 3;
            float span_x = max_x - min_x;
            float span_y = max_y - min_y;
            tscale = 1.0f + k * 0.032f;

            if (pat == 0) {
                if (i == BODY_DISCORD)    { tx = min_x; ty = min_y; }
                else if (i == BODY_GMAIL) { tx = max_x; ty = min_y; }
                else if (i == BODY_SLSK)  { tx = min_x; ty = max_y; }
                else if (i == BODY_WIKI)  { tx = max_x; ty = max_y; }
                else if (i == BODY_WCRY)  { tx = cx;    ty = cy; tscale = 1.06f; }
            } else if (pat == 1) {
                if (i == BODY_GMAIL)      { tx = min_x; ty = min_y; }
                else if (i == BODY_WCRY)  { tx = max_x; ty = min_y; }
                else if (i == BODY_WIKI)  { tx = min_x; ty = max_y; }
                else if (i == BODY_DISCORD) { tx = max_x; ty = max_y; }
                else if (i == BODY_SLSK)  { tx = cx;    ty = cy; tscale = 1.06f; }
            } else if (pat == 2) {
                if (i == BODY_SLSK)       { tx = min_x + span_x * 0.10f; ty = min_y; }
                else if (i == BODY_DISCORD) { tx = max_x - span_x * 0.08f; ty = min_y + span_y * 0.18f; }
                else if (i == BODY_WCRY)  { tx = min_x; ty = max_y; }
                else if (i == BODY_GMAIL) { tx = cx; ty = cy; tscale = 1.07f; }
                else if (i == BODY_WIKI)  { tx = max_x; ty = max_y; }
            } else {
                if (i == BODY_WIKI)       { tx = min_x; ty = min_y; }
                else if (i == BODY_SLSK)  { tx = max_x; ty = min_y; }
                else if (i == BODY_GMAIL) { tx = min_x; ty = max_y; }
                else if (i == BODY_WCRY)  { tx = max_x; ty = max_y; }
                else if (i == BODY_DISCORD) { tx = cx;  ty = cy; tscale = 1.06f; }
            }
        } else if (m->act == 1 || m->act == 2 || m->act == 3) {
            /* Balanced centered workstation cluster (zero empty center void on 1080p/1440p!) */
            float cl_w = clamp_f((float)m->vp_w - 64.0f, 960.0f, 1260.0f);
            float cx0  = clamp_f(((float)m->vp_w - cl_w) * 0.5f, 20.0f, max_x);
            float top0 = clamp_f(((float)m->vp_h - 620.0f) * 0.36f, 22.0f, 140.0f);
            if (i == BODY_DISCORD) { tx = cx0; ty = top0 - k * 5.0f; }
            else if (i == BODY_NOTE) { tx = cx0 + 44.0f; ty = clamp_f(top0 + 308.0f, 280.0f, max_y) + k * 4.0f; }
            else if (i == BODY_WIKI) { tx = clamp_f(cx0 + cl_w - b->w, cx0 + 480.0f, max_x); ty = top0 + 18.0f + k * 5.0f; }
            else if (i == BODY_SEARCH) { tx = clamp_f(cx0 + cl_w - b->w - 42.0f, cx0 + 320.0f, max_x); ty = clamp_f(top0 + 292.0f, 220.0f, max_y) - k * 6.0f; }
        } else if (m->act == 4) {
            /* Chorus 1: Wana Decrypt0r + Discord + Wikipedia framing the 8-slot collage storm! */
            if (i == BODY_WCRY) { tx = cx; ty = clamp_f(cy - 12.0f, 20.0f, max_y) - k * 8.0f; }
            else if (i == BODY_DISCORD) { tx = 18.0f; ty = 32.0f; }
            else if (i == BODY_WIKI) { tx = max_x; ty = clamp_f(max_y - 16.0f, 40.0f, max_y); }
        } else if (m->act == 6) {
            /* Verse 2: SoulseekQt left + Chrome Gmail right (clean two-app focus!) */
            float total_w = m->bodies[BODY_SLSK].w + 26.0f + m->bodies[BODY_GMAIL].w;
            float left0 = clamp_f(((float)m->vp_w - total_w) * 0.5f, 16.0f, max_x);
            float mid_y = ((float)m->vp_h - 90.0f) * 0.5f;
            if (i == BODY_SLSK) { tx = left0; ty = mid_y - b->h * 0.5f - k * 5.0f; }
            else if (i == BODY_GMAIL) { tx = left0 + m->bodies[BODY_SLSK].w + 26.0f; ty = mid_y - b->h * 0.5f + k * 5.0f; }
            else if (i == BODY_SEARCH) { tx = cx; ty = 36.0f; }
        } else if (m->act == 7 || m->act == 8) {
            /* Build / Accelerando: dmesg -w hero centered + Wana Decrypt0r bottom-right + Discord bottom-left */
            if (i == BODY_DMESG) { tx = cx; ty = 28.0f - k * 4.0f; }
            else if (i == BODY_DISCORD) { tx = 18.0f; ty = max_y; }
            else if (i == BODY_WCRY) { tx = max_x; ty = max_y; }
        } else if (m->act == 12) {
            /* Final Groove: centered Discord + Chrome Gmail + SoulseekQt tucked below */
            float cl_w = clamp_f((float)m->vp_w - 64.0f, 960.0f, 1240.0f);
            float cx0  = clamp_f(((float)m->vp_w - cl_w) * 0.5f, 20.0f, max_x);
            if (i == BODY_DISCORD) { tx = cx0; ty = 34.0f - k * 4.0f; }
            else if (i == BODY_GMAIL) { tx = clamp_f(cx0 + cl_w - b->w, cx0 + 420.0f, max_x); ty = 34.0f + k * 4.0f; }
            else if (i == BODY_SLSK) { tx = cx; ty = max_y; }
            else if (i == BODY_SEARCH) { tx = cx; ty = 80.0f; }
        }

        if (hard_snap) {
            b->px = clamp_f(tx, min_x, max_x);
            b->py = clamp_f(ty, min_y, max_y);
            b->rot = 0.0f;
            b->scale = tscale;
        } else {
            float lp = 1.0f - powf(0.78f, dt);
            b->px += (clamp_f(tx, min_x, max_x) - b->px) * lp;
            b->py += (clamp_f(ty, min_y, max_y) - b->py) * lp;
            b->rot *= lp;
            b->scale += (tscale - b->scale) * (1.0f - powf(0.72f, dt));
        }

        float dx = b->px - b->base_x;
        float dy = b->py - b->base_y;

        if (!first) jb_raw(&j, ",");
        first = false;
        jb_printf(&j, "{\"id\":\"%s\",\"dx\":%.1f,\"dy\":%.1f,\"rot\":%.2f,\"scale\":%.3f,\"opacity\":%.2f,\"glow\":\"\"}",
                  BODY_IDS[i], dx, dy, b->rot, clamp_f(b->scale, 0.85f, 1.18f), op);
    }

    jb_raw(&j, "]}");
    send_jb(fd, &j);
}

/* ==================== Act Transitions (Hard Cuts Between Worlds!) ==================== */

static void apply_act(int fd, mv_t *m, int next_act) {
    int prev = m->act;
    m->act = next_act;

    if (prev == 0  && next_act != 0  && m->strobe_open)  { unmount_id(fd, "fmo-strobe");  m->strobe_open = false; }
    if (prev == 9  && next_act != 9  && m->silence_open) { unmount_id(fd, "fmo-silence"); m->silence_open = false; }
    if (prev == 11 && next_act != 11 && m->hud_open)     { unmount_id(fd, "fmo-hud");     m->hud_open = false; }
    if (prev == 14 && next_act != 14 && m->xp_open)      { unmount_id(fd, "fmo-xp");      m->xp_open = false; }

    /* Reset parent FX on every act cut */
    m->invert_on = false;
    send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"reset\":true}\n");
    m->last_stage_scale = 1.0f;

    /* Full-screen world-shift acts that clear ALL desktop clutter cleanly */
    if (next_act == 0 || next_act == 9 || next_act == 11 || next_act == 13 || next_act == 14) {
        clear_all_collages(fd, m);
        close_all_app_windows(fd, m);
        hide_builtin_desktop(fd);
        send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":0}\n");

        if (next_act == 0) {
            set_computer_banner(fd, m, -1);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ffffff\",\"bg\":\"#000000\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"06\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"WARN\"}\n");
            show_strobe_warning(fd, m);
        } else if (next_act == 9) {
            set_computer_banner(fd, m, -1);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shader\",\"preset\":\"calm\",\"customFrag\":null,\"glitch\":0,\"panic\":false}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ffffff\",\"bg\":\"#000000\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"...\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"...\"}\n");
            show_silence_overlay(fd, m);
        } else if (next_act == 11) {
            /* ACT 11 WORLD SHIFT: Luminous sky + razor-thin telemetry HUD! */
            push_shader(fd, SHADER_HUD_EUPHORIA, 0.08f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#7a98ff\",\"bg\":\"#070b1a\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"// connected to host\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"N77\"}\n");
            render_hud_overlay(fd, m);
        } else if (next_act == 13) {
            /* ACT 13: Raw 60fps B&W analog TV static snow! */
            set_computer_banner(fd, m, -1);
            push_shader(fd, SHADER_STATIC, 0.90f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ffffff\",\"bg\":\"#000000\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"NO SIGNAL\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"---\"}\n");
        } else {
            /* ACT 14: Pitch-black Windows XP Boot Screen Outro! */
            set_computer_banner(fd, m, -1);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shader\",\"preset\":\"calm\",\"customFrag\":null,\"glitch\":0,\"panic\":false}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#00a4ef\",\"bg\":\"#000000\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Ordinateur 06 Professional\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"06\"}\n");
            show_xp_outro(fd, m);
        }
        render_ctrl_bar(fd, m);
        return;
    }

    switch (next_act) {
        case 1: /* Intro: real desktop snaps in! Discord + Notepad + Wikipedia/Userboxes */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_DESKTOP, 0.08f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\",\"bg\":\"#090b12\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"#ordinateur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"138.0\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");   m->slsk_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail");  m->gmail_open = false; }
            if (m->wcry_open)   { unmount_id(fd, "fmo-wcry");   m->wcry_open = false; }
            if (m->dmesg_open)  { unmount_id(fd, "fmo-dmesg");  m->dmesg_open = false; }
            if (m->search_open) { unmount_id(fd, "fmo-search"); m->search_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->note_open)    { m->note_open = true;    render_note_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            break;

        case 2: /* Verse 1A: lived-in desktop + live typing */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_DESKTOP, 0.10f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#090b12\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"mon ordinateur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"par coeur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (m->slsk_open)  { unmount_id(fd, "fmo-slsk");  m->slsk_open = false; }
            if (m->gmail_open) { unmount_id(fd, "fmo-gmail"); m->gmail_open = false; }
            if (m->wcry_open)  { unmount_id(fd, "fmo-wcry");  m->wcry_open = false; }
            if (m->dmesg_open) { unmount_id(fd, "fmo-dmesg"); m->dmesg_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->note_open)    { m->note_open = true;    render_note_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            break;

        case 3: /* Verse 1B: escalating desktop + collage stabs */
            push_shader(fd, SHADER_DESKTOP, 0.18f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\",\"bg\":\"#090a14\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":4}\n");
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->note_open)    { m->note_open = true;    render_note_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            if (!m->search_open)  { m->search_open = true;  render_search_window(fd, m, true); }
            break;

        case 4: /* CHORUS 1: 100x INFOHAZARD COLLAGE STORM + Wana Decrypt0r! */
            push_shader(fd, SHADER_COLLAGE, 0.34f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\",\"bg\":\"#0c030a\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Wana Decrypt0r 2.0\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"COEUR\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":6}\n");
            if (m->note_open)   { unmount_id(fd, "fmo-note");   m->note_open = false; }
            if (m->search_open) { unmount_id(fd, "fmo-search"); m->search_open = false; }
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");   m->slsk_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail");  m->gmail_open = false; }
            if (m->dmesg_open)  { unmount_id(fd, "fmo-dmesg");  m->dmesg_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            if (!m->wcry_open)    { m->wcry_open = true;    render_wcry_window(fd, m, true); }
            /* Kick off immediate 3-card collage burst on Chorus 1 downbeat! */
            spawn_collage(fd, m, 0, 0, "MON ORDINATEUR");
            spawn_collage(fd, m, 1, 1, NULL);
            spawn_collage(fd, m, 2, 2, "fuck mon ordinateur");
            break;

        case 5: /* POST-CHORUS 1: 60fps DVD Bounce (Discord + SoulseekQt + Wana + Wikipedia + Notepad) + collage stabs! */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_COLLAGE, 0.32f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#05d9e8\",\"bg\":\"#050812\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"SoulseekQt\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":6}\n");
            if (m->search_open) { unmount_id(fd, "fmo-search"); m->search_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail");  m->gmail_open = false; }
            if (m->dmesg_open)  { unmount_id(fd, "fmo-dmesg");  m->dmesg_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->slsk_open)    { m->slsk_open = true;    render_slsk_window(fd, m, true); }
            if (!m->wcry_open)    { m->wcry_open = true;    render_wcry_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            if (!m->note_open)    { m->note_open = true;    render_note_window(fd, m, true); }
            break;

        case 6: /* Verse 2: clean eye of the storm (SoulseekQt + Chrome // Gmail!) */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_DESKTOP, 0.08f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\",\"bg\":\"#080a12\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"SoulseekQt + Gmail\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"1411k\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (m->discord_open) { unmount_id(fd, "fmo-discord"); m->discord_open = false; }
            if (m->note_open)    { unmount_id(fd, "fmo-note");    m->note_open = false; }
            if (m->wiki_open)    { unmount_id(fd, "fmo-wiki");    m->wiki_open = false; }
            if (m->wcry_open)    { unmount_id(fd, "fmo-wcry");    m->wcry_open = false; }
            if (m->dmesg_open)   { unmount_id(fd, "fmo-dmesg");   m->dmesg_open = false; }
            if (m->search_open)  { unmount_id(fd, "fmo-search");  m->search_open = false; }
            if (!m->slsk_open)   { m->slsk_open = true;  render_slsk_window(fd, m, true); }
            if (!m->gmail_open)  { m->gmail_open = true; render_gmail_window(fd, m, true); }
            break;

        case 7: /* Stutter Build: Windows Event Viewer hero + Wana + Discord */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_CASCADE, 0.28f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#0078d7\",\"bg\":\"#090b12\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Event Viewer\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"LOGS\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":4}\n");
            if (m->slsk_open)   { unmount_id(fd, "fmo-slsk");   m->slsk_open = false; }
            if (m->gmail_open)  { unmount_id(fd, "fmo-gmail");  m->gmail_open = false; }
            if (m->wiki_open)   { unmount_id(fd, "fmo-wiki");   m->wiki_open = false; }
            if (m->note_open)   { unmount_id(fd, "fmo-note");   m->note_open = false; }
            if (m->search_open) { unmount_id(fd, "fmo-search"); m->search_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->wcry_open)    { m->wcry_open = true;    render_wcry_window(fd, m, true); }
            if (!m->dmesg_open) {
                m->dmesg_open = true;
                if (m->dmesg_n == 0) {
                    dmesg_push_next(m);
                    dmesg_push_next(m);
                    dmesg_push_next(m);
                }
                render_dmesg_window(fd, m, true);
            }
            break;

        case 8: /* Accelerando: Event Viewer Critical/Error storm + Win10 Red-X cascade! */
            push_shader(fd, SHADER_CASCADE, 0.88f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#d93025\",\"bg\":\"#0f0206\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Critical Error\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"ERR\"}\n");
            if (!m->dmesg_open) {
                m->dmesg_open = true;
                if (m->dmesg_script_idx < 20) m->dmesg_script_idx = 20;
                dmesg_push_next(m);
                render_dmesg_window(fd, m, true);
            }
            if (!m->wcry_open) { m->wcry_open = true; render_wcry_window(fd, m, true); }
            break;

        case 10: /* CHORUS 2 CLIMAX: 60fps DVD Bounce + MAXIMUM 8-SLOT INFOHAZARD COLLAGE STORM!! */
            push_shader(fd, SHADER_COLLAGE, 0.44f, true);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\",\"bg\":\"#0c020a\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"MON ORDINATEUR\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"<3\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":10}\n");
            if (m->dmesg_open)  { unmount_id(fd, "fmo-dmesg");  m->dmesg_open = false; }
            if (m->note_open)   { unmount_id(fd, "fmo-note");   m->note_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->slsk_open)    { m->slsk_open = true;    render_slsk_window(fd, m, true); }
            if (!m->gmail_open)   { m->gmail_open = true;   render_gmail_window(fd, m, true); }
            if (!m->wcry_open)    { m->wcry_open = true;    render_wcry_window(fd, m, true); }
            if (!m->wiki_open)    { m->wiki_open = true;    render_wiki_window(fd, m, true); }
            spawn_collage(fd, m, 0, 0, "MON ORDINATEUR");
            spawn_collage(fd, m, 1, 1, NULL);
            spawn_collage(fd, m, 2, 0, "PAR COEUR");
            spawn_collage(fd, m, 3, 5, NULL);
            break;

        case 12: /* Final Groove: clean desktop return (Discord + Chrome Gmail live-compose + SoulseekQt) */
            clear_all_collages(fd, m);
            push_shader(fd, SHADER_DESKTOP, 0.08f, false);
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#f5a9b8\",\"bg\":\"#090b12\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"title\",\"title\":\"Inbox (138)\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"clock\",\"text\":\"par coeur\"}\n");
            send_str(fd, "{\"op\":\"desktop\",\"action\":\"shimeji\",\"cmd\":\"set\",\"count\":2}\n");
            if (m->wcry_open)   { unmount_id(fd, "fmo-wcry");   m->wcry_open = false; }
            if (m->dmesg_open)  { unmount_id(fd, "fmo-dmesg");  m->dmesg_open = false; }
            if (m->wiki_open)   { unmount_id(fd, "fmo-wiki");   m->wiki_open = false; }
            if (m->note_open)   { unmount_id(fd, "fmo-note");   m->note_open = false; }
            if (m->search_open) { unmount_id(fd, "fmo-search"); m->search_open = false; }
            if (!m->discord_open) { m->discord_open = true; render_discord_window(fd, m, true); }
            if (!m->gmail_open)   { m->gmail_open = true;   render_gmail_window(fd, m, true); }
            if (!m->slsk_open)    { m->slsk_open = true;    render_slsk_window(fd, m, true); }
            break;
    }

    render_ctrl_bar(fd, m);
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

    /* Lyric cues -> live Discord, Wikipedia, SoulseekQt, Chrome Gmail, Notepad, Google Search + collage word-slams! */
    int target_cue = 0;
    for (int i = 0; i < NUM_CUES; i++) {
        if (m->cur_ms >= CUES[i].ms) target_cue = i;
        else break;
    }
    if (target_cue != m->cue_idx) {
        m->cue_idx = target_cue;
        const cue_t *c = &CUES[target_cue];
        chat_add(m, c->nick, c->color, c->line);
        if (m->act != 0 && m->act != 9 && m->act != 13 && m->act != 14) {
            m->last_type_len = -1;
            if (m->discord_open) render_discord_window(fd, m, false);
            if (m->wiki_open)    render_wiki_window(fd, m, false);
            if (m->slsk_open)    render_slsk_window(fd, m, false);
            if (m->gmail_open)   render_gmail_window(fd, m, false);
            if (m->note_open)    render_note_window(fd, m, false);
            if (m->search_open)  render_search_window(fd, m, false);
            if (m->hud_open)     render_hud_overlay(fd, m);

            if (c->trigger_search && m->act != 11) {
                if (!m->search_open) {
                    m->search_open = true;
                    render_search_window(fd, m, true);
                } else {
                    render_search_window(fd, m, false);
                }
                m->search_until_ms = m->cur_ms + 3200;
            }

            if (c->slam_word && m->act != 11) {
                spawn_collage(fd, m, m->col_step & 7, 0, c->slam_word);
            }
        }
    }

    /* Auto-dismiss temporary Google Search popup on calm verses after 3.2s */
    if (m->search_open && (m->act == 2 || m->act == 6 || m->act == 12) &&
        m->search_until_ms > 0 && (m->cur_ms >= m->search_until_ms || m->cur_ms < m->search_until_ms - 6000)) {
        unmount_id(fd, "fmo-search");
        m->search_open = false;
        m->search_until_ms = 0;
    }

    /* Auto-dismiss temporary verse collage cards after 2.2s so they never linger over Discord/Wikipedia */
    if (m->col_mask != 0 && (m->act == 1 || m->act == 2) &&
        m->col_clear_ms > 0 && (m->cur_ms >= m->col_clear_ms || m->cur_ms < m->col_clear_ms - 5000)) {
        clear_all_collages(fd, m);
        m->col_clear_ms = 0;
    }

    /* All 9 vocal-synced "I LOVE MY COMPUTER" banners! */
    int want_banner = (m->act != 0 && m->act != 9 && m->act != 13 && m->act != 14)
        ? banner_idx_for_ms(m->cur_ms)
        : -1;
    if (want_banner != m->banner_idx) {
        set_computer_banner(fd, m, want_banner);
    }

    /* Smooth character-by-character live typing in Win10 Notepad & Chrome Gmail Compose! */
    if ((m->note_open || (m->gmail_open && (m->act == 6 || m->act == 12))) &&
        m->act != 0 && m->act != 9 && m->act != 11 && m->act != 13 && m->act != 14) {
        const cue_t *cur = &CUES[clamp_int(m->cue_idx, 0, NUM_CUES - 1)];
        int full_len = (int)strlen(cur->line);
        int elapsed = m->cur_ms - cur->ms;
        int cur_len = (elapsed < 0) ? 1 : clamp_int(elapsed / 48 + 1, 1, full_len);
        int step_len = (cur_len >= full_len) ? full_len : (cur_len & ~1);
        if (step_len != m->last_type_len) {
            m->last_type_len = step_len;
            if (m->note_open) render_note_window(fd, m, false);
            if (m->gmail_open && (m->act == 6 || m->act == 12)) render_gmail_window(fd, m, false);
        }
    }

    /* 138.0 BPM beats */
    int beat = (int)((double)m->cur_ms / BEAT_MS);
    if (beat != m->last_beat) {
        m->last_beat = beat;
        m->kick_env = 1.0f;

        /* Act 3 (Verse 1B build): drop a crisp collage card every 4 beats */
        if (m->act == 3 && (beat % 4) == 0) {
            spawn_collage(fd, m, (beat / 4) & 3, (beat / 4) % 4, NULL);
        }

        /* Act 4 (Chorus 1): FULL INFOHAZARD COLLAGE STORM — new tile every single beat! */
        if (m->act == 4) {
            spawn_collage(fd, m, beat & 7, -1, NULL);
            if ((beat % 4) == 0) {
                send_str(fd, (beat & 4)
                    ? "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\"}\n"
                    : "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#05d9e8\"}\n");
            }
            if (m->wcry_open) {
                m->wcry_count += 53 + (beat & 15) * 9;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
            if (m->wiki_open && (beat % 2) == 0) render_wiki_window(fd, m, false);
        }

        /* Act 5 (Post-Chorus 1 DVD): collage stab every 2 beats on top of 60fps bouncing apps! */
        if (m->act == 5) {
            if ((beat % 2) == 0) spawn_collage(fd, m, (beat / 2) & 3, (beat / 2) % 6, NULL);
            if ((beat % 4) == 0) {
                send_str(fd, (beat & 4)
                    ? "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#05d9e8\"}\n"
                    : "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\"}\n");
                if (m->slsk_open) render_slsk_window(fd, m, false);
                if (m->wcry_open) { m->wcry_count += 67; m->wcry_file_idx++; render_wcry_window(fd, m, false); }
            }
        }

        /* Act 7 (Stutter Build): scrolling dmesg + occasional dark collage stab */
        if (m->act == 7) {
            bool fire = (m->cur_ms < 92000) ? ((beat % 2) == 0) : true;
            if (fire && m->dmesg_open) {
                dmesg_push_next(m);
                render_dmesg_window(fd, m, false);
            }
            if ((beat % 4) == 0) {
                spawn_collage(fd, m, (beat / 4) & 3, ((beat / 4) & 1) ? 4 : 0, NULL);
            }
            if (m->wcry_open && (beat % 2) == 0) {
                m->wcry_count += 93;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
        }

        /* Act 10 (Chorus 2 Climax): MAXIMUM HARD-CUT MONTAGE — 1-bar downbeat invert flash + dense collage! */
        if (m->act == 10) {
            if ((beat % 4) == 0) {
                send_str(fd, "{\"op\":\"desktop\",\"action\":\"stageFx\",\"dx\":0,\"dy\":0,\"rot\":0,\"scale\":1.015,\"invert\":1}\n");
                m->invert_on = true;
                m->invert_until_ms = mono_ms() + 72;
                send_str(fd, (beat & 4)
                    ? "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#ff2a6d\"}\n"
                    : "{\"op\":\"desktop\",\"action\":\"theme\",\"accent\":\"#5bcefa\"}\n");
                if (m->slsk_open)  render_slsk_window(fd, m, false);
                if (m->gmail_open) render_gmail_window(fd, m, false);
                if (m->wcry_open)  { m->wcry_count += 117; m->wcry_file_idx++; render_wcry_window(fd, m, false); }
            }
        }

        /* Act 11 (HUD World Shift): tick live telemetry readout on every beat! */
        if (m->act == 11 && m->hud_open) {
            render_hud_overlay(fd, m);
        }

        if (m->wiki_open && (m->act == 1 || m->act == 2 || m->act == 3) && (beat % 2) == 0) {
            render_wiki_window(fd, m, false);
        }
    }

    /* Half-beats on Act 8 accelerando & Act 10 montage climax! */
    int hb = (int)((double)m->cur_ms / (BEAT_MS * 0.5));
    if (hb != m->last_hb) {
        m->last_hb = hb;
        if (m->act == 8) {
            m->kick_env = 0.88f;
            if (m->dmesg_open) {
                if (m->dmesg_script_idx < 20) m->dmesg_script_idx = 20;
                dmesg_push_next(m);
                render_dmesg_window(fd, m, false);
            }
            spawn_collage(fd, m, hb & 7, (hb % 3 == 0) ? 0 : 4, NULL);
            if (m->wcry_open && (hb % 2) == 0) {
                m->wcry_count += 181;
                m->wcry_file_idx++;
                render_wcry_window(fd, m, false);
            }
        } else if (m->act == 10) {
            /* Half-beat rapid-fire 8-slot Infohazard collage montage! */
            spawn_collage(fd, m, hb & 7, -1, NULL);
        }
    }

    /* 60fps dt-scaled GPU window motion + 1Hz transport bar update */
    uint64_t now = mono_ms();
    if (m->last_motion_ms == 0 || now - m->last_motion_ms >= 14) {
        float dt = (m->last_motion_ms == 0)
            ? 1.0f
            : clamp_f((float)(now - m->last_motion_ms) / 33.333f, 0.35f, 2.2f);
        m->last_motion_ms = now;
        step_motion(fd, m, dt);
    }

    int disp_sec = m->cur_ms / 1000;
    if (disp_sec != m->last_disp_sec) {
        m->last_disp_sec = disp_sec;
        render_ctrl_bar(fd, m);
    }
}

/* ==================== Event Dispatch ==================== */

static void chat_rebuild_for_ms(mv_t *m, int ms) {
    m->chat_n = 0;
    int target = 0;
    for (int i = 0; i < NUM_CUES; i++) {
        if (ms >= CUES[i].ms) {
            target = i;
            const cue_t *c = &CUES[i];
            if (m->chat_n >= MAX_CHAT_LINES) {
                memmove(&m->chat[0], &m->chat[1], sizeof(chat_msg_t) * (MAX_CHAT_LINES - 1));
                m->chat_n = MAX_CHAT_LINES - 1;
            }
            chat_msg_t *it = &m->chat[m->chat_n++];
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
        if (strcmp(surf, "fmo-ctrl") == 0)        { g_stop = 1; }
        else if (strcmp(surf, "fmo-discord") == 0) { m->discord_open = false; }
        else if (strcmp(surf, "fmo-note") == 0)    { m->note_open = false; }
        else if (strcmp(surf, "fmo-wiki") == 0)    { m->wiki_open = false; }
        else if (strcmp(surf, "fmo-search") == 0)  { m->search_open = false; }
        else if (strcmp(surf, "fmo-slsk") == 0)    { m->slsk_open = false; }
        else if (strcmp(surf, "fmo-gmail") == 0)   { m->gmail_open = false; }
        else if (strcmp(surf, "fmo-wcry") == 0)    { m->wcry_open = false; }
        else if (strcmp(surf, "fmo-dmesg") == 0)   { m->dmesg_open = false; }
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
            render_ctrl_bar(fd, m);
            return;
        }
        if (strcmp(id, "fmo:seek") == 0 || strncmp(id, "fmo:jump:", 9) == 0) {
            int target_ms = 0;
            if (strcmp(id, "fmo:seek") == 0) {
                int cx = 0, cw = 0;
                json_get_int(line, "x", &cx);
                if (!json_get_int(line, "w", &cw) || cw <= 0) cw = 610;
                cx = clamp_int(cx, 0, cw);
                target_ms = (int)(((int64_t)cx * TRACK_DUR_MS) / cw);
            } else {
                target_ms = atoi(id + 9);
            }
            m->cur_ms = target_ms;
            m->last_beat = -1;
            m->last_hb = -1;
            m->last_disp_sec = -1;
            chat_rebuild_for_ms(m, target_ms);
            if (target_ms < 109900) { m->dmesg_n = 0; m->dmesg_script_idx = 0; }
            char sk[96];
            snprintf(sk, sizeof(sk), "{\"op\":\"audio\",\"action\":\"mediaSeek\",\"ms\":%d}\n", target_ms);
            send_str(fd, sk);
            if (m->paused && strncmp(id, "fmo:jump:", 9) == 0) {
                m->paused = false;
                send_str(fd, "{\"op\":\"audio\",\"action\":\"mediaResume\"}\n");
            }
            step_timeline(fd, m);
            if (m->discord_open) render_discord_window(fd, m, false);
            if (m->wiki_open)    render_wiki_window(fd, m, false);
            if (m->slsk_open)    render_slsk_window(fd, m, false);
            if (m->gmail_open)   render_gmail_window(fd, m, false);
            if (m->note_open)    render_note_window(fd, m, false);
            render_ctrl_bar(fd, m);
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
    m.act = -1;
    m.cue_idx = 0;
    m.last_beat = -1;
    m.last_hb = -1;
    m.last_disp_sec = -1;
    m.last_stage_scale = 1.0f;
    m.banner_idx = -1;
    m.wcry_count = 138;

    /* Centered workstation cluster base geometries + distinct diagonal DVD-bounce velocities */
    float cl_w = clamp_f((float)m.vp_w - 64.0f, 960.0f, 1260.0f);
    float cx0  = clamp_f(((float)m.vp_w - cl_w) * 0.5f, 20.0f, (float)m.vp_w - 600.0f);
    float top0 = clamp_f(((float)m.vp_h - 620.0f) * 0.36f, 22.0f, 140.0f);
    init_body(&m, BODY_DISCORD, cx0,                                               top0,                                                 552.0f, 286.0f,  7.4f,  5.6f, 1);
    init_body(&m, BODY_NOTE,    cx0 + 44.0f,                                       clamp_f(top0 + 308.0f, 180.0f, (float)m.vp_h - 290.0f), 472.0f, 206.0f,  6.2f, -4.9f, 2);
    init_body(&m, BODY_WIKI,    clamp_f(cx0 + cl_w - 580.0f, cx0 + 420.0f, (float)m.vp_w - 600.0f), top0 + 18.0f,                         580.0f, 258.0f, -8.1f,  6.0f, 3);
    init_body(&m, BODY_SEARCH,  clamp_f(cx0 + cl_w - 530.0f, cx0 + 300.0f, (float)m.vp_w - 510.0f), clamp_f(top0 + 292.0f, 220.0f, (float)m.vp_h - 320.0f), 492.0f, 252.0f, 6.8f, 5.1f, 5);
    init_body(&m, BODY_SLSK,    clamp_f((float)m.vp_w - 610.0f, 16.0f, 1280.0f),   78.0f,                                                584.0f, 288.0f, -7.2f,  5.5f, 4);
    init_body(&m, BODY_GMAIL,   38.0f,                                             clamp_f((float)m.vp_h - 390.0f, 60.0f, 620.0f),       516.0f, 318.0f,  7.6f, -6.1f, 5);
    init_body(&m, BODY_WCRY,    clamp_f(((float)m.vp_w - 500.0f) * 0.5f, 16.0f, 1280.0f), 72.0f,                                         500.0f, 272.0f,  8.3f,  6.4f, 0);
    init_body(&m, BODY_DMESG,   clamp_f(((float)m.vp_w - 760.0f) * 0.5f, 16.0f, 1140.0f), 26.0f,                                         760.0f, 404.0f,  0.0f,  0.0f, 3);

    chat_add(&m, CUES[0].nick, CUES[0].color, CUES[0].line);

    printf("fmo: playing %s over /dev/dom0 (ctrl-c or stop button to exit)\n", AUDIO_URL);
    fflush(stdout);

    hide_builtin_desktop(fd);

    char play_cmd[160];
    snprintf(play_cmd, sizeof(play_cmd), "{\"op\":\"audio\",\"action\":\"mediaPlay\",\"url\":\"%s\"}\n", AUDIO_URL);
    send_str(fd, play_cmd);
    apply_act(fd, &m, 0);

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
                    break;
                }
            }
            if (got_media && !g_stop) {
                step_timeline(fd, &m);
            }
        }
    }

    restore_desktop(fd);
    close(fd);
    return 0;
}
