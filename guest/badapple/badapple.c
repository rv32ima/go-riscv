#define _POSIX_C_SOURCE 200809L
#include <X11/Xlib.h>
#include <X11/Xutil.h>
#include <X11/keysym.h>
#include <X11/extensions/XShm.h>
#include <alsa/asoundlib.h>
#include <pthread.h>
#include <stdatomic.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

typedef struct {
    char magic[4];
    uint16_t width;
    uint16_t height;
    uint16_t fps;
    uint16_t pad;
    uint32_t num_frames;
} BappHeader;

typedef struct {
    const char *pcm_path;
    int loop;
    atomic_int running;
    atomic_int paused;
    atomic_int active;
    atomic_uint_fast64_t played_frames; // 44100 Hz stereo frames played
    atomic_uint_fast64_t generation;    // increments on loop restart
} AudioState;

static uint64_t now_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void sleep_ns(uint64_t ns) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ns / 1000000000ULL);
    ts.tv_nsec = (long)(ns % 1000000000ULL);
    nanosleep(&ts, NULL);
}

static void *audio_thread(void *arg) {
    AudioState *as = (AudioState *)arg;
    FILE *f = fopen(as->pcm_path, "rb");
    if (!f) {
        fprintf(stderr, "badapple audio: cannot open %s\n", as->pcm_path);
        return NULL;
    }

    snd_pcm_t *pcm = NULL;
    int err = snd_pcm_open(&pcm, "hw:0,0", SND_PCM_STREAM_PLAYBACK, 0);
    if (err < 0) {
        fprintf(stderr, "badapple audio: snd_pcm_open(hw:0,0) failed: %s\n", snd_strerror(err));
        fclose(f);
        return NULL;
    }

    err = snd_pcm_set_params(
            pcm,
            SND_PCM_FORMAT_S16_LE,
            SND_PCM_ACCESS_RW_INTERLEAVED,
            2,      // stereo
            44100,  // 44.1 kHz
            1,      // allow soft resample if needed
            120000  // 120ms buffer latency
        );
    if (err < 0) {
        fprintf(stderr, "badapple audio: snd_pcm_set_params failed: %s\n", snd_strerror(err));
        snd_pcm_close(pcm);
        fclose(f);
        return NULL;
    }
    fprintf(stderr, "badapple audio: streaming 44100Hz stereo S16_LE on hw:0,0!\n");

    const size_t chunk_frames = 1024;
    const size_t chunk_bytes = chunk_frames * 4;
    uint8_t *buf = malloc(chunk_bytes);
    if (!buf) {
        snd_pcm_close(pcm);
        fclose(f);
        return NULL;
    }

    atomic_store(&as->active, 1);

    while (atomic_load(&as->running)) {
        if (atomic_load(&as->paused)) {
            sleep_ns(15000000ULL);
            continue;
        }
        size_t n = fread(buf, 1, chunk_bytes, f);
        if (n < 4) {
            if (!as->loop) break;
            rewind(f);
            atomic_store(&as->played_frames, 0);
            atomic_fetch_add(&as->generation, 1);
            continue;
        }
        snd_pcm_uframes_t frames = (snd_pcm_uframes_t)(n / 4);
        const uint8_t *ptr = buf;
        while (frames > 0 && atomic_load(&as->running)) {
            snd_pcm_sframes_t written = snd_pcm_writei(pcm, ptr, frames);
            if (written < 0) {
                written = snd_pcm_recover(pcm, (int)written, 1);
                if (written < 0) {
                    goto done;
                }
                continue;
            }
            ptr += (size_t)written * 4;
            frames -= (snd_pcm_uframes_t)written;

            snd_pcm_sframes_t delay = 0;
            uint64_t total = atomic_load(&as->played_frames) + (uint64_t)written;
            atomic_store(&as->played_frames, total);
            (void)delay;
        }
    }

done:
    snd_pcm_drop(pcm);
    snd_pcm_close(pcm);
    free(buf);
    fclose(f);
    atomic_store(&as->active, 0);
    return NULL;
}

static void decode_frame(const uint8_t *src, uint32_t src_len, uint32_t *dst,
                         uint32_t width, uint32_t height,
                         uint32_t *dirty_y0, uint32_t *dirty_y1) {
    uint32_t total_px = width * height;
    uint32_t pos = 0;
    uint32_t out = 0;
    const uint32_t black = 0x0011111b;
    const uint32_t white = 0x00f5e0dc;
    uint32_t color = black;

    uint32_t first_diff = total_px;
    uint32_t last_diff = 0;

    while (pos < src_len && out < total_px) {
        uint32_t run = src[pos++];
        if (run == 255) {
            if (pos + 2 > src_len) break;
            run = (uint32_t)src[pos] | ((uint32_t)src[pos + 1] << 8);
            pos += 2;
        }
        if (out + run > total_px) {
            run = total_px - out;
        }
        uint32_t end = out + run;
        uint32_t *p = dst + out;
        uint32_t *pe = dst + end;
        uint32_t i = out;
        while (p < pe) {
            if (*p != color) {
                if (i < first_diff) first_diff = i;
                last_diff = i;
                *p = color;
            }
            p++;
            i++;
        }
        out = end;
        color = (color == black) ? white : black;
    }
    while (out < total_px) {
        if (dst[out] != black) {
            if (out < first_diff) first_diff = out;
            last_diff = out;
            dst[out] = black;
        }
        out++;
    }

    if (first_diff <= last_diff) {
        *dirty_y0 = first_diff / width;
        *dirty_y1 = last_diff / width;
    } else {
        *dirty_y0 = 1;
        *dirty_y1 = 0;
    }
}

int main(int argc, char **argv) {
    const char *path = "/usr/share/badapple/badapple.bin";
    const char *pcm_path = "/usr/share/badapple/badapple.pcm";
    int loop = 1;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--once") == 0) {
            loop = 0;
        } else {
            path = argv[i];
        }
    }

    FILE *f = fopen(path, "rb");
    if (!f) {
        perror(path);
        return 1;
    }

    BappHeader hdr;
    if (fread(&hdr, sizeof(hdr), 1, f) != 1 || memcmp(hdr.magic, "BAPP", 4) != 0) {
        fprintf(stderr, "invalid BAPP header in %s\n", path);
        fclose(f);
        return 1;
    }

    fseek(f, 0, SEEK_END);
    long fsize = ftell(f);
    fseek(f, sizeof(hdr), SEEK_SET);
    size_t body_len = (size_t)(fsize - (long)sizeof(hdr));
    uint8_t *body = malloc(body_len);
    if (!body || fread(body, 1, body_len, f) != body_len) {
        fprintf(stderr, "failed to read stream\n");
        fclose(f);
        return 1;
    }
    fclose(f);

    const uint8_t **frame_ptrs = malloc(sizeof(uint8_t *) * hdr.num_frames);
    uint32_t *frame_lens = malloc(sizeof(uint32_t) * hdr.num_frames);
    size_t off = 0;
    uint32_t valid_frames = 0;
    for (uint32_t i = 0; i < hdr.num_frames && off + 4 <= body_len; i++) {
        uint32_t flen;
        memcpy(&flen, body + off, 4);
        off += 4;
        if (off + flen > body_len) break;
        frame_ptrs[valid_frames] = body + off;
        frame_lens[valid_frames] = flen;
        off += flen;
        valid_frames++;
    }

    Display *dpy = XOpenDisplay(NULL);
    if (!dpy) {
        fprintf(stderr, "failed to open X display\n");
        return 1;
    }
    int scr = DefaultScreen(dpy);
    Visual *vis = DefaultVisual(dpy, scr);
    int depth = DefaultDepth(dpy, scr);

    Window win = XCreateSimpleWindow(
        dpy, RootWindow(dpy, scr),
        20, 20, hdr.width, hdr.height, 2,
        0xff79c6, 0x11111b
    );
    XStoreName(dpy, win, "Bad Apple!! on go-riscv RV64GC");
    XSizeHints *hints = XAllocSizeHints();
    if (hints) {
        hints->flags = USPosition | USSize | PMinSize | PMaxSize;
        hints->x = 20;
        hints->y = 20;
        hints->width = hdr.width;
        hints->height = hdr.height;
        hints->min_width = hdr.width;
        hints->min_height = hdr.height;
        hints->max_width = hdr.width;
        hints->max_height = hdr.height;
        XSetWMNormalHints(dpy, win, hints);
        XFree(hints);
    }
    XSelectInput(dpy, win, ExposureMask | KeyPressMask | StructureNotifyMask);
    Atom wm_delete = XInternAtom(dpy, "WM_DELETE_WINDOW", False);
    XSetWMProtocols(dpy, win, &wm_delete, 1);
    XMapWindow(dpy, win);

    GC gc = XCreateGC(dpy, win, 0, NULL);
    uint32_t total_px = (uint32_t)hdr.width * (uint32_t)hdr.height;

    XShmSegmentInfo shminfo;
    int use_shm = 0;
    XImage *img = NULL;
    uint32_t *pixels = NULL;

    if (XShmQueryExtension(dpy)) {
        img = XShmCreateImage(dpy, vis, (unsigned int)depth, ZPixmap, NULL, &shminfo, hdr.width, hdr.height);
        if (img) {
            shminfo.shmid = shmget(IPC_PRIVATE, (size_t)img->bytes_per_line * (size_t)img->height, IPC_CREAT | 0600);
            if (shminfo.shmid >= 0) {
                shminfo.shmaddr = img->data = shmat(shminfo.shmid, NULL, 0);
                shminfo.readOnly = False;
                if (shminfo.shmaddr != (char *)-1 && XShmAttach(dpy, &shminfo)) {
                    XSync(dpy, False);
                    shmctl(shminfo.shmid, IPC_RMID, NULL);
                    pixels = (uint32_t *)img->data;
                    use_shm = 1;
                }
            }
        }
    }

    if (!use_shm) {
        pixels = calloc(total_px, sizeof(uint32_t));
        img = XCreateImage(
            dpy, vis, (unsigned int)depth, ZPixmap, 0,
            (char *)pixels, hdr.width, hdr.height, 32, 0
        );
    }
    memset(pixels, 0, (size_t)total_px * sizeof(uint32_t));

    AudioState audio = {
        .pcm_path = pcm_path,
        .loop = loop,
        .running = 1,
        .paused = 0,
        .active = 0,
        .played_frames = 0,
        .generation = 0,
    };
    pthread_t ath;
    int has_ath = (pthread_create(&ath, NULL, audio_thread, &audio) == 0);

    uint32_t fps = hdr.fps ? hdr.fps : 30;
    uint64_t frame_ns = 1000000000ULL / fps;
    uint64_t start_ns = now_ns();
    uint32_t frame = 0;
    uint64_t last_gen = 0;
    int paused = 0;
    int running = 1;
    int need_full_blit = 1;

    while (running) {
        while (XPending(dpy)) {
            XEvent ev;
            XNextEvent(dpy, &ev);
            if (ev.type == ClientMessage && (Atom)ev.xclient.data.l[0] == wm_delete) {
                running = 0;
            } else if (ev.type == KeyPress) {
                KeySym ks = XLookupKeysym(&ev.xkey, 0);
                if (ks == XK_q || ks == XK_Escape) {
                    running = 0;
                } else if (ks == XK_space) {
                    paused = !paused;
                    atomic_store(&audio.paused, paused);
                    if (!paused) {
                        start_ns = now_ns() - (uint64_t)frame * frame_ns;
                    }
                }
            } else if (ev.type == Expose) {
                need_full_blit = 1;
            }
        }
        if (!running) break;

        if (paused) {
            sleep_ns(15000000ULL);
            continue;
        }

        uint32_t target;
        if (atomic_load(&audio.active)) {
            uint64_t gen = atomic_load(&audio.generation);
            if (gen != last_gen) {
                last_gen = gen;
                frame = 0;
            }
            // Compensate ~120ms ALSA buffer latency (~5292 samples) so video matches audible sound.
            uint64_t played = atomic_load(&audio.played_frames);
            uint64_t audible = (played > 5292) ? (played - 5292) : 0;
            target = (uint32_t)((audible * fps) / 44100ULL);
            if (target >= valid_frames) {
                target = valid_frames - 1;
            }
        } else {
            uint64_t elapsed = now_ns() - start_ns;
            target = (uint32_t)(elapsed / frame_ns);
            if (target >= valid_frames) {
                if (!loop) break;
                start_ns = now_ns();
                frame = 0;
                target = 0;
            }
        }

        if (target >= frame) {
            frame = target;
            uint32_t y0 = 0, y1 = hdr.height - 1;
            decode_frame(frame_ptrs[frame], frame_lens[frame], pixels, hdr.width, hdr.height, &y0, &y1);
            if (need_full_blit) {
                y0 = 0;
                y1 = hdr.height - 1;
                need_full_blit = 0;
            }
            if (y0 <= y1) {
                uint32_t h = y1 - y0 + 1;
                if (use_shm) {
                    XShmPutImage(dpy, win, gc, img, 0, (int)y0, 0, (int)y0, hdr.width, h, False);
                } else {
                    XPutImage(dpy, win, gc, img, 0, (int)y0, 0, (int)y0, hdr.width, h);
                }
                XSync(dpy, False);
            }
            frame++;
        } else {
            sleep_ns(5000000ULL);
        }
    }

    atomic_store(&audio.running, 0);
    if (has_ath) {
        pthread_join(ath, NULL);
    }

    if (use_shm) {
        XShmDetach(dpy, &shminfo);
        XDestroyImage(img);
        shmdt(shminfo.shmaddr);
    } else {
        XDestroyImage(img);
    }
    XFreeGC(dpy, gc);
    XDestroyWindow(dpy, win);
    XCloseDisplay(dpy);
    free(frame_ptrs);
    free(frame_lens);
    free(body);
    return 0;
}
