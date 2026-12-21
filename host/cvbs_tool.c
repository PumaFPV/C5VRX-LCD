/* C5VRX-LCD port: host harness for the portable composite decoder.
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * Streams a raw sample file (one byte per byte of the producer's ring, so a
 * [D,D] capture uses --stride 2) through a power-of-two ring in chunks, as
 * the firmware's DMA would, and runs cvbs_process() after every chunk.
 * Writes one JSON line of quality per field and, optionally, the displayed
 * image as PGM (rows the decoder did not refresh keep their old content,
 * exactly like the LCD).
 *
 *   cvbs_tool in.u8 [--stride N] [--ring SAMPLES] [--chunk SAMPLES]
 *             [--filter nearest|linear|box] [--width W] [--height H]
 *             [--std auto|pal|ntsc] [--crop PERMILLE]
 *             [--pgm PREFIX] [--fields FIRST:LAST] [--stats FILE]
 *             [--lag-every N --lag SAMPLES]   (simulate a stalled consumer) */
#include "cvbs_decoder.h"
#include "cvbs_synth.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint8_t *img; unsigned w, h;
    uint8_t *rgb; const cvbs_decoder_t *dec;
    const char *pgm; unsigned first, last;
    FILE *stats;
    unsigned fields;
} host_t;

static void on_row(void *ctx, uint16_t row, const uint8_t *px, uint16_t width)
{
    host_t *h = ctx;
    if (row < h->h) memcpy(h->img + (size_t)row * h->w, px, width);
    if (h->rgb && row < h->h) {
        unsigned cells;
        const int16_t *c = cvbs_row_chroma(h->dec, &cells);
        uint8_t *o = h->rgb + (size_t)row * h->w * 3u;
        for (unsigned i = 0; i < width; ++i) {
            const int y = getenv("CHROMA_ONLY") ? 110 : px[i];
            const int u = c ? c[2 * (i / CVBS_CHROMA_CELL)] : 0, v = c ? c[2 * (i / CVBS_CHROMA_CELL) + 1] : 0;
            int r = y + (1140 * v) / 1000, g = y - (395 * u + 581 * v) / 1000, b = y + (2032 * u) / 1000;
            o[3 * i] = (uint8_t)(r < 0 ? 0 : r > 255 ? 255 : r);
            o[3 * i + 1] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
            o[3 * i + 2] = (uint8_t)(b < 0 ? 0 : b > 255 ? 255 : b);
        }
    }
}

static void on_field(void *ctx, const cvbs_field_info_t *f)
{
    host_t *h = ctx;
    if (h->stats)
        fprintf(h->stats, "{\"field\":%u,\"parity\":%u,\"std\":%u,\"lock\":%u,\"vlocked\":%u,\"lines\":%u,"
                "\"found\":%u,\"missed\":%u,\"lost\":%u,\"rows\":%u,\"tip\":%u,\"blank\":%u,"
                "\"jitter_q8\":%d,\"period\":%.4f}\n",
                (unsigned)f->field, f->parity, f->standard, f->lock, f->vlocked, f->lines,
                f->syncs_found, f->syncs_missed, f->lines_lost, f->rows_out, f->tip, f->blank,
                f->jitter_q8, f->period_q16 / 65536.0);
    if (h->pgm && f->field >= h->first && f->field <= h->last) {
        char name[512];
        snprintf(name, sizeof(name), "%s_%05u.pgm", h->pgm, (unsigned)f->field);
        FILE *o = fopen(name, "wb");
        if (o) {
            fprintf(o, "P5\n%u %u\n255\n", h->w, h->h);
            fwrite(h->img, 1, (size_t)h->w * h->h, o);
            fclose(o);
        }
        if (h->rgb) {
            snprintf(name, sizeof(name), "%s_%05u.ppm", h->pgm, (unsigned)f->field);
            o = fopen(name, "wb");
            if (o) {
                fprintf(o, "P6\n%u %u\n255\n", h->w, h->h);
                fwrite(h->rgb, 1, (size_t)h->w * h->h * 3u, o);
                fclose(o);
            }
        }
    }
    ++h->fields;
}

int main(int argc, char **argv)
{
    if (argc < 2) { fprintf(stderr, "usage: %s in.u8 [options]\n", argv[0]); return 2; }
    const char *in = argv[1];
    double seconds = 0.5;
    unsigned stride = 1, ring = 16384, chunk = 2048, lag_every = 0, lag = 0;
    /* --holes P: like the C5VRX-LCD loopback, the producer writes 1024-sample
     * nodes and closes P per mille of them short (64..400 samples left with
     * stale ring data); the real stream continues in the next node. The
     * decoder is told (cvbs_hole) unless --no-hole-info. */
    unsigned holes_pm = 0, hole_info = 1;
    uint32_t hole_rng = 12345u;
    cvbs_config_t cfg = {.width = 284, .height = 240, .standard = CVBS_STD_AUTO, .filter = CVBS_FILTER_LINEAR};
    host_t h = {0};
    h.last = 0xffffffffu;
    const char *stats_path = NULL;
    for (int i = 2; i < argc; ++i) {
        const char *a = argv[i], *v = i + 1 < argc ? argv[i + 1] : "";
        if (!strcmp(a, "--stride")) { stride = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--ring")) { ring = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--holes")) { holes_pm = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--no-hole-info")) { hole_info = 0; }
        else if (!strcmp(a, "--chunk")) { chunk = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--width")) { cfg.width = (uint16_t)atoi(v); ++i; }
        else if (!strcmp(a, "--height")) { cfg.height = (uint16_t)atoi(v); ++i; }
        else if (!strcmp(a, "--crop")) { cfg.hcrop_permille = (uint16_t)atoi(v); ++i; }
        else if (!strcmp(a, "--acq-budget")) { cfg.acq_budget = (uint32_t)atoi(v); ++i; }
        else if (!strcmp(a, "--colour")) { cfg.colour = (uint8_t)atoi(v); ++i; }
        else if (!strcmp(a, "--chroma-smooth")) { cfg.chroma_smooth = (uint8_t)atoi(v); ++i; }
        else if (!strcmp(a, "--chroma-every")) { cfg.chroma_every = (uint8_t)atoi(v); ++i; }
        else if (!strcmp(a, "--field-mask")) { cfg.field_mask = (uint8_t)atoi(v); ++i; }
        else if (!strcmp(a, "--filter")) {
            cfg.filter = !strcmp(v, "nearest") ? CVBS_FILTER_NEAREST : !strcmp(v, "box") ? CVBS_FILTER_BOX : CVBS_FILTER_LINEAR; ++i;
        } else if (!strcmp(a, "--std")) {
            cfg.standard = !strcmp(v, "pal") ? CVBS_STD_PAL : !strcmp(v, "ntsc") ? CVBS_STD_NTSC : CVBS_STD_AUTO; ++i;
        } else if (!strcmp(a, "--pgm")) { h.pgm = v; ++i; }
        else if (!strcmp(a, "--fields")) { sscanf(v, "%u:%u", &h.first, &h.last); ++i; }
        else if (!strcmp(a, "--stats")) { stats_path = v; ++i; }
        else if (!strcmp(a, "--lag-every")) { lag_every = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--lag")) { lag = (unsigned)atoi(v); ++i; }
        else if (!strcmp(a, "--seconds")) { seconds = atof(v); ++i; }
        else { fprintf(stderr, "unknown option %s\n", a); return 2; }
    }
    if (ring & (ring - 1u)) { fprintf(stderr, "--ring must be a power of two\n"); return 2; }
    /* "synth:pal" / "synth:ntsc": the on-target generator (cvbs_synth.c), --seconds long */
    FILE *f = NULL;
    cvbs_synth_t synth;
    const bool use_synth = !strncmp(in, "synth:", 6);
    uint64_t synth_total = (uint64_t)(seconds * 20e6);
    if (use_synth) cvbs_synth_init(&synth, !strcmp(in + 6, "ntsc"));
    else {
        f = fopen(in, "rb");
        if (!f) { perror(in); return 1; }
    }
    h.w = cfg.width; h.h = cfg.height;
    h.img = calloc((size_t)h.w * h.h, 1);
    if (cfg.colour) h.rgb = calloc((size_t)h.w * h.h, 3u);
    if (stats_path) { h.stats = fopen(stats_path, "w"); if (!h.stats) { perror(stats_path); return 1; } }

    uint8_t *ringbuf = calloc((size_t)ring * stride, 1);
    void *mem = malloc(cvbs_decoder_size());
    cvbs_decoder_t *d = cvbs_init(mem, &cfg);
    h.dec = d;
    cvbs_set_callbacks(d, on_row, on_field, &h);
    cvbs_attach(d, ringbuf, ring, (uint8_t)stride, 0);

    uint8_t *buf = malloc((size_t)chunk * stride);
    uint64_t head = 0;
    unsigned chunks = 0;
    size_t got;
    while (use_synth) {
        /* The generator writes whole lines straight into the ring. */
        const uint64_t target = head + chunk;
        if (head >= synth_total) break;
        head = cvbs_synth_fill(&synth, ringbuf, ring, (uint8_t)stride, target);
        cvbs_process(d, head);
    }
    while (!use_synth && (got = fread(buf, stride, chunk, f)) > 0) {
        for (size_t i = 0; i < got; ++i) {
            if (holes_pm && (head & 1023u) == 0u) {
                hole_rng = hole_rng * 1103515245u + 12345u;
                if ((hole_rng >> 16) % 1000u < holes_pm) {
                    const uint32_t len = 64u + (hole_rng >> 8) % 337u;
                    if (hole_info) cvbs_hole(d, head + 1024u - len, len);
                    /* the node takes 1024 - len real samples, the rest stays stale */
                    for (size_t k = 0; k < 1024u - len && i < got; ++k, ++i, ++head)
                        memcpy(ringbuf + (size_t)(head & (ring - 1u)) * stride, buf + i * stride, stride);
                    head += len;
                    if (i >= got) break;
                }
            }
            memcpy(ringbuf + (size_t)(head & (ring - 1u)) * stride, buf + i * stride, stride);
            ++head;
        }
        ++chunks;
        /* A stalled consumer: skip the decode for `lag` samples' worth of chunks. */
        if (lag_every && chunks % lag_every == 0u) {
            unsigned skip = (lag + chunk - 1u) / chunk;
            while (skip-- && (got = fread(buf, stride, chunk, f)) > 0) {
                for (size_t i = 0; i < got; ++i)
                    memcpy(ringbuf + (size_t)((head + i) & (ring - 1u)) * stride, buf + i * stride, stride);
                head += got;
            }
        }
        cvbs_process(d, head);
    }
    if (f) fclose(f);
    const cvbs_stats_t *s = cvbs_stats(d);
    printf("{\"samples\":%llu,\"reads\":%llu,\"reads_per_sample\":%.3f,\"fields\":%u,\"lines\":%u,"
           "\"found\":%u,\"missed\":%u,\"lost\":%u,\"relocks\":%u,\"lock_at\":%llu,\"std\":%u}\n",
           (unsigned long long)head, (unsigned long long)s->reads, head ? (double)s->reads / (double)head : 0.0,
           s->fields, s->lines, s->syncs_found, s->syncs_missed, s->lines_lost, s->relocks,
           (unsigned long long)s->lock_at, (unsigned)cvbs_standard(d));
    if (h.stats) fclose(h.stats);
    if (h.rgb && h.pgm) {   /* last state, also without a complete field (gappy captures) */
        char name[512];
        snprintf(name, sizeof(name), "%s_last.ppm", h.pgm);
        FILE *o = fopen(name, "wb");
        if (o) { fprintf(o, "P6\n%u %u\n255\n", h.w, h.h); fwrite(h.rgb, 1, (size_t)h.w * h.h * 3u, o); fclose(o); }
    }
    free(buf); free(mem); free(ringbuf); free(h.img);
    return 0;
}
