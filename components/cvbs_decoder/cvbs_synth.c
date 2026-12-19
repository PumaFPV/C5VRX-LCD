/* C5VRX-LCD port: portable synthetic composite source (see cvbs_synth.h).
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * Integer-only (the ESP32-C5 has no FPU): picture geometry is computed per
 * line as spans; the same test card as host/cvbs_gen.py "moving". */
#include "cvbs_synth.h"
#include <string.h>

typedef struct {
    uint32_t period_q8;
    uint16_t lines, hsync, eq, broad, a0, aw;
} synth_std_t;

static const synth_std_t k_pal = {1280u << 8, 625u, 94u, 47u, 546u, 210u, 1040u};
static const synth_std_t k_ntsc = {325404u, 525u, 94u, 46u, 542u, 188u, 1053u};

/* Half-line pulse types. */
enum { P_NONE, P_H, P_EQ, P_BROAD };

/* Line n (1-based) -> pulse in each half, and video: 0 none, 1 full, 2 second half, 3 first half. */
static void pal_line(unsigned n, uint8_t *a, uint8_t *b, uint8_t *v)
{
    *a = P_H; *b = P_NONE; *v = 0;
    if (n == 1 || n == 2 || n == 314 || n == 315) { *a = P_BROAD; *b = P_BROAD; }
    else if (n == 3) { *a = P_BROAD; *b = P_EQ; }
    else if (n == 4 || n == 5 || n == 311 || n == 312 || n == 316 || n == 317 || n == 624 || n == 625) { *a = P_EQ; *b = P_EQ; }
    else if (n == 313) { *a = P_EQ; *b = P_BROAD; }
    else if (n == 318) { *a = P_EQ; }
    else if (n == 23) *v = 2;
    else if (n == 623) { *b = P_EQ; *v = 3; }
    else if ((n >= 24 && n <= 310) || (n >= 336 && n <= 622)) *v = 1;
}

static void ntsc_line(unsigned n, uint8_t *a, uint8_t *b, uint8_t *v)
{
    *a = P_H; *b = P_NONE; *v = 0;
    if (n <= 3 || (n >= 7 && n <= 9) || n == 264 || n == 265 || n == 270 || n == 271) { *a = P_EQ; *b = P_EQ; }
    else if ((n >= 4 && n <= 6) || n == 267 || n == 268) { *a = P_BROAD; *b = P_BROAD; }
    else if (n == 266) { *a = P_EQ; *b = P_BROAD; }
    else if (n == 269) { *a = P_BROAD; *b = P_EQ; }
    else if (n == 272) { *a = P_EQ; }
    else if (n == 263) { *b = P_EQ; *v = 3; }
    else if ((n >= 22 && n <= 262) || (n >= 285 && n <= 525)) *v = 1;
}

/* Picture y (Q16, 0..65535) of frame line n, or -1. Matches cvbs_gen.field_line_y. */
static int32_t picture_y(bool ntsc, unsigned n)
{
    const int32_t al = ntsc ? 240 : 288;
    int32_t k;
    if (!ntsc) {
        if (n >= 23 && n <= 310) k = 2 * (int32_t)(n - 23);
        else if (n >= 336 && n <= 623) k = 2 * (int32_t)(n - 336) + 1;
        else return -1;
    } else {
        if (n >= 22 && n <= 261) k = 2 * (int32_t)(n - 22);
        else if (n >= 285 && n <= 524) k = 2 * (int32_t)(n - 285) + 1;
        else return -1;
    }
    return (int32_t)(((int64_t)(2 * k + 1) << 16) / (4 * al));
}

static uint32_t isqrt64(uint64_t v)
{
    uint64_t r = 0, bit = (uint64_t)1 << 62;
    while (bit > v) bit >>= 2;
    while (bit) {
        if (v >= r + bit) { v -= r + bit; r = (r >> 1) + bit; } else r >>= 1;
        bit >>= 2;
    }
    return (uint32_t)r;
}

/* sin(2*pi*i/256) x 32767 for a quarter wave, i = 0..64 */
static int32_t isin(uint32_t i)
{
    static const int16_t q[65] = {
        0, 804, 1608, 2410, 3212, 4011, 4808, 5602, 6393, 7179, 7962, 8739, 9512, 10278, 11039, 11793,
        12539, 13279, 14010, 14732, 15446, 16151, 16846, 17530, 18204, 18868, 19519, 20159, 20787, 21403, 22005, 22594,
        23170, 23731, 24279, 24811, 25329, 25832, 26319, 26790, 27245, 27683, 28105, 28510, 28898, 29268, 29621, 29956,
        30273, 30571, 30852, 31113, 31356, 31580, 31785, 31971, 32137, 32285, 32412, 32521, 32609, 32678, 32728, 32757, 32767};
    i &= 255u;
    if (i < 64u) return q[i];
    if (i < 128u) return q[128u - i];
    if (i < 192u) return -q[i - 128u];
    return -q[256u - i];
}

static inline void span(uint8_t *line, int32_t a, int32_t b, int32_t lim, uint8_t v)
{
    if (a < 0) a = 0;
    if (b > lim) b = lim;
    if (b > a) memset(line + a, v, (size_t)(b - a));
}

static void draw_picture(const cvbs_synth_t *s, uint8_t *px, int32_t w, int32_t y)
{
    const uint8_t lv_bg = (uint8_t)(s->blank + (s->white - s->blank) * 45 / 100);
    const uint8_t lv_w = (uint8_t)(s->blank + (s->white - s->blank) * 95 / 100);
    const uint8_t black = s->blank, white = s->white;
    memset(px, lv_bg, (size_t)w);
    /* grid rows / columns (12 x 9) */
    const int32_t gy = (int32_t)(((uint32_t)y * 9u + 32768u) & 0xffffu) - 32768;
    if (gy < 3277 && gy > -3277) memset(px, lv_w, (size_t)w);
    else {
        const int32_t hw = w / 200;
        for (int32_t k = 0; k <= 12; ++k) { const int32_t c = k * w / 12; span(px, c - hw, c + hw + 1, w, lv_w); }
    }
    /* circle, radius 0.4 of the picture height, x scaled for 4:3 */
    const int64_t dy = y - 32768;
    const int64_t r1 = 25428, r2 = 27001;    /* 0.388, 0.412 in Q16 */
    if (dy * dy < r2 * r2) {
        const uint32_t dxo = isqrt64((uint64_t)(r2 * r2 - dy * dy));
        const uint32_t dxi = dy * dy < r1 * r1 ? isqrt64((uint64_t)(r1 * r1 - dy * dy)) : 0u;
        /* dx (Q16 of the height) -> samples: w * 3/4 per unit */
        const int32_t xo = (int32_t)((int64_t)dxo * w * 3 / (4 << 16)), xi = (int32_t)((int64_t)dxi * w * 3 / (4 << 16));
        span(px, w / 2 - xo, w / 2 - xi + 1, w, black);
        span(px, w / 2 + xi, w / 2 + xo + 1, w, black);
    }
    /* grey steps in the centre band */
    if (y > 28836 && y < 36700) {
        for (int32_t k = 0; k < 6; ++k)
            span(px, w / 4 + k * w / 12, w / 4 + (k + 1) * w / 12, w, (uint8_t)(black + (white - black) * k / 5));
    }
    /* moving bar: x = 0.1 + 0.8 * frac(t / 2), t = field / 50 */
    const uint32_t field = s->frame * 2u + (s->line >= (s->ntsc ? 263u : 313u));
    const uint32_t per = s->ntsc ? 120u : 100u;    /* fields per 2 s */
    const int32_t bx = w / 10 + (int32_t)((int64_t)(field % per) * w * 8 / 10 / per);
    span(px, bx - w / 50, bx + w / 50 + 1, w, white);
    /* moving dot: (0.5 + 0.3 cos 2t, 0.5 + 0.3 sin 2t), radius 0.06 */
    /* 2 rad/s: 256/(2 pi) * 2 / field_rate units of a 256-step turn per field */
    const uint32_t ang = field * (s->ntsc ? 136u : 163u) / 100u;
    const int32_t cy = 32768 + (int32_t)((int64_t)19661 * isin(ang) / 32767);
    const int32_t cxn = 32768 + (int32_t)((int64_t)19661 * isin(ang + 64u) / 32767);   /* x in Q16 of the width */
    const int64_t ddy = y - cy, rr = 3932;   /* 0.06 */
    if (ddy * ddy < rr * rr) {
        const int32_t dx = (int32_t)isqrt64((uint64_t)(rr * rr - ddy * ddy));
        const int32_t xs = (int32_t)((int64_t)dx * w * 3 / (4 << 16));
        const int32_t cx = (int32_t)((int64_t)cxn * w >> 16);
        span(px, cx - xs, cx + xs + 1, w, black);
    }
}

void cvbs_synth_init(cvbs_synth_t *s, bool ntsc)
{
    memset(s, 0, sizeof(*s));
    s->ntsc = ntsc;
    s->tip = 14; s->blank = 25; s->white = 51;
    s->rng = 0x12345678u;
}

uint64_t cvbs_synth_fill(cvbs_synth_t *s, uint8_t *ring, uint32_t ring_samples, uint8_t stride, uint64_t until)
{
    static uint8_t line[1288];
    const synth_std_t *t = s->ntsc ? &k_ntsc : &k_pal;
    const uint32_t mask = ring_samples - 1u;
    while (s->produced < until) {
        const uint32_t len = (s->phase_q8 + t->period_q8) >> 8;
        const uint32_t half = len / 2u;
        uint8_t pa, pb, v;
        (s->ntsc ? ntsc_line : pal_line)(s->line + 1u, &pa, &pb, &v);
        memset(line, s->blank, len);
        const int32_t y = picture_y(s->ntsc, s->line + 1u);
        if (v && y >= 0) {
            draw_picture(s, line + t->a0, t->aw, y);
            if (v == 2) memset(line + t->a0, s->blank, half - t->a0);
            if (v == 3) memset(line + half - 30u, s->blank, t->a0 + t->aw - (half - 30u));
        }
        for (unsigned h = 0; h < 2u; ++h) {
            const uint8_t p = h ? pb : pa;
            const uint32_t w = p == P_H && !h ? t->hsync : p == P_EQ ? t->eq : p == P_BROAD ? t->broad : 0u;
            if (w) memset(line + h * half, s->tip, w);
        }
        if (s->noise) {
            const uint32_t span2 = 2u * s->noise + 1u;
            for (uint32_t i = 0; i < len; ++i) {
                uint32_t x = s->rng;
                x ^= x << 13; x ^= x >> 17; x ^= x << 5;
                s->rng = x;
                int32_t c = (int32_t)line[i] + (int32_t)(x % span2) - (int32_t)s->noise;
                line[i] = (uint8_t)(c < 0 ? 0 : c > 63 ? 63 : c);
            }
        }
        for (uint32_t i = 0; i < len; ++i) {
            const uint32_t at = (uint32_t)((s->produced + i) & mask) * stride;
            ring[at] = line[i];
            if (stride == 2u) ring[at + 1u] = line[i];
        }
        s->produced += len;
        s->phase_q8 = (s->phase_q8 + t->period_q8) & 255u;
        if (++s->line == t->lines) { s->line = 0; ++s->frame; }
    }
    return s->produced;
}
