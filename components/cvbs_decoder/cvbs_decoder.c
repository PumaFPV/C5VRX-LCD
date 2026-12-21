/* C5VRX-LCD port: portable software composite decoder (see cvbs_decoder.h).
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors
 * (https://github.com/Twotoz/C5VRX). New work for the port.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * Structure
 * ---------
 * UNLOCKED: estimate sync-tip/blanking levels from a histogram, scan every
 *   other sample for low runs of H-sync width, and accept three H edges one
 *   line apart. This is the only stage that touches (half of) all samples.
 * LOCKING / LOCKED: a line flywheel. For each predicted line start P, search
 *   the falling sync edge only within +/-W samples (step-correlation score,
 *   sub-sample refinement), then correct phase and period (PI loop). A line
 *   without a valid edge coasts on the predicted period. Every line start in
 *   the vertical interval is also a falling edge on the H grid (equalising
 *   and broad pulses start there too), so the loop keeps running through it.
 * Vertical: two probes per line, a quarter line into each half, detect broad
 *   pulses; the first broad half-line sets the field start and the parity.
 *   A missing V-sync coasts on the expected field length.
 * Output: active lines map onto the configured rows; active samples are
 *   resampled (nearest / linear / box) with a back-porch black clamp and a
 *   gain from the sync depth (white = blank + 7/3 x sync depth). */
#include "cvbs_decoder.h"
#include <string.h>
#ifdef CVBS_DEBUG
#include <stdio.h>
#endif

/* ---- timing, in samples at 20 MS/s ---- */
typedef struct {
    uint32_t period_q8;      /* nominal line period */
    uint16_t lines_f[2];     /* lines from this field's V reference to the next field's */
    uint16_t first_k[2];     /* first active line, counted from the V reference line (k = 0) */
    uint16_t active_lines;   /* active lines per field */
    uint16_t active_start;   /* first active sample after the sync edge */
    uint16_t active_width;   /* nominal active samples */
} std_timing_t;

static const std_timing_t k_pal  = {1280u << 8, {312u, 313u}, {22u, 23u}, 288u, 210u, 1040u};
static const std_timing_t k_ntsc = {(1271u << 8) + 28u, {262u, 263u}, {18u, 19u}, 240u, 188u, 1053u};

#define HSYNC_MIN 66u            /* acquisition: H pulse 4.7 us = 94 samples */
#define HSYNC_MAX 124u
#define STEP_H 6                 /* half-width of the step-correlation kernel */
#define W_LOCKING 48
#define W_LOCKED 16
#define TIP_OFF 20u              /* sync-tip probe: 1.0 .. 3.8 us */
#define TIP_STEP 8u
#define TIP_N 8u
#define PORCH_OFF 160u           /* back porch 8.0 .. 8.8 us, after PAL/NTSC burst */
#define PORCH_N 16u
#define BROAD_OFF 300u           /* broad-pulse probe 15 us into a half line */
#define BROAD_N 12u              /* 2/3 majority of 12 samples, 4 apart */
#define BROAD_STEP 4u
#define LAP_MARGIN 1024u
#define ACQ_EDGES 12u         /* keep this far from the producer's write point */
/* Re-phase search after two missed syncs: the source jumped (board, LCD port:
 * the demod stream steps by ~140 samples every few lines). A TV's line PLL
 * follows such a step within a line; a 16-sample window never finds it. */
#define W_HOP 192
#define ACQ_FRESH 4096u   /* acquisition restarts this far behind the head when it lags */
#define MAX_SEARCH (2 * W_HOP + 2 * STEP_H + 4)

struct cvbs_decoder {
    cvbs_config_t cfg;
    const std_timing_t *t;
    cvbs_standard_t std;
    cvbs_row_cb row_cb; cvbs_field_cb field_cb; void *ctx;

    const uint8_t *ring; uint32_t mask; uint8_t stride;

    cvbs_lock_t lock;
    /* acquisition */
    uint64_t scan;               /* next sample to scan */
    bool have_levels;
    uint32_t acq_lines;          /* scan progress since the last histogram, in samples */
    uint64_t run_start; uint32_t run_len; bool in_run;
    uint64_t edges[ACQ_EDGES]; unsigned n_edges;
    uint32_t run_gap; uint16_t acq_prev;

    /* flywheel */
    uint64_t p_q8;               /* predicted start (sync edge) of the line being processed */
    int64_t period_q8;
    int w;                       /* search half-width */
    unsigned good, consec_miss, outliers;
    bool coast_field;            /* this field is not drawn: coast on the flywheel */
    uint32_t since_field;        /* lines processed since the last field start */
    cvbs_event_t ev[CVBS_EV_N];
    uint32_t ev_n;
    uint32_t frame_n;            /* wanted fields seen (frame_div) */
    int32_t hop_e;               /* wide-search candidate (q8, rel. to the flywheel), awaiting a 2nd line */
    bool hop_valid;

    /* levels, Q8 input codes */
    int32_t tip_q8, blank_q8;

    /* vertical */
    bool vlocked; unsigned vcoast, voff_streak; int32_t voff_last;
    uint8_t parity;
    int32_t k;                   /* line index in the field, from the V reference (-1: unknown) */
    uint8_t prev_b1, prev_b2, pp_b2;
    uint32_t last_field_len;
    uint16_t next_row;

    /* per-field accumulators */
    cvbs_field_info_t fi;
    uint32_t jit_sum; uint32_t jit_n;

    cvbs_stats_t st;
    uint64_t hole_at[CVBS_MAX_HOLES]; uint32_t hole_len[CVBS_MAX_HOLES];
    unsigned hole_r, hole_n;     /* queue */
    uint8_t row[CVBS_MAX_WIDTH];
    uint8_t lut2[512];
    int16_t chroma[2 * ((CVBS_MAX_WIDTH + CVBS_CHROMA_CELL - 1) / CVBS_CHROMA_CELL)];
    bool chroma_ok;
    uint16_t chroma_row;
    /* burst vector smoothed over the chroma rows of a field (chroma_row) */
    int32_t bf_i, bf_q;
    uint16_t bf_row;
    bool bf_ok;
    /* chroma_smooth: the previous chroma row's cells, filtered, before coring */
    int16_t cpv[2 * ((CVBS_MAX_WIDTH + CVBS_CHROMA_CELL - 1) / CVBS_CHROMA_CELL)];
    uint16_t cpv_row;
    bool cpv_ok;
    uint8_t kq_colour;
    int32_t kq_gain, kq;
    uint64_t head_now;           /* gray for the sum of two samples (fast emit path) */
    int32_t lut_blank, lut_gain; /* what lut2 was built for */
    uint32_t step_q16, crop_q16;
    uint16_t box_n;
};

size_t cvbs_decoder_size(void) { return sizeof(struct cvbs_decoder); }

static inline uint8_t rd(const cvbs_decoder_t *d, uint64_t n)
{
    return d->ring[(uint32_t)(n & d->mask) * d->stride];
}

static void set_standard(cvbs_decoder_t *d, cvbs_standard_t s)
{
    d->std = s;
    d->t = s == CVBS_STD_NTSC ? &k_ntsc : &k_pal;
    const uint32_t crop = (uint32_t)d->t->active_width * d->cfg.hcrop_permille / 1000u;
    const uint32_t width = d->t->active_width - crop;
    d->crop_q16 = (crop / 2u) << 16;
    d->step_q16 = (uint32_t)(((uint64_t)width << 16) / d->cfg.width);
    d->box_n = (uint16_t)(d->step_q16 >> 16);
    if (d->box_n < 1u) d->box_n = 1u;
}

void cvbs_reconfigure(cvbs_decoder_t *d, const cvbs_config_t *cfg)
{
    d->cfg = *cfg;
    if (d->cfg.width > CVBS_MAX_WIDTH) d->cfg.width = CVBS_MAX_WIDTH;
    if (d->cfg.width == 0u) d->cfg.width = 1u;
    if (d->cfg.height == 0u) d->cfg.height = 1u;
    if (d->cfg.hcrop_permille > 500u) d->cfg.hcrop_permille = 500u;
    set_standard(d, cfg->standard == CVBS_STD_NTSC ? CVBS_STD_NTSC :
                    cfg->standard == CVBS_STD_PAL ? CVBS_STD_PAL : d->std ? d->std : CVBS_STD_PAL);
}

static void begin_field(cvbs_decoder_t *d)
{
    const uint32_t n = d->fi.field;
    memset(&d->fi, 0, sizeof(d->fi));
    d->fi.field = n;
    d->jit_sum = d->jit_n = 0;
    d->next_row = 0;
}

static void end_field(cvbs_decoder_t *d)
{
    d->fi.parity = d->parity;
    d->fi.standard = (uint8_t)d->std;
    d->fi.lock = (uint8_t)d->lock;
    d->fi.vlocked = d->vlocked;
    d->fi.tip = (uint8_t)((d->tip_q8 + 128) >> 8);
    d->fi.blank = (uint8_t)((d->blank_q8 + 128) >> 8);
    d->fi.jitter_q8 = (int16_t)(d->jit_n ? d->jit_sum / d->jit_n : 0);
    d->fi.period_q16 = (uint32_t)(d->period_q8 << 8);
    ++d->st.fields;
    if (d->field_cb) d->field_cb(d->ctx, &d->fi);
    ++d->fi.field;
    begin_field(d);
}

void cvbs_reset_lock(cvbs_decoder_t *d)
{
    d->lock = CVBS_UNLOCKED;
    d->have_levels = false;
    d->acq_lines = 0;
    d->in_run = false;
    d->n_edges = 0;
    d->vlocked = false;
    d->vcoast = 0;
    d->k = -1;
    d->prev_b1 = d->prev_b2 = d->pp_b2 = 0;
    d->good = d->consec_miss = d->outliers = 0;
    d->hop_valid = false;
    d->period_q8 = d->t->period_q8;
}

static void cs_init(void);
cvbs_decoder_t *cvbs_init(void *mem, const cvbs_config_t *cfg)
{
    if (!mem || !cfg) return NULL;
    cs_init();
    cvbs_decoder_t *d = mem;
    memset(d, 0, sizeof(*d));
    d->std = CVBS_STD_PAL;
    cvbs_reconfigure(d, cfg);
    cvbs_reset_lock(d);
    begin_field(d);
    return d;
}

void cvbs_set_callbacks(cvbs_decoder_t *d, cvbs_row_cb row, cvbs_field_cb field, void *ctx)
{
    d->row_cb = row; d->field_cb = field; d->ctx = ctx;
}

void cvbs_attach(cvbs_decoder_t *d, const uint8_t *ring, uint32_t ring_samples, uint8_t stride, uint64_t start)
{
    d->ring = ring;
    d->mask = ring_samples - 1u;
    d->stride = stride ? stride : 1u;
    d->scan = start;
    d->p_q8 = start << 8;
    cvbs_reset_lock(d);
}

const cvbs_stats_t *cvbs_stats(const cvbs_decoder_t *d) { return &d->st; }

uint16_t cvbs_row_chroma_row(const cvbs_decoder_t *d) { return d->chroma_row; }

const int16_t *cvbs_row_chroma(const cvbs_decoder_t *d, unsigned *cells)
{
    if (cells) *cells = (d->cfg.width + CVBS_CHROMA_CELL - 1u) / CVBS_CHROMA_CELL;
    return d->chroma_ok ? d->chroma : NULL;
}

/* ---- NTSC chroma (research/colour/ntsc_colour.py on board capture
 * colour1: burst ~3.9 codes peak against ~0.3 noise) ----
 * Cost matters (board run 56: the first version took the video task from
 * ~35 % to ~55 % and the decoder fell a ring behind every drawn field):
 *  - samples are differenced 3 apart (d = s[k] - s[k+3]): 3 samples are
 *    ~193 deg of subcarrier, so chroma doubles and DC/luma ramps cancel
 *    without a per-window mean;
 *  - the burst rotation is quantised to the 64-step table and folded into
 *    the table index, so a cell is 2 multiply-adds a sample and no rotation;
 *  - one U/V pair per CVBS_CHROMA_CELL pixels, from a CELL_N window;
 *  - computed on even rows only, reused on the odd row after it. */
#define FSC_STEP 768700563u          /* 2^32 * 3.579545 MHz / 20 MHz */
static const int8_t k_cos[64] = {    /* cos(2 pi i / 64) * 127 */
    127, 126, 125, 122, 117, 112, 106, 98, 90, 81, 71, 60, 49, 37, 25, 12,
    0, -12, -25, -37, -49, -60, -71, -81, -90, -98, -106, -112, -117, -122, -125, -126,
    -127, -126, -125, -122, -117, -112, -106, -98, -90, -81, -71, -60, -49, -37, -25, -12,
    0, 12, 25, 37, 49, 60, 71, 81, 90, 98, 106, 112, 117, 122, 125, 126};
/* cos and -sin of the same index in one word: low half cos, high half -sin
 * (one load a sample instead of two; the loads stall behind the DMA) */
typedef struct { int16_t c, ns; } cs_t;
static cs_t k_cs[64];
static void cs_init(void)
{
    if (k_cs[0].c) return;
    for (unsigned i = 0; i < 64u; ++i) {
        k_cs[i].c = k_cos[i];
        k_cs[i].ns = (int16_t)-k_cos[(i + 48u) & 63u];
    }
}
#ifndef CVBS_CHROMA_CORE
#define CVBS_CHROMA_CORE 10           /* coring threshold, |U| + |V| (U, V in +-255) */
#endif
#define BURST_A 112u                  /* 5.6 us after the sync edge */
#define BURST_N 32u                   /* 1.6 us, ~5.7 cycles */
#define CELL_N 6u                     /* ~1.1 cycles per chroma cell */
#define DIFF 3u

/* p: the line's samples (stride 1, no wrap, CELL_N + DIFF past the last
 * cell), b32: absolute index of p[0]. */
static void chroma_row(cvbs_decoder_t *d, const uint8_t *p, uint32_t b32, uint32_t x, uint32_t step,
                       int32_t gain_q16, uint16_t row)
{
    const unsigned every = d->cfg.chroma_every > 1u ? d->cfg.chroma_every : 1u;
    if (d->chroma_ok && row > d->chroma_row && row - d->chroma_row < every) return;   /* reuse */
    d->chroma_ok = false;
    d->chroma_row = row;
    /* burst: correlate the difference signal with e^{-j phase} */
    int32_t bi = 0, bq = 0;
    uint32_t ph = (b32 + BURST_A) * FSC_STEP;
    for (unsigned k = 0; k < BURST_N; ++k, ph += FSC_STEP) {
        const int32_t s = (int32_t)p[BURST_A + k] - (int32_t)p[BURST_A + k + DIFF];
        const cs_t t = k_cs[ph >> 26];
        bi += s * t.c;
        bq += s * t.ns;
    }
    /* Smooth the burst over the field's chroma rows (f = (meas + f) / 2):
     * one line's burst is ~5.7 cycles, its phase noise is hue noise on the
     * whole row, and a burst under the threshold greys out the row. The
     * reference phase runs on the absolute sample index, so the burst only
     * turns by the source's ppm against the radio clock (run 78: -39 ppm,
     * ~6 deg per 2 lines): the filter lags it by about one step. A new
     * field (row back to the top) or a gap of > 8 rows starts over. */
    if (d->bf_ok && row > d->bf_row && row - d->bf_row <= 8u) {
        bi = (bi + d->bf_i) / 2;
        bq = (bq + d->bf_q) / 2;
    }
    d->bf_i = bi; d->bf_q = bq; d->bf_row = row; d->bf_ok = true;
    /* burst amplitude ~ |b| / (N * 127 / 2) / 2 codes (difference doubles
     * it); need >= ~1 code: |b| >= N * 127 / 2 * 2 / ... keep it simple */
    const int32_t ai = bi < 0 ? -bi : bi, aq = bq < 0 ? -bq : bq;
    const int32_t mag = (ai > aq ? ai : aq) + ((ai > aq ? aq : ai) * 3 >> 3);
    if (mag < (int32_t)(BURST_N * 127u)) return;
    /* rotation index r: the burst lands on 180 deg when the table index is
     * shifted by r, i.e. maximise -(bi cos r + bq sin r)... find the r with
     * the largest projection of the burst onto e^{j(r*2pi/64)}, then
     * rotate by (32 - r) */
    /* coarse (every 8th step) then fine (+-4): the projection is a cosine
     * of the angle error, one maximum */
    int best = 0; int32_t bestp = INT32_MIN;
    const int32_t bi4 = bi >> 4, bq4 = bq >> 4;
    for (unsigned r = 0; r < 64u; r += 8u) {
        const int32_t pr = bi4 * k_cos[r] + bq4 * k_cos[(r + 48u) & 63u];
        if (pr > bestp) { bestp = pr; best = (int)r; }
    }
    const int coarse = best;
    for (int dr = -4; dr <= 4; ++dr) {
        if (!dr) continue;
        const unsigned r = (unsigned)(coarse + dr) & 63u;
        const int32_t pr = bi4 * k_cos[r] + bq4 * k_cos[(r + 48u) & 63u];
        if (pr > bestp) { bestp = pr; best = (int)r; }
    }
    /* C = sum d e^{-j phi}; chroma = C * e^{j(pi - argB)}: index phi - (pi - argB) */
    const unsigned rot = (unsigned)(32 - best) & 63u;
    /* scale: d is ~2x chroma (|1 - e^{-j 193 deg}| ~ 1.99), the correlation
     * gives N * 127 / 2 per code of amplitude, the demod passes 3.58 MHz at
     * ~0.77, a code is gain_q16 / 256 gray: k = gain/256 * sat/16 * 2 /
     * (N * 127 * 1.99 * 0.77), Q16 */
    /* (a 64-bit division: only when the gain moved by > 1/32 or the
     * saturation changed) */
    if (d->kq_colour != d->cfg.colour || gain_q16 - d->kq_gain > (d->kq_gain >> 5) ||
        d->kq_gain - gain_q16 > (d->kq_gain >> 5)) {
        d->kq_colour = d->cfg.colour;
        d->kq_gain = gain_q16;
        d->kq = (int32_t)(((int64_t)gain_q16 * d->cfg.colour * 2 * 1000 * 1000 << 16) /
                          ((int64_t)256 * 16 * CELL_N * 127 * 1990 * 770));
    }
    const int32_t k_q16 = d->kq;
    const unsigned cells = (d->cfg.width + CVBS_CHROMA_CELL - 1u) / CVBS_CHROMA_CELL;
    int16_t *out = d->chroma;
    /* Line comb (chroma_smooth bit 2; grab of run 84: purple / yellow-green
     * fringes on sharp luma edges, the camera OSD text: luma near 3.58 MHz
     * read as colour). NTSC's subcarrier turns 227.5 cycles a line, so the
     * same spot one line earlier has the colour inverted and (mostly) the
     * same luma: d_n - d_n-1 doubles the chroma and cancels luma detail that
     * is steady from line to line, and halves the noise power per unit of
     * colour. One line = the tracked period, rounded (at 1271.1 samples the
     * rounding turns the hue < 4 deg). Not across the ring's end. */
    const uint32_t lp = (uint32_t)((d->period_q8 + 128) >> 8);
    const bool comb = (d->cfg.chroma_smooth & 4u) && (b32 & d->mask) >= lp + 8u;
    const uint8_t *pl = comb ? p - lp : p;
    for (unsigned j = 0; comb && j < cells; ++j) {
        const uint32_t xc = x + (CVBS_CHROMA_CELL * j + CVBS_CHROMA_CELL / 2u) * step;   /* cell centre */
        const uint32_t o = (xc >> 16) - CELL_N / 2u;
        const uint8_t *q = p + o, *ql = pl + o;
        int32_t ci = 0, cq = 0;
        uint32_t cph = (b32 + o) * FSC_STEP;
        for (unsigned k = 0; k < CELL_N; ++k, cph += FSC_STEP) {
            const int32_t s = ((int32_t)q[k] - (int32_t)q[k + DIFF]) - ((int32_t)ql[k] - (int32_t)ql[k + DIFF]);
            const cs_t t = k_cs[((cph >> 26) - rot) & 63u];
            ci += s * t.c;
            cq += s * t.ns;
        }
        int32_t U = (ci * k_q16) >> 17, V = (cq * k_q16) >> 17;   /* the comb doubled the chroma */
        U = U > 255 ? 255 : U < -255 ? -255 : U;
        V = V > 255 ? 255 : V < -255 ? -255 : V;
        out[2 * j] = (int16_t)U;
        out[2 * j + 1] = (int16_t)V;
    }
    for (unsigned j = 0; !comb && j < cells; ++j) {
        const uint32_t xc = x + (CVBS_CHROMA_CELL * j + CVBS_CHROMA_CELL / 2u) * step;   /* cell centre */
        const uint32_t o = (xc >> 16) - CELL_N / 2u;
        const uint8_t *q = p + o;
        int32_t ci = 0, cq = 0;
        uint32_t cph = (b32 + o) * FSC_STEP;
        for (unsigned k = 0; k < CELL_N; ++k, cph += FSC_STEP) {
            const int32_t s = (int32_t)q[k] - (int32_t)q[k + DIFF];
            const cs_t t = k_cs[((cph >> 26) - rot) & 63u];
            ci += s * t.c;
            cq += s * t.ns;
        }
        int32_t U = (ci * k_q16) >> 16, V = (cq * k_q16) >> 16;
        U = U > 255 ? 255 : U < -255 ? -255 : U;
        V = V > 255 ? 255 : V < -255 ? -255 : V;
        out[2 * j] = (int16_t)U;
        out[2 * j + 1] = (int16_t)V;
    }
    d->chroma_ok = true;
    /* Colour noise (run 82: purple / yellow-green speckle; a cell is 6
     * samples, ~1.1 subcarrier cycles). Vertical: average with the previous
     * chroma row of this field (rows 2 apart; a new field or a gap of > 8
     * rows starts over), 1/3 of the noise power for some vertical colour
     * smear. Coring: weak colour, mostly noise on grey, goes to grey. */
    const uint8_t sm = d->cfg.chroma_smooth;
    if (sm & 1u) {
        const bool prev = d->cpv_ok && row > d->cpv_row && row - d->cpv_row <= 8u;
        for (unsigned j = 0; j < 2u * cells; ++j) {
            const int32_t f = prev ? ((int32_t)out[j] + d->cpv[j]) >> 1 : out[j];
            d->cpv[j] = (int16_t)f;
            out[j] = (int16_t)f;
        }
        d->cpv_ok = true;
        d->cpv_row = row;
    }
    if (sm & 2u) {
        for (unsigned j = 0; j < cells; ++j) {
            const int32_t u = out[2 * j], v = out[2 * j + 1];
            const int32_t m = (u < 0 ? -u : u) + (v < 0 ? -v : v);
            if (m >= 2 * CVBS_CHROMA_CORE) continue;
            const int32_t g = m <= CVBS_CHROMA_CORE ? 0 : (m - CVBS_CHROMA_CORE) * (256 / CVBS_CHROMA_CORE);
            out[2 * j] = (int16_t)((u * g) >> 8);
            out[2 * j + 1] = (int16_t)((v * g) >> 8);
        }
    }
}

static void ev_add(cvbs_decoder_t *d, uint8_t kind, int32_t val)
{
    cvbs_event_t *e = &d->ev[d->ev_n++ % CVBS_EV_N];
    e->kind = kind; e->parity = d->parity; e->coast = d->coast_field;
    e->k = (int16_t)d->k; e->val = (int16_t)val; e->line = d->st.lines;
}

unsigned cvbs_events(const cvbs_decoder_t *d, cvbs_event_t *out, unsigned max)
{
    const uint32_t n = d->ev_n < CVBS_EV_N ? d->ev_n : CVBS_EV_N;
    unsigned c = 0;
    for (uint32_t i = d->ev_n - n; i < d->ev_n && c < max; ++i) out[c++] = d->ev[i % CVBS_EV_N];
    return c;
}
cvbs_lock_t cvbs_lock_state(const cvbs_decoder_t *d) { return d->lock; }
cvbs_standard_t cvbs_standard(const cvbs_decoder_t *d) { return d->std; }
uint8_t cvbs_parity(const cvbs_decoder_t *d) { return d->parity; }
uint64_t cvbs_consumed(const cvbs_decoder_t *d)
{
    if (d->lock == CVBS_UNLOCKED) return d->scan;
    const uint64_t p = d->p_q8 >> 8;
    return p > (uint64_t)MAX_SEARCH ? p - MAX_SEARCH : 0u;
}

/* ---------------- acquisition ---------------- */

/* Levels from a histogram of 2 lines (every other sample): tip = 2nd
 * percentile, middle = median. Returns false when no sync level stands out. */
static bool measure_levels(cvbs_decoder_t *d, uint64_t from)
{
    uint16_t hist[256];
    memset(hist, 0, sizeof(hist));
    const unsigned n = 1280u;
    for (unsigned i = 0; i < n; ++i) ++hist[rd(d, from + 2u * i)];
    d->st.reads += n;
    unsigned acc = 0, p2 = 0, p50 = 0;
    bool have2 = false;
    for (unsigned v = 0; v < 256u; ++v) {
        acc += hist[v];
        if (!have2 && acc * 50u >= n) { p2 = v; have2 = true; }
        if (acc * 2u >= n) { p50 = v; break; }
    }
    if (p50 < p2 + 4u) return false;
    d->tip_q8 = (int32_t)(p2 << 8);
    /* Blanking: the porches (~15% of every line) make the first strong peak
     * above the tip (on a dark picture black sits there too): the lowest
     * local maximum from tip + 3 holding >= 1/16 of the samples, 3-bin
     * smoothed; else the strongest level up to the median. (Was: between tip and
     * median, which on a bright picture put the slicer above blanking and
     * kept the porches in the "sync" runs: no lock until the vertical
     * interval, never on the board's camera.) */
    unsigned best_v = 0, best_n = 0;
    for (unsigned v = p2 + 3u; v <= p50 && v < 254u; ++v) {
        const unsigned n3 = hist[v - 1u] + hist[v] + hist[v + 1u];
        const unsigned up = hist[v] + hist[v + 1u] + hist[v + 2u];
        if (n3 * 16u >= n && n3 >= up) { best_v = v; break; }
        if (n3 > best_n) { best_n = n3; best_v = v; }
    }
    if (!best_v) return false;
    d->blank_q8 = (int32_t)(best_v << 8);
    return true;
}

static void start_lock(cvbs_decoder_t *d, uint64_t last_edge, int64_t period_q8)
{
    if (d->cfg.standard == CVBS_STD_AUTO)
        set_standard(d, period_q8 < (int64_t)((1275u << 8) + 128u) ? CVBS_STD_NTSC : CVBS_STD_PAL);
    d->period_q8 = period_q8;
    d->p_q8 = (last_edge << 8) + (uint64_t)period_q8;
    d->lock = CVBS_LOCKING;
    d->w = W_LOCKING;
    d->good = d->consec_miss = d->outliers = 0;
    d->hop_valid = false;
    d->k = -1;
    d->vlocked = false;
    d->prev_b1 = d->prev_b2 = 0;
}

/* Accept edge e if the history holds edges one and two lines before it with
 * matching gaps (spurious noise runs in between are ignored). */
static bool chain_edge(cvbs_decoder_t *d, uint64_t e, int64_t *period_q8)
{
    for (unsigned i = 0; i < d->n_edges; ++i) {
        const uint64_t g1 = e - d->edges[i];
        if (g1 < 1255u || g1 > 1295u) continue;
        for (unsigned j = 0; j < d->n_edges; ++j) {
            const uint64_t g2 = d->edges[i] - d->edges[j];
            if (d->edges[j] >= d->edges[i] || g2 < 1255u || g2 > 1295u) continue;
            const int64_t diff = (int64_t)g1 - (int64_t)g2;
            if (diff <= 8 && diff >= -8) { *period_q8 = (int64_t)(g1 + g2) << 7; return true; }
        }
    }
    if (d->n_edges == ACQ_EDGES) {
        memmove(d->edges, d->edges + 1, (ACQ_EDGES - 1u) * sizeof(d->edges[0]));
        --d->n_edges;
    }
    d->edges[d->n_edges++] = e;
    return false;
}

/* Scan [d->scan, head) in sample pairs. The slicer sees the average of the
 * last two pairs (four samples) and a low run tolerates a two-pair gap, so
 * noise does not split the sync pulses. */
static void acquire_impl(cvbs_decoder_t *d, uint64_t head)
{
    if (!d->have_levels) {
        if (head < d->scan + 2600u) return;
        d->have_levels = measure_levels(d, d->scan);
        d->acq_lines = 0;
        d->in_run = false;
        d->n_edges = 0;
        d->acq_prev = 0xffffu;
        if (!d->have_levels) { d->scan += 2560u; d->st.samples += 2560u; return; }
    }
    const int32_t th4 = (d->tip_q8 + d->blank_q8) >> 7;   /* threshold x 4 */
    uint64_t s = d->scan;
    while (s + 2u <= head) {
        const unsigned pair = (unsigned)rd(d, s) + rd(d, s + 1u);
        d->st.reads += 2u;
        const unsigned prev = d->acq_prev == 0xffffu ? pair : d->acq_prev;
        d->acq_prev = (uint16_t)pair;
        const bool low = (int32_t)(pair + prev) < th4;
        if (low) {
            if (!d->in_run) { d->in_run = true; d->run_start = s - 1u; d->run_len = 0; }
            d->run_len = (uint32_t)(s + 1u - d->run_start);
            d->run_gap = 0;
        } else if (d->in_run && ++d->run_gap > 2u) {
            d->in_run = false;
            if (d->run_len >= HSYNC_MIN && d->run_len <= HSYNC_MAX) {
                int64_t period_q8;
                if (chain_edge(d, d->run_start, &period_q8)) {
                    d->st.samples += s + 2u - d->scan;
                    d->scan = s + 2u;
                    start_lock(d, d->run_start, period_q8);
                    return;
                }
            }
        }
        s += 2u;
        /* Re-measure the levels every ~20 lines without a lock. */
        if (++d->acq_lines >= 20u * 640u) {
            d->st.samples += s - d->scan;
            d->scan = s;
            d->have_levels = false;
            return;
        }
    }
    d->st.samples += s - d->scan;
    d->scan = s;
}
static void acquire(cvbs_decoder_t *d, uint64_t head)
{
    if (!d->cfg.cycles) { acquire_impl(d, head); return; }
    const uint32_t t0 = d->cfg.cycles();
    acquire_impl(d, head);
    d->st.cyc_acq += d->cfg.cycles() - t0;
}

/* ---------------- locked line processing ---------------- */

/* Find the falling sync edge in [c - w, c + w] (c = integer prediction).
 * Returns the edge position in Q8 relative to c, or INT32_MIN if none. */
static int32_t find_edge_impl(cvbs_decoder_t *d, uint64_t c, int w)
{
    uint8_t buf[MAX_SEARCH];
    const int n = 2 * w + 2 * STEP_H + 1;
    const uint64_t base = c - (uint64_t)(w + STEP_H);
    {
        /* 32-bit offsets (64-bit index math per sample was the cost) */
        const uint8_t *ring = d->ring;
        const uint32_t mask = d->mask, st = d->stride, b32 = (uint32_t)base;
        for (int i = 0; i < n; ++i) buf[i] = ring[((b32 + (uint32_t)i) & mask) * st];
    }
    d->st.reads += (uint64_t)n;
    /* S(t) = pre(t) - post(t), pre = sum(x[t-h..t-1]), post = sum(x[t..t+h-1]).
     * Only a step from above the slicer down to the sync level counts: the
     * end of bright video into the front porch is a larger step, but it
     * lands on blanking, not on the tip. */
    const int32_t th_h = ((d->tip_q8 + d->blank_q8) >> 1) * STEP_H >> 8;
    int32_t pre = 0, post = 0;
    for (int i = 0; i < STEP_H; ++i) { pre += buf[i]; post += buf[STEP_H + i]; }
    int32_t best = INT32_MIN, prev = 0, next = 0, last = INT32_MIN;
    int bt = -1;
    for (int t = STEP_H; t <= n - STEP_H; ++t) {
        if (t > STEP_H) {
            pre += buf[t - 1] - buf[t - 1 - STEP_H];
            post += buf[t - 1 + STEP_H] - buf[t - 1];
        }
        const int32_t sc = (post < th_h && pre > th_h) ? pre - post : INT32_MIN;
        if (t == bt + 1) next = sc == INT32_MIN ? (pre - post) : sc;
        if (sc != INT32_MIN && sc > best) {
            best = sc; bt = t;
            prev = last == INT32_MIN ? sc : last;
        }
        last = pre - post;
    }
    if (bt < 0) return INT32_MIN;
    if (bt == n - STEP_H) next = best;      /* peak at the window edge */
    /* A real edge steps by the whole sync depth over the kernel. */
    const int32_t depth = (d->blank_q8 - d->tip_q8) >> 8;
    if (depth < 3 || best * 2 < depth * STEP_H) return INT32_MIN;
    /* Sub-sample: parabola through S(bt-1), S(bt), S(bt+1). */
    int32_t frac_q8 = 0;
    const int32_t den = prev - 2 * best + next;
    if (den < 0) {
        frac_q8 = (int32_t)(((int64_t)(prev - next) * 128) / den);
        if (frac_q8 > 128) frac_q8 = 128;
        if (frac_q8 < -128) frac_q8 = -128;
        frac_q8 = -frac_q8;
    }
    /* Edge at buffer index bt (first low sample) minus half a sample. */
    return (int32_t)(((bt - STEP_H - w) << 8) + frac_q8 - 128);
}
static int32_t find_edge(cvbs_decoder_t *d, uint64_t c, int w)
{
    if (!d->cfg.cycles) return find_edge_impl(d, c, w);
    const uint32_t t0 = d->cfg.cycles();
    const int32_t r = find_edge_impl(d, c, w);
    d->st.cyc_edge += d->cfg.cycles() - t0;
    return r;
}

static int avg_n(cvbs_decoder_t *d, uint64_t at, unsigned n, unsigned step)
{
    unsigned sum = 0;
    for (unsigned i = 0; i < n; ++i) sum += rd(d, at + (uint64_t)i * step);
    d->st.reads += n;
    return (int)((sum << 8) / n);            /* Q8 */
}

/* True when most of BROAD_N samples sit below the slicer (clicks cannot flip it). */
static uint8_t broad_probe(cvbs_decoder_t *d, uint64_t at, int32_t th_q8)
{
    const int th = (th_q8 + 255) >> 8;
    unsigned low = 0;
    for (unsigned i = 0; i < BROAD_N; ++i) low += rd(d, at + (uint64_t)i * BROAD_STEP) < th;
    d->st.reads += BROAD_N;
    return low * 3u >= BROAD_N * 2u;
}

static void emit_row_impl(cvbs_decoder_t *d, uint64_t start_q8, uint16_t row)
{
    const uint64_t base = start_q8 >> 8;
    uint32_t x = (uint32_t)((start_q8 & 255u) << 8) + ((uint32_t)d->t->active_start << 16) + d->crop_q16;
    const uint32_t step = d->step_q16;
    const int32_t blank = d->blank_q8;
    int32_t span = (d->blank_q8 - d->tip_q8) * 7 / 3;      /* white - blank, Q8 */
    if (span < (4 << 8)) span = 4 << 8;
    const int32_t gain_q16 = (int32_t)((255 << 16) / span);     /* gray = (v - blank) * gain >> 16, v and span Q8 */
    const unsigned w = d->cfg.width;
    uint8_t *out = d->row;
    /* A hole inside this line: samples from it on are len further. */
    uint64_t hs = UINT64_MAX; uint32_t hl = 0;
    if (d->hole_n && d->hole_at[d->hole_r] > base && d->hole_at[d->hole_r] < base + 2048u) {
        hs = d->hole_at[d->hole_r];
        hl = d->hole_len[d->hole_r];
    }
    /* 32-bit sample offsets from the line base (board: the 64-bit index math
     * per read made emit_row ~20 cycles a sample, most of the decoder's CPU). */
    const uint8_t *ring = d->ring;
    const uint32_t mask = d->mask, st = d->stride, b32 = (uint32_t)base;
    const uint32_t hrel = hs == UINT64_MAX ? UINT32_MAX : (uint32_t)(hs - base);
#define RDO(o) ring[((b32 + (o) + ((o) >= hrel ? hl : 0u)) & mask) * st]
    /* Fast path (board: ~11k cycles a row was more than a line's worth with
     * the rest of the per-line work): no hole, no ring wrap, not NEAREST:
     * each pixel = gray LUT of the sum of two adjacent samples. */
    if (d->cfg.filter != CVBS_FILTER_NEAREST && hrel == UINT32_MAX &&
        (b32 & mask) + ((x + (w - 1u) * step) >> 16) + 4u <= mask) {
        /* Levels are filtered per line: rebuild only on a real change
         * (1/4 level of blank, 1/32 of the gain), not every row. */
        const int32_t db = blank - d->lut_blank, dg = gain_q16 - d->lut_gain;
        if (db > 64 || db < -64 || dg > (d->lut_gain >> 5) || dg < -(d->lut_gain >> 5) || !d->lut_gain) {
            d->lut_blank = blank;
            d->lut_gain = gain_q16;
            for (int sum = 0; sum < 512; ++sum) {
                const int32_t v = sum << 7;                  /* (a + b) / 2, Q8 */
                const int32_t g = ((v - blank) * gain_q16) >> 16;
                d->lut2[sum] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
            }
        }
        const uint8_t *lut = d->lut2;
        const uint8_t *p = ring + (b32 & mask) * st;
        if (st == 1u && d->cfg.filter == CVBS_FILTER_BOX) {
            /* BOX: the mean of 4 samples (a pixel spans ~3.7 at 284 px):
             * ~3 dB less white noise than 2 samples 2 apart, about the same
             * response up to ~4 MHz, a little less 3.58 MHz subcarrier. The
             * sum / 2 indexes the same two-sample LUT. */
            for (unsigned i = 0; i < w; ++i, x += step) {
                const uint8_t *q = p + (x >> 16);
                out[i] = lut[((unsigned)q[0] + q[1] + q[2] + q[3] + 1u) >> 1];
            }
        } else if (st == 2u) {
            for (unsigned i = 0; i < w; ++i, x += step) {
                const uint32_t o = (x >> 16) << 1;
                out[i] = lut[p[o] + p[o + 2u]];
            }
        } else {
            for (unsigned i = 0; i < w; ++i, x += step) {
                const uint32_t o = (x >> 16) * st;
                out[i] = lut[p[o] + p[o + st]];
            }
        }
        d->st.reads += 2u * w;
        if (d->cfg.colour && d->std == CVBS_STD_NTSC && st == 1u &&
            (b32 & mask) + ((x + (w + CVBS_CHROMA_CELL) * step) >> 16) + CELL_N + DIFF + BURST_A + BURST_N <= mask)
        {
            const uint32_t c0 = d->cfg.cycles ? d->cfg.cycles() : 0u;
            chroma_row(d, p, b32, (uint32_t)((start_q8 & 255u) << 8) + ((uint32_t)d->t->active_start << 16) + d->crop_q16,
                       step, gain_q16, row);
            if (d->cfg.cycles && d->chroma_row == row) { d->st.cyc_chroma += d->cfg.cycles() - c0; ++d->st.n_chroma; }
        }
        else
            d->chroma_ok = false;
        goto emitted;
    }
    d->chroma_ok = false;
    switch (d->cfg.filter) {
    case CVBS_FILTER_NEAREST:
        for (unsigned i = 0; i < w; ++i, x += step) {
            const int32_t v = (int32_t)RDO((x + 32768u) >> 16) << 8;
            int32_t g = ((v - blank) * gain_q16) >> 16;
            out[i] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
        }
        d->st.reads += w;
        break;
    case CVBS_FILTER_LINEAR:
        for (unsigned i = 0; i < w; ++i, x += step) {
            const uint32_t o = x >> 16;
            const int32_t a = RDO(o), b = RDO(o + 1u);
            const int32_t v = (a << 8) + (int32_t)(((b - a) * (int32_t)((x >> 8) & 255u)));
            int32_t g = ((v - blank) * gain_q16) >> 16;
            out[i] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
        }
        d->st.reads += 2u * w;
        break;
    default: {
        const unsigned bn = d->box_n;
        const int32_t inv_q16 = (int32_t)(65536u / bn);
        for (unsigned i = 0; i < w; ++i, x += step) {
            const uint32_t o = x >> 16;
            unsigned sum = 0;
            for (unsigned j = 0; j < bn; ++j) sum += RDO(o + j);
            const int32_t v = (int32_t)(((int64_t)sum * inv_q16) >> 8);
            int32_t g = ((v - blank) * gain_q16) >> 16;
            out[i] = (uint8_t)(g < 0 ? 0 : g > 255 ? 255 : g);
        }
        d->st.reads += (uint64_t)bn * w;
        break;
    }
    }
#undef RDO
emitted:
    ++d->fi.rows_out;
    if (d->row_cb) {
        const uint32_t c0 = d->cfg.cycles ? d->cfg.cycles() : 0u;
        d->row_cb(d->ctx, row, out, (uint16_t)w);
        if (d->cfg.cycles) d->st.cyc_rowcb += d->cfg.cycles() - c0;
    }
    ++d->st.n_rows;
}
static void emit_row(cvbs_decoder_t *d, uint64_t start_q8, uint16_t row)
{
    if (!d->cfg.cycles) { emit_row_impl(d, start_q8, row); return; }
    const uint32_t t0 = d->cfg.cycles();
    emit_row_impl(d, start_q8, row);
    d->st.cyc_emit += d->cfg.cycles() - t0;
}

/* Map active line i (0..active_lines-1) onto rows; emit every row whose
 * source line is i. */
static unsigned output_line(cvbs_decoder_t *d, unsigned i, uint64_t start_q8)
{
    unsigned n = 0;
    const unsigned al = d->t->active_lines, h = d->cfg.height;
    while (d->next_row < h) {
        const unsigned src = (unsigned)(((uint32_t)d->next_row * 2u * al + al) / (2u * h));
        if (src > i) break;
        if (src == i) { emit_row(d, start_q8, d->next_row); ++n; }
        ++d->next_row;
    }
    return n;
}

/* A field boundary: k = 0 is the current line `line_is_ref` lines ago. */
static void field_start(cvbs_decoder_t *d, uint8_t parity, int32_t k_now, bool detected)
{
    d->since_field = 0;
    if (d->k >= 0) {
        d->fi.lines = (uint16_t)(d->k - k_now);
        end_field(d);
    } else {
        begin_field(d);
    }
    d->parity = parity;
    {
        const bool wanted = !d->cfg.field_mask || (d->cfg.field_mask >> parity) & 1u;
        d->coast_field = !wanted || (d->cfg.frame_div > 1u && (d->frame_n++ % d->cfg.frame_div) != 0u);
    }
    d->k = k_now;
    if (detected) {
        /* Standard from the field length (AUTO only). */
        if (d->last_field_len && d->cfg.standard == CVBS_STD_AUTO) {
            const unsigned len = d->last_field_len;
            if (len >= 255u && len <= 270u && d->std != CVBS_STD_NTSC) set_standard(d, CVBS_STD_NTSC);
            else if (len >= 305u && len <= 320u && d->std != CVBS_STD_PAL) set_standard(d, CVBS_STD_PAL);
        }
    }
}

static unsigned process_line(cvbs_decoder_t *d)
{
    /* A field that is not drawn (field_mask) is coasted on the line flywheel:
     * no edge search, no probes, from its 6th line until 12 lines before its
     * end, where the vertical sync search resumes. Halves the sync cost when
     * one parity is drawn; the PI loop re-acquires the phase within a few
     * lines (outliers > 8 samples drop it to LOCKING, W = 48). */
    /* Every 4th line is still tracked: a whole coasted field let the phase
     * drift past the locked window, and the next drawn field started with
     * misses and a wide re-phase (run 46: ~1 re-phase per field, jumping). */
    if (d->coast_field && d->vlocked && d->lock == CVBS_LOCKED && (d->k & 3) != 0 &&
        d->k >= 6 && d->k + 12 < (int32_t)d->t->lines_f[d->parity]) {
        ++d->k;
        ++d->fi.lines;
        d->prev_b1 = d->prev_b2 = d->pp_b2 = 0;
        d->p_q8 += (uint64_t)d->period_q8;
        ++d->st.lines;
        ++d->st.coasted;
        return 0;
    }
    const uint64_t c = (d->p_q8 + 128u) >> 8;
    const int32_t e = find_edge(d, c, d->w);
    const int64_t err_q8 = e == INT32_MIN ? 0 : (int64_t)((c << 8) + (uint64_t)(int64_t)e) - (int64_t)d->p_q8;
    bool found = e != INT32_MIN;
#ifdef CVBS_DEBUG
    if (d->st.lines < 40000 && d->st.lines % 997 == 0) fprintf(stderr, "line %u k %d c %llu e %d w %d tip %d blank %d\n", d->st.lines, d->k, (unsigned long long)c, e, d->w, d->tip_q8, d->blank_q8);
#endif
    const int64_t abs_err = err_q8 < 0 ? -err_q8 : err_q8;

    if (found && d->lock == CVBS_LOCKED && abs_err > (8 << 8)) {
        /* Far from the flywheel: noise, or the source jumped. */
        found = false;
        if (++d->outliers >= 4u) { d->lock = CVBS_LOCKING; d->w = W_LOCKING; d->good = 0; }
    } else if (found) {
        d->outliers = 0;
    }
    if (found) d->hop_valid = false;
    /* Wide search on the 2nd and 3rd missed line, then every 8th (a long
     * dropout must not cost ~400 reads a line). */
    /* Not in the vertical interval: equalising and broad pulses there are not
     * line syncs (run 45: ~35 re-phases/s, one or more per field, with the
     * stream clean; the picture jumped). */
    const bool in_vi = d->k >= 0 && (d->k < 12 || d->k >= (int32_t)d->t->lines_f[d->parity] - 4);
    if (!found && !in_vi && (d->outliers >= 2u || d->consec_miss == 1u || d->consec_miss == 2u ||
                   (d->consec_miss > 2u && (d->consec_miss & 7u) == 0u))) {
        /* Second line in a row without the sync where the flywheel expects
         * it: look wide. A clean edge there is the new phase: take it whole. */
        const int32_t e2 = find_edge(d, c, W_HOP);
        const bool big = e2 != INT32_MIN && (e2 > (W_LOCKED << 8) || e2 < -(W_LOCKED << 8));
        const bool confirmed = big && d->hop_valid && e2 - d->hop_e < (4 << 8) && d->hop_e - e2 < (4 << 8);
        d->hop_valid = big && !confirmed;
        d->hop_e = e2;
        if (confirmed) {
            /* Same offset on two lines in a row: the source moved. */
            d->hop_valid = false;
            d->p_q8 = (uint64_t)((int64_t)(c << 8) + e2);
            d->consec_miss = 0;
            d->outliers = 0;
            ++d->st.rephase;
            ev_add(d, 'R', e2 >> 8);
            /* A hop that equals the producer's input lap: the signal skipped
             * lap + hop samples = n whole lines (NTSC, 16384: n = 13, hop
             * +139). Advance the field line count with it, or the next V-sync
             * lands n lines early, outside its window (run 51: detections
             * at k = 250 and 237 = 263 - 13, - 26; every field coasted). */
            if (d->cfg.lap_samples && d->k >= 0) {
                const int32_t per = (int32_t)(d->period_q8 >> 8);
                const int32_t skip = (int32_t)d->cfg.lap_samples + (e2 >> 8);
                const int32_t n = (skip + per / 2) / per;
                const int32_t res = skip - n * per;
                if (res > -12 && res < 12) {
                    d->k += n;
                    d->fi.lines += (uint16_t)n;
                    d->st.lines_lost += (uint32_t)n;
                }
            }
            ++d->fi.syncs_found; ++d->st.syncs_found;
            goto line_out;
        }
    }

    if (found) {
        const int kp_sh = d->lock == CVBS_LOCKED ? 3 : 1;     /* 1/8 locked, 1/2 locking */
        const int ki_sh = d->lock == CVBS_LOCKED ? 6 : 3;
        d->p_q8 += (uint64_t)(err_q8 >> kp_sh);
        d->period_q8 += err_q8 >> ki_sh;
        const int64_t nom = d->t->period_q8;
        if (d->period_q8 > nom + nom / 64) d->period_q8 = nom + nom / 64;
        if (d->period_q8 < nom - nom / 64) d->period_q8 = nom - nom / 64;
        ++d->fi.syncs_found; ++d->st.syncs_found;
        d->consec_miss = 0;
        d->jit_sum += (uint32_t)abs_err; ++d->jit_n;
        if (d->lock == CVBS_LOCKING && abs_err < (3 << 8)) {
            if (++d->good >= 16u) {
                d->lock = CVBS_LOCKED;
                d->w = W_LOCKED;
                if (!d->st.lock_at) d->st.lock_at = c ? c : 1u;
            }
        } else if (d->lock == CVBS_LOCKING) {
            d->good = 0;
        }
    } else {
        ++d->fi.syncs_missed; ++d->st.syncs_missed;
        ++d->consec_miss;
        if (d->consec_miss == 8u) d->w = W_LOCKING;
        if (d->consec_miss == 3u) ev_add(d, 'M', d->lock);
        if (d->consec_miss >= 60u) {
            /* Sync lost for ~4 ms: back to acquisition. */
            ev_add(d, 'L', 1);
            ++d->st.relocks;
            ++d->st.relock_miss;
            if (d->lock == CVBS_LOCKING) ++d->st.locking_fail;
            const uint64_t at = d->p_q8 >> 8;
            cvbs_reset_lock(d);
            d->scan = at;
            return 0;
        }
    }

line_out:;
    const uint64_t line_q8 = d->p_q8;              /* filtered line start */
    const uint64_t line = (line_q8 + 128u) >> 8;
    const int32_t th = (d->tip_q8 + d->blank_q8) >> 1;
    const int64_t half = d->period_q8 >> 1;

    /* Vertical probes: broad pulse a quarter line into each half. */
    const uint8_t b1 = broad_probe(d, line + BROAD_OFF, th);
    const uint8_t b2 = broad_probe(d, line + (uint64_t)(half >> 8) + BROAD_OFF, th);

    unsigned rows = 0;
    if (d->k >= 0) ++d->k;
    ++d->fi.lines;

    /* Field start patterns, decided one line late (the previous line is k = 0):
     *   first field:  previous (b1,b2) = (1,1), current b1 = 1, and the line
     *                 before it had no broad second half;
     *   second field: previous = (0,1), current b1 = 1. */
    bool vdet = false; uint8_t par = 0;
    if (b1 && d->prev_b2) {
        if (d->prev_b1 && !d->pp_b2) { vdet = true; par = 0; }
        else if (!d->prev_b1) { vdet = true; par = 1; }
    }
    d->pp_b2 = d->prev_b2;
    d->prev_b1 = b1; d->prev_b2 = b2;

    if (vdet) ev_add(d, par ? 'd' : 'D', d->vlocked);
    if (vdet) {
        const bool expected_window = d->k >= 0 &&
            d->k + 8 >= (int32_t)d->t->lines_f[d->parity] && d->k <= (int32_t)d->t->lines_f[d->parity] + 8;
        /* Once V-locked, only the field that is due next is accepted; anything
         * else is noise and the vertical flywheel coasts over it. */
        if (!d->vlocked) {
            if (d->k >= 0) d->last_field_len = (uint32_t)d->k - 1u;
            field_start(d, par, 1, true);
            d->vlocked = true;
            d->vcoast = 0;
            d->voff_streak = 0;
        } else if (expected_window) {
            /* Run 49: while V-locked no field start was ever accepted (every
             * field coasted, V-lock lost every 4th field: the picture jumped
             * up and down). The source's field pattern does not alternate as
             * expected (FPV cameras often send 240p: both fields alike), so
             * any V-sync in the window counts and parity simply alternates. */
            par = d->parity ^ 1u;
            /* Reference line found `off` lines away from the flywheel's
             * prediction. One noisy probe moves a detection by a line, so a
             * small offset is only believed when the next field repeats it. */
            const int32_t off = d->k - 1 - (int32_t)d->t->lines_f[d->parity];
            int32_t k_now = 1;
            if (off != 0 && off >= -2 && off <= 2) {
                if (off == d->voff_last) ++d->voff_streak; else d->voff_streak = 1;
                d->voff_last = off;
                if (d->voff_streak < 2u) k_now = 1 + off;
            } else {
                d->voff_streak = 0;
                d->voff_last = 0;
            }
            d->last_field_len = (uint32_t)(d->k - k_now);
            if (off) ev_add(d, 'V', off);
            field_start(d, par, k_now, true);
            d->vcoast = 0;
        }
    } else if (d->vlocked && d->k >= (int32_t)d->t->lines_f[d->parity] + 4) {
        /* No V-sync where expected: coast into the next field. */
        const uint8_t np = d->parity ^ 1u;
        const int32_t knew = d->k - (int32_t)d->t->lines_f[d->parity];
        ev_add(d, 'C', d->vcoast);
        field_start(d, np, knew, false);
        if (++d->vcoast >= 4u) d->vlocked = false;
    }

    /* Levels from clean active-area lines only (VBI pulses are short). */
    const int32_t fk = (int32_t)d->t->first_k[d->parity];
    const bool active = d->k >= fk && d->k < fk + (int32_t)d->t->active_lines;
    if (found && (active || !d->vlocked)) {
        const int tip = avg_n(d, line + TIP_OFF, TIP_N, TIP_STEP);
        const int porch = avg_n(d, line + PORCH_OFF, PORCH_N, 1u);
        if (porch > tip + (2 << 8)) {
            d->tip_q8 += (tip - d->tip_q8) >> 4;
            d->blank_q8 += (porch - d->blank_q8) >> 4;
        }
    }
    const bool wanted = !d->coast_field;
    if (active && wanted && d->vlocked && d->lock != CVBS_UNLOCKED) {
        if (d->cfg.skip_lag && d->head_now > (line_q8 >> 8) + d->cfg.skip_lag) {
            /* behind: advance the rows of this line without drawing them */
            const unsigned i = (unsigned)(d->k - fk), al = d->t->active_lines, h = d->cfg.height;
            while (d->next_row < h && (unsigned)(((uint32_t)d->next_row * 2u * al + al) / (2u * h)) <= i) {
                ++d->next_row;
                ++d->st.rows_skipped;
            }
        } else {
            rows = output_line(d, (unsigned)(d->k - fk), line_q8);
        }
    }

    d->p_q8 += (uint64_t)d->period_q8;
    ++d->st.lines;
    return rows;
}

void cvbs_hole(cvbs_decoder_t *d, uint64_t at, uint32_t len)
{
    if (!len) return;
    if (d->hole_n >= CVBS_MAX_HOLES) { ++d->st.holes_dropped; return; }
    const unsigned w = (d->hole_r + d->hole_n) % CVBS_MAX_HOLES;
    d->hole_at[w] = at;
    d->hole_len[w] = len;
    ++d->hole_n;
    ++d->st.holes;
}

static inline void hole_pop(cvbs_decoder_t *d)
{
    d->hole_r = (d->hole_r + 1u) % CVBS_MAX_HOLES;
    --d->hole_n;
}

unsigned cvbs_process(cvbs_decoder_t *d, uint64_t head)
{
    if (!d->ring) return 0;
    d->head_now = head;
    unsigned rows = 0;
    const uint64_t ring = (uint64_t)d->mask + 1u;
    const uint64_t oldest = head > ring - LAP_MARGIN ? head - (ring - LAP_MARGIN) : 0u;
    for (;;) {
        if (d->lock == CVBS_UNLOCKED) {
            /* Search near the head: an acquisition on the oldest data locks
             * a whole ring behind and must then catch up through it while the
             * producer overwrites it (board runs 20/21: a 64 KiB ring made
             * that worse, ~50 locking failures/s). */
            const uint64_t fresh = d->cfg.acq_budget && head > ACQ_FRESH ? head - ACQ_FRESH : oldest;
            const uint64_t from = fresh > oldest ? fresh : oldest;
            if (d->scan < oldest || (d->cfg.acq_budget && d->n_edges == 0 && !d->in_run && d->scan + 2u * ACQ_FRESH < head)) {
                /* (only between edge chains: a chain in progress finishes) */
                d->st.samples += from - d->scan;
                d->scan = from;
                d->in_run = false;
                d->n_edges = 0;
                d->acq_prev = 0xffffu;
            }
            /* Holes: passed ones are dropped; at one, jump over it and start
             * a new edge chain (gaps across it are not line periods). */
            while (d->hole_n && d->hole_at[d->hole_r] + d->hole_len[d->hole_r] <= d->scan) hole_pop(d);
            if (d->hole_n && d->hole_at[d->hole_r] <= d->scan) {
                const uint64_t end = d->hole_at[d->hole_r] + d->hole_len[d->hole_r];
                if (end > head) break;               /* hole not yet behind us */
                d->st.samples += end - d->scan;
                d->scan = end;
                d->in_run = false;
                d->n_edges = 0;
                d->acq_prev = 0xffffu;
                hole_pop(d);
                continue;
            }
            const uint64_t before = d->scan;
            const cvbs_lock_t l0 = d->lock;
            /* (A level measurement first needs two lines at once.) */
            const uint64_t allow = d->cfg.acq_budget + (d->have_levels ? 0u : 2600u);
            uint64_t lim = d->cfg.acq_budget && head > d->scan + allow ? d->scan + allow : head;
            const bool hole_ahead = d->hole_n && d->hole_at[d->hole_r] < lim;
            if (hole_ahead) {
                lim = d->hole_at[d->hole_r];
                /* a level measurement must not straddle a hole */
                if (!d->have_levels && lim < d->scan + 2600u) {
                    d->scan = lim;
                    continue;
                }
            }
            acquire(d, lim);
            if (hole_ahead && d->lock == CVBS_UNLOCKED) {
                if (d->scan + 2u > lim) continue;   /* at the hole: jump it next pass */
            }
#ifdef CVBS_DEBUG
            fprintf(stderr, "acq head=%llu scan=%llu lim=%llu lv=%d b=%u lock=%d\n", (unsigned long long)head, (unsigned long long)d->scan, (unsigned long long)lim, d->have_levels, d->cfg.acq_budget, d->lock);
#endif
            if (lim < head && d->lock == CVBS_UNLOCKED) break;   /* budget spent */
            if (d->lock == l0 && d->scan == before) break;
            if (d->lock == CVBS_UNLOCKED && d->scan + 2u > head) break;
            continue;
        }
        /* A hole before the line start: the signal after it is len samples
         * later than the flywheel thinks. */
        while (d->hole_n && d->hole_at[d->hole_r] <= (d->p_q8 >> 8)) {
            d->p_q8 += (uint64_t)d->hole_len[d->hole_r] << 8;
            hole_pop(d);
        }
        uint64_t p = d->p_q8 >> 8;
        const uint64_t period = (uint64_t)(d->period_q8 >> 8);
        if (p < oldest + (uint64_t)MAX_SEARCH) {
            /* The producer lapped us: skip whole lines, the flywheel coasts. */
            const uint64_t deficit = oldest + MAX_SEARCH - p;
            const uint64_t n = deficit / period + 1u;
            if (n > 4u * 313u) {
                ++d->st.relocks;
                ++d->st.relock_lap;
                cvbs_reset_lock(d);
                d->scan = oldest;
                continue;
            }
            d->p_q8 += n * (uint64_t)d->period_q8;
            if (d->k >= 0) d->k += (int32_t)n;
            d->fi.lines_lost += (uint16_t)n;
            d->st.lines_lost += (uint32_t)n;
            d->st.samples += n * period;
            d->prev_b1 = d->prev_b2 = d->pp_b2 = 0;
            continue;
        }
        /* Sanity (board runs 37/38: seconds LOCKED with no line processed,
         * the flywheel ahead of the data or its period off): relock. */
        if (p > head + ring || period < 400u || period > 3000u) {
            ++d->st.relocks;
            ++d->st.relock_lap;
            cvbs_reset_lock(d);
            d->scan = head > ACQ_FRESH ? head - ACQ_FRESH : 0u;
            continue;
        }
        if (p + period + (uint64_t)W_HOP + 16u > head) break;
        /* No field start for two frames while LOCKED (runs 37-39: seconds
         * of LOCKED with no field, nothing drawn; the line phase likely
         * sat on the half-line equalising pulses): relock. */
        if (++d->since_field > 4u * 313u) {
            ++d->st.relocks;
            ++d->st.relock_lap;
            cvbs_reset_lock(d);
            d->since_field = 0;
            d->scan = head > ACQ_FRESH ? head - ACQ_FRESH : 0u;
            continue;
        }
        rows += process_line(d);
        d->st.samples += period;
    }
    return rows;
}
