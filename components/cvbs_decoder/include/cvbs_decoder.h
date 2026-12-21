/* C5VRX-LCD port: portable software composite (CVBS) decoder.
 *
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors
 * (https://github.com/Twotoz/C5VRX). This file is new work for the port and
 * has no ESP-IDF dependency: it builds on the ESP32-C5 and on a Linux host,
 * and is meant to be reused on another SoC that receives the same 6-bit,
 * 20 MS/s stream. SPDX-License-Identifier: GPL-3.0-only
 *
 * Input: demodulated composite samples (0..63, any 8-bit range works) at
 * 20 MS/s, in a power-of-two ring the producer fills. Samples sit `stride`
 * bytes apart (2 for the BitScrambler's [D,D] output, 1 for a packed stream).
 * The decoder never paces the producer: cvbs_process() is called with the
 * absolute index of the next sample the producer will write, and decodes as
 * much as it can. If the producer laps it, the lost lines are skipped and the
 * line flywheel coasts over them.
 *
 * Output: one 8-bit grayscale row per displayed line through a callback, plus
 * a field callback with quality statistics.
 *
 * Cost: once locked, the decoder reads only the sync search window, a few
 * sync-tip/back-porch samples and the active samples it resamples (about one
 * read per input sample, see cvbs_stats_t.reads). Acquisition scans every
 * other sample until a line is found. */
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CVBS_SAMPLE_RATE_HZ 20000000u
#define CVBS_MAX_WIDTH 320u

typedef enum { CVBS_STD_AUTO = 0, CVBS_STD_PAL, CVBS_STD_NTSC } cvbs_standard_t;
typedef enum { CVBS_FILTER_NEAREST = 0, CVBS_FILTER_LINEAR, CVBS_FILTER_BOX } cvbs_filter_t;
typedef enum { CVBS_UNLOCKED = 0, CVBS_LOCKING, CVBS_LOCKED } cvbs_lock_t;

typedef struct {
    uint16_t width;          /* output pixels per row (<= CVBS_MAX_WIDTH), e.g. 284 */
    uint16_t height;         /* output rows the field maps onto, e.g. 240 (213 for 4:3) */
    cvbs_standard_t standard;
    cvbs_filter_t filter;
    /* Horizontal crop of the active line, in 1/1000 of the nominal active
     * width (0 = none). Trims overscan and edge blanking. */
    uint16_t hcrop_permille;
    /* Fields to output: bit 0 first field, bit 1 second field; 0 = both.
     * A display slower than 50 fields/s draws one parity (no interlace bob)
     * and the decoder skips the other field's rows entirely. */
    uint8_t field_mask;
    uint32_t lap_samples;    /* producer's input ring in output samples (0: none): a lap of it skips that much signal */
    uint8_t frame_div;       /* draw every Nth wanted field (0/1 = all); the rest coast like unwanted ones */
    /* NTSC colour: 0 off, else the saturation in 1/16 (16 = nominal). Each
     * row then also gets chroma (cvbs_row_chroma), one U/V pair per 4 pixels. */
    uint8_t colour;
    uint8_t chroma_every;    /* colour: compute chroma on every Nth row, reuse in between (0/1 = every row) */
    /* colour noise: bit 0 averages each cell with the previous chroma row of
     * the field (f = (new + f) / 2), bit 1 cores weak colour (|U|+|V| under
     * CVBS_CHROMA_CORE to grey, a ramp up to twice that), bit 2 takes the
     * chroma through a line comb (NTSC: cancels luma detail read as colour).
     * 0 = off. */
    uint8_t chroma_smooth;
    /* Skip drawing a line (keep its rows' old content) while the decoder is
     * more than this many samples behind the producer (0 = never): a slow
     * row path then costs rows, not sync. */
    uint32_t skip_lag;
    /* Samples scanned per cvbs_process call while searching for sync
     * (0 = all). Searching costs ~12 cycles a sample on an ESP32-C5, too
     * much to run at 20 MS/s; a lock needs only a few consecutive lines,
     * and the ring-lap logic jumps the scan forward when it falls behind. */
    uint32_t acq_budget;
    uint32_t (*cycles)(void);   /* optional cycle counter: per-part CPU in stats (cyc_*) */
} cvbs_config_t;

/* Per-field quality, also kept as running totals in cvbs_stats_t. */
typedef struct {
    uint32_t field;          /* field counter since reset */
    uint8_t parity;          /* 0 = first (odd) field, 1 = second */
    uint8_t standard;        /* cvbs_standard_t detected */
    uint8_t lock;            /* cvbs_lock_t at the end of the field */
    uint8_t vlocked;         /* field start came from a detected V-sync */
    uint16_t lines;          /* lines counted in this field */
    uint16_t syncs_found;    /* H-sync edges found in their window */
    uint16_t syncs_missed;   /* lines that coasted */
    uint16_t lines_lost;     /* lines skipped because the producer lapped us */
    uint16_t rows_out;       /* rows delivered */
    uint8_t tip, blank;      /* tracked levels (input codes, rounded) */
    int16_t jitter_q8;       /* mean |phase error| of found syncs, 1/256 sample */
    uint32_t period_q16;     /* line period, samples x 65536 */
} cvbs_field_info_t;

typedef struct {
    uint64_t samples;        /* input samples consumed (skipped included) */
    uint64_t cyc_acq, cyc_edge, cyc_emit;   /* cycles in acquire, find_edge, emit_row (cfg.cycles) */
    uint64_t cyc_chroma, cyc_rowcb;         /* inside emit_row: chroma, row callback */
    uint32_t n_chroma, n_rows;              /* chroma computations, rows emitted */
    uint32_t rows_skipped;                  /* rows not drawn: decoder behind (cfg.skip_lag) */
    uint64_t reads;          /* samples actually read */
    uint32_t fields, lines, syncs_found, syncs_missed, lines_lost, relocks;
    uint32_t coasted;        /* lines of undrawn fields run on the flywheel alone */
    uint32_t relock_miss;    /* relocks: 60 lines in a row without a sync edge */
    uint32_t rephase;        /* locked line phase re-taken from a wide search (source jumped) */
    uint32_t relock_lap;     /* relocks: the producer lapped the decoder by > 4 fields */
    uint32_t locking_fail;   /* LOCKING -> back to searching without reaching LOCKED */
    uint32_t holes, holes_dropped;
    uint64_t lock_at;        /* absolute sample index of the first LOCKED line (0: never) */
} cvbs_stats_t;

/* Row callback: row 0..height-1, `pixels` holds width gray levels 0..255. */
typedef void (*cvbs_row_cb)(void *ctx, uint16_t row, const uint8_t *pixels, uint16_t width);
typedef void (*cvbs_field_cb)(void *ctx, const cvbs_field_info_t *info);

typedef struct cvbs_decoder cvbs_decoder_t;

/* Size of the decoder state, for static allocation by the caller. */
size_t cvbs_decoder_size(void);
/* Initialise state in caller-provided memory (cvbs_decoder_size() bytes,
 * aligned to 8). Returns the handle (== mem) or NULL on bad config. */
cvbs_decoder_t *cvbs_init(void *mem, const cvbs_config_t *cfg);
void cvbs_set_callbacks(cvbs_decoder_t *d, cvbs_row_cb row, cvbs_field_cb field, void *ctx);
/* Attach the ring. ring_samples must be a power of two; byte offset of sample
 * n is (n & (ring_samples - 1)) * stride. `start` is the absolute index of
 * the oldest valid sample. Resets the lock. */
void cvbs_attach(cvbs_decoder_t *d, const uint8_t *ring, uint32_t ring_samples, uint8_t stride, uint64_t start);
/* Decode up to (not including) absolute sample `head`. Returns rows emitted. */
unsigned cvbs_process(cvbs_decoder_t *d, uint64_t head);

/* A stretch of the ring that holds no signal: [at, at + len) in absolute
 * sample indices (the producer closed a buffer short and the rest of it is
 * stale; C5VRX-LCD loopback). The decoder skips it: acquisition restarts its
 * edge chain after it, the line flywheel moves later lines by len. Holes must
 * be given in increasing order, before cvbs_process reaches them; up to
 * CVBS_MAX_HOLES pending (more are dropped and counted). */
#define CVBS_MAX_HOLES 32u
void cvbs_hole(cvbs_decoder_t *d, uint64_t at, uint32_t len);
/* Change the output geometry/filter without losing lock. */
void cvbs_reconfigure(cvbs_decoder_t *d, const cvbs_config_t *cfg);
void cvbs_reset_lock(cvbs_decoder_t *d);

const cvbs_stats_t *cvbs_stats(const cvbs_decoder_t *d);

/* During the row callback: the row's chroma, U and V interleaved per
 * CVBS_CHROMA_CELL-pixel cell in gray units (Y 0..255 scale), or NULL
 * (colour off, PAL, a row on the slow path, or no burst). *cells = width /
 * CVBS_CHROMA_CELL (rounded up). Odd rows reuse the even row's chroma. */
#define CVBS_CHROMA_CELL 8u
const int16_t *cvbs_row_chroma(const cvbs_decoder_t *d, unsigned *cells);
/* The row the current chroma was computed for (the rows after it reuse it). */
uint16_t cvbs_row_chroma_row(const cvbs_decoder_t *d);

/* Event trace (diagnostics): the last CVBS_EV_N sync events. */
#define CVBS_EV_N 32
typedef struct {
    uint8_t kind;      /* 'R' re-phase, 'V' field start detected, 'C' field coasted, 'M' miss burst start, 'L' relock */
    uint8_t parity;
    uint8_t coast;     /* in a field that is not drawn */
    int16_t k;         /* line in the field */
    int16_t val;       /* R: hop (samples); V: offset (lines); L: reason */
    uint32_t line;     /* stats lines counter */
} cvbs_event_t;
unsigned cvbs_events(const cvbs_decoder_t *d, cvbs_event_t *out, unsigned max);   /* oldest first */
cvbs_lock_t cvbs_lock_state(const cvbs_decoder_t *d);
cvbs_standard_t cvbs_standard(const cvbs_decoder_t *d);
/* Parity of the field being decoded (0 first, 1 second), valid while V-locked. */
uint8_t cvbs_parity(const cvbs_decoder_t *d);
/* Absolute sample index up to which the decoder no longer needs samples:
 * the producer may overwrite anything older. */
uint64_t cvbs_consumed(const cvbs_decoder_t *d);

#ifdef __cplusplus
}
#endif
