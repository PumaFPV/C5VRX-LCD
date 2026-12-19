/* C5VRX-LCD port: portable synthetic PAL/NTSC luma source for decoder and
 * LCD tests without RF. Part of a derivative of C5VRX by Twotoz and the
 * C5VRX contributors. SPDX-License-Identifier: GPL-3.0-only
 *
 * Writes 6-bit composite codes (same levels as the demodulator: tip ~14,
 * blank ~25) into a power-of-two ring, whole lines at a time, with the full
 * vertical interval of both fields. Content: grid, circle, grey steps, a
 * moving bar and a moving dot, so lock, geometry, interlace and motion are
 * all visible. Optional pseudo-random noise. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    bool ntsc;
    uint8_t tip, blank, white;
    uint8_t noise;            /* peak noise in codes (0 = clean) */
    /* state */
    uint32_t line;            /* frame line 0..lines-1 */
    uint32_t frame;
    uint64_t produced;        /* absolute index of the next sample */
    uint32_t phase_q8;        /* fractional sample position (NTSC line is not an integer) */
    uint32_t rng;
} cvbs_synth_t;

void cvbs_synth_init(cvbs_synth_t *s, bool ntsc);
/* Produce whole lines into the ring until at least `until` samples exist.
 * ring_samples is a power of two; sample n goes to byte (n & mask) * stride
 * (with stride 2 both bytes get the code, like the BitScrambler's [D,D]).
 * Returns the new produced count. */
uint64_t cvbs_synth_fill(cvbs_synth_t *s, uint8_t *ring, uint32_t ring_samples, uint8_t stride, uint64_t until);

#ifdef __cplusplus
}
#endif
