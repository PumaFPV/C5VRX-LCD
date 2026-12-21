/* C5VRX-LCD port: composite decoder + LCD output stage.
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    VIDEO_SRC_SYNTH,      /* on-target synthetic PAL test card (no RF) */
    VIDEO_SRC_DEMOD,      /* BitScrambler loopback demod ring (live RF) */
} video_source_t;

/* A sample producer: ring of 2^n samples, `stride` bytes apart (code in the
 * first byte), and the absolute index of the next sample to be written. */
typedef struct {
    const uint8_t *ring;
    uint32_t ring_samples;
    uint8_t stride;
    uint64_t (*head)(void);   /* called by the video task; may also produce */
    /* Optional: stretches without signal ([at, at+len) in samples), in order.
     * Returns how many were copied, starting with the hole after *seen;
     * *seen counts holes ever produced (a consumer that fell behind more than
     * the producer's queue loses the oldest). */
    unsigned (*holes)(uint32_t *seen, uint64_t *at, uint32_t *len, unsigned max);
} video_feed_t;

esp_err_t video_lcd_start(video_source_t src);
bool video_lcd_locked(void);   /* the decoder holds line lock */
/* Console line after the 'P' prefix (see video_lcd.c for the commands). */
void video_lcd_command(const char *line);
/* Called from the console task: prints pending grabs/captures. */
void video_lcd_console_poll(void);
/* The demod feed, provided by the transport (M3); NULL until it runs. */
const video_feed_t *transport_demod_feed(void);
/* Paces the demod loopback; called from the video timer every 200 us. */
void transport_demod_service(void);
