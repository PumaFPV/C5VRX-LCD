/* C5VRX-LCD port: ST7789P3 panel on the SensairShuttle (SPI2, no reset pin).
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * Landscape 284 x 240. A field is drawn as one window and a stream of row
 * blocks queued asynchronously as separate transfers; the controller
 * continues the memory write across the CS pauses between them. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t lcd_refresh(void);   /* re-send sleep out / format / MADCTL / display on */

typedef struct {
    uint32_t spi_hz;      /* SPI clock */
    uint8_t madctl;       /* memory access control (rotation/mirror/BGR) */
    uint16_t x_off, y_off;/* RAM offset of the visible area, in landscape coordinates */
    bool invert;          /* INVON (the module needs inversion for normal colours) */
} lcd_settings_t;

void lcd_default_settings(lcd_settings_t *s);
esp_err_t lcd_init(const lcd_settings_t *s);
bool lcd_ready(void);
const lcd_settings_t *lcd_settings(void);
/* Apply new orientation/offset/inversion live (a new SPI clock needs lcd_init,
 * which re-initialises the panel). */
esp_err_t lcd_apply(const lcd_settings_t *s);

/* Start a window x0..x0+w-1, y0..y0+h-1 and its memory write. Waits for
 * queued blocks. */
esp_err_t lcd_window(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h);
/* Queue `bytes` of RGB565 (big-endian) pixel data into the open window.
 * The buffer must stay untouched until lcd_blocks_done() passes the count
 * this call returns. Returns 0 on error. */
uint32_t lcd_queue(const void *buf, uint32_t bytes);
uint32_t lcd_blocks_done(void);
/* Block the calling task until lcd_blocks_done() reaches ticket. */
void lcd_wait_done(uint32_t ticket);
/* Blocking helpers for status screens and tests. */
esp_err_t lcd_fill(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t rgb565);
/* Border/test pattern to find the RAM offsets: white frame, R/G/B corners. */
esp_err_t lcd_test_pattern(void);
void lcd_power(bool on);
