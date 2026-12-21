/* C5VRX-LCD port: composite decoder + LCD output stage (see video_lcd.h).
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * One task: a 200 us timer notification wakes it; it asks the feed for its
 * write position, runs the portable decoder up to it, and the decoder's row
 * callback converts gray rows to RGB565 into small DMA blocks queued to the
 * LCD. No frame buffer: the LCD keeps old pixels where rows are missing.
 * When the SPI cannot keep up, rows are dropped (counted), the decoder is
 * never stalled.
 *
 * Console (prefix 'P', one line):
 *   Pg            grab the displayed picture (tools/grab_frame.py)
 *   Pr <KiB>      capture <KiB> raw samples from the feed (tools/capture_raw.py)
 *   Ps            per-second VSTAT lines on/off
 *   Pt            LCD offset test pattern for 5 s
 *   Pf <MHz>      LCD SPI clock (re-initialises the panel)   Pk  re-initialise the panel
 *   Pc            per-task CPU over 2 s (FreeRTOS run-time stats)
 *   Po <x> <y>    LCD RAM offsets     Pm <hex>  MADCTL     Pi  inversion on/off
 *   Pl            4:3 letterbox on/off    Pd  OSD on/off
 *   Pu <k> [N]    colour saturation k/16 (0 off), chroma every N rows; saved
 *   Pw [map]      touch status, or axis map (bit0 swap, bit1/2 invert); saved
 *   Pe            last decoder sync events
 */
#include "video_lcd.h"
#include "lcd_panel.h"
#include "board_sensairshuttle.h"
#include "cvbs_decoder.h"
#include "cvbs_synth.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_task_wdt.h"
#include "nvs.h"
#include "touch.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_clk.h"
#include "hal/clk_tree_ll.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "menu_raster.h"
#include "rf.h"
#include "receiver.h"   /* RAW_RING_BYTES: the decoder accounts for input laps */

#define W BOARD_LCD_W
#define H BOARD_LCD_H
#define BLOCK_ROWS 8u   /* esp_lcd costs ~25k cycles per transfer: fewer, larger blocks */
#define BLOCKS 3u
#define TICK_US 200
/* Py <us>: video timer period (bench test; 200 default, not saved). Longer
 * saves esp_timer CPU but releases radio nodes to the demod later. */
static esp_timer_handle_t s_tick_timer;
static uint32_t s_tick_us = TICK_US;
#define RECEIVER_TICK_EVERY_US 500   /* the gain tasks' period (receiver.c) */
#define LETTERBOX_H 213u
#define SYNTH_RING (32u * 1024u)
#define NO_ROW 0xffffu

/* ---------------- state ---------------- */
static TaskHandle_t s_task;
static video_source_t s_src;
static cvbs_decoder_t *s_dec;
static uint32_t lcd_cycles(void) { return (uint32_t)esp_cpu_get_cycle_count(); }
static uint8_t s_dec_mem[2560] __attribute__((aligned(8)));
static cvbs_config_t s_cfg;
static const uint8_t *s_attached;

static DMA_ATTR uint16_t s_block[BLOCKS][BLOCK_ROWS * W];
static uint32_t s_ticket[BLOCKS];
static unsigned s_cur, s_rows_in_block;
static uint16_t s_next_row = NO_ROW, s_y0, s_h = H;
static uint16_t s_lut[256];            /* gray -> RGB565, byte-swapped for SPI */
static bool s_osd = true, s_letterbox = true;   /* 4:3 picture at 284 x 213 by default; Pl toggles */
static volatile bool s_stats_on = true;
static volatile int64_t s_pause_until;
static volatile bool s_reconfig, s_reinit, s_bars;
static volatile uint32_t s_reinit_hz;
/* LCD changes asked by the console, carried out by the video task: the SPI
 * device must only ever be used from one task (a console-task MADCTL write
 * while rows were in flight hit an SPI bus-lock assert and rebooted). */
static volatile bool s_apply_req, s_test_req, s_cpu_req;
/* The console task (priority 2) is printing a grab band or a raw capture:
 * the video task pauses decoding, or the dump gets ~1% of the CPU. */
static volatile bool s_dumping;
static lcd_settings_t s_apply_set;
static uint8_t s_row_copy[W];

/* statistics, reset every second */
static struct {
    uint32_t drawn, fields, rows, drops, found, missed, lost, max_us, wait_us, yields;
    uint64_t cycles;
    cvbs_field_info_t last;
} s_st;
static uint32_t s_fps;

/* ---------------- feeds ---------------- */
static uint8_t *s_synth_ring;
static cvbs_synth_t s_synth;
static int64_t s_synth_t0;
static uint32_t s_synth_stalls;

static uint64_t synth_head(void)
{
    const uint64_t now = (uint64_t)(esp_timer_get_time() - s_synth_t0) * 20u;
    /* Never overwrite what the decoder still needs: a slow decoder stretches
     * synthetic time (counted) instead of losing lines. */
    const uint64_t limit = (s_dec ? cvbs_consumed(s_dec) : 0u) + SYNTH_RING - 2048u;
    uint64_t target = now < limit ? now : limit;
    if (now > limit) ++s_synth_stalls;
    if (target > s_synth.produced) cvbs_synth_fill(&s_synth, s_synth_ring, SYNTH_RING, 1, target);
    return s_synth.produced;
}

static video_feed_t s_synth_feed = {.ring_samples = SYNTH_RING, .stride = 1, .head = synth_head};

__attribute__((weak)) const video_feed_t *transport_demod_feed(void) { return NULL; }
__attribute__((weak)) void transport_demod_service(void) {}

static const video_feed_t *feed(void)
{
    return s_src == VIDEO_SRC_SYNTH ? &s_synth_feed : transport_demod_feed();
}

/* ---------------- OSD: 5x7 font at 2x ---------------- */
static const char k_chars[] = " 0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ.:-%/";
static const uint8_t k_font[][5] = {
    {0, 0, 0, 0, 0},
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00}, {0x42, 0x61, 0x51, 0x49, 0x46},
    {0x21, 0x41, 0x45, 0x4B, 0x31}, {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03}, {0x36, 0x49, 0x49, 0x49, 0x36},
    {0x06, 0x49, 0x49, 0x29, 0x1E},
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36}, {0x3E, 0x41, 0x41, 0x41, 0x22},
    {0x7F, 0x41, 0x41, 0x22, 0x1C}, {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F}, {0x00, 0x41, 0x7F, 0x41, 0x00},
    {0x20, 0x40, 0x41, 0x3F, 0x01}, {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F}, {0x3E, 0x41, 0x41, 0x41, 0x3E},
    {0x7F, 0x09, 0x09, 0x09, 0x06}, {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01}, {0x3F, 0x40, 0x40, 0x40, 0x3F},
    {0x1F, 0x20, 0x40, 0x20, 0x1F}, {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43},
    {0x00, 0x60, 0x60, 0x00, 0x00}, {0x00, 0x36, 0x36, 0x00, 0x00}, {0x08, 0x08, 0x08, 0x08, 0x08},
    {0x23, 0x13, 0x08, 0x64, 0x62}, {0x20, 0x10, 0x08, 0x04, 0x02},
};
#define OSD_SCALE 2u
#define OSD_X 4u
#define OSD_Y 3u
#define OSD_ROWS (7u * OSD_SCALE)
static char s_osd_text[32];
/* RSSI bar graph right of the text: OSD_BARS bars rising in height, lit up to
 * s_osd_bars. The level is the receiver's calibrated input at the chip pin
 * (RX_LEVEL input_dbm), OSD_DBM_MIN..OSD_DBM_MAX over the bars. */
#define OSD_BARS 8u
#define OSD_BAR_W 7u
#define OSD_BAR_GAP 3u
#define OSD_BARS_X (W - 4u - OSD_BARS * (OSD_BAR_W + OSD_BAR_GAP))
#define OSD_DBM_MIN (-90)
#define OSD_DBM_MAX (-40)
static uint8_t s_osd_bars;

/* Draw the OSD line into one gray row (row index inside the picture). */
static void osd_row(uint8_t *px, unsigned row)
{
    if (row < OSD_Y || row >= OSD_Y + OSD_ROWS) return;
    const unsigned fy = (row - OSD_Y) / OSD_SCALE;
    unsigned x = OSD_X;
    for (const char *c = s_osd_text; *c && x + 6u * OSD_SCALE + 4u <= OSD_BARS_X; ++c) {   /* never into the bars */
        const char *p = strchr(k_chars, *c);
        const unsigned idx = p ? (unsigned)(p - k_chars) : 0u;
        for (unsigned col = 0; col < 6u; ++col) {
            const bool on = col < 5u && (k_font[idx][col] >> fy) & 1u;
            for (unsigned s = 0; s < OSD_SCALE; ++s) {
                /* white text with a dark halo column for contrast */
                px[x + col * OSD_SCALE + s] = on ? 255 : (uint8_t)(px[x + col * OSD_SCALE + s] / 3u);
            }
        }
        x += 6u * OSD_SCALE;
    }
    /* bars: bar k is 4 + k * 10 / 7 font rows tall (of 7 * OSD_SCALE = 14), bottom aligned */
    const unsigned r = row - OSD_Y, rows = 7u * OSD_SCALE;
    for (unsigned k = 0; k < OSD_BARS; ++k) {
        const unsigned hgt = 4u + k * (rows - 4u) / (OSD_BARS - 1u);
        const unsigned x0 = OSD_BARS_X + k * (OSD_BAR_W + OSD_BAR_GAP);
        if (r + hgt < rows) continue;   /* above this bar */
        const bool lit = k < s_osd_bars;
        for (unsigned i = 0; i < OSD_BAR_W; ++i)
            px[x0 + i] = lit ? 255 : (uint8_t)(px[x0 + i] / 3u);
    }
}

/* ---------------- grab and raw capture ---------------- */
static uint8_t *s_grab;                /* GRAB_BAND rows */
/* Colour grab (Ph): the next converted field as the LCD gets it (RGB565,
 * byte-swapped as sent), copied by the LCD task, dumped by the console. */
static uint16_t *s_cgrab;
static volatile uint8_t s_cgrab_state;   /* 0 idle, 1 requested, 2 copying, 3 ready */
static volatile unsigned s_cgrab_h;
static unsigned s_grab_band_rows;
static volatile int s_grab_band = -1;  /* band being captured, -1 idle */
static volatile bool s_grab_ready;
static uint32_t s_grab_rows_seen;

static struct {
    uint8_t *buf;
    uint32_t want, have, gaps;
    uint64_t next;
    volatile bool active, ready;
    uint32_t gap_at[16];
} s_cap;

static void capture_service(const video_feed_t *f, uint64_t head)
{
    if (!s_cap.active) return;
    const uint64_t oldest = head > f->ring_samples - 1024u ? head - (f->ring_samples - 1024u) : 0u;
    if (s_cap.next < oldest) {
        if (s_cap.have && s_cap.gaps < 16u) s_cap.gap_at[s_cap.gaps] = s_cap.have;
        if (s_cap.have) ++s_cap.gaps;
        s_cap.next = oldest;
    }
    /* Copy in short chunks and check afterwards that the producer has not
     * overwritten a chunk while it was copied (captures 15-18: the byte-wise
     * copy to PSRAM took longer than a ring lap; the overwritten stretches
     * looked like +-140-sample line jumps that were not in the stream). */
    (void)head;
    const uint32_t mask = f->ring_samples - 1u;
    while (s_cap.have < s_cap.want) {
        const uint64_t h = f->head();
        const uint64_t old = h > f->ring_samples - 2048u ? h - (f->ring_samples - 2048u) : 0u;
        if (s_cap.next < old) {
            if (s_cap.have && s_cap.gaps < 16u) s_cap.gap_at[s_cap.gaps] = s_cap.have;
            if (s_cap.have) ++s_cap.gaps;
            s_cap.next = h > f->ring_samples / 4u ? h - f->ring_samples / 4u : 0u;
        }
        if (s_cap.next >= h) break;
        uint64_t n = h - s_cap.next;
        if (n > 4096u) n = 4096u;
        if (n > s_cap.want - s_cap.have) n = s_cap.want - s_cap.have;
        const uint64_t a = s_cap.next;
        if (f->stride == 1u) {
            /* memcpy (the byte loop into PSRAM fell behind the ring: a gap
             * every ~60 k samples in capture colour1) */
            const uint32_t o = (uint32_t)(a & mask), first = (uint32_t)n <= mask + 1u - o ? (uint32_t)n : mask + 1u - o;
            memcpy(s_cap.buf + s_cap.have, f->ring + o, first);
            if (first < n) memcpy(s_cap.buf + s_cap.have + first, f->ring, (size_t)(n - first));
        } else {
            for (uint64_t i = 0; i < n; ++i) s_cap.buf[s_cap.have + i] = f->ring[(uint32_t)((a + i) & mask) * f->stride];
        }
        const uint64_t h2 = f->head();
        if (h2 > a + f->ring_samples - 512u) {
            /* possibly overwritten during the copy: drop it, record a gap */
            if (s_cap.have && s_cap.gaps < 16u) s_cap.gap_at[s_cap.gaps] = s_cap.have;
            if (s_cap.have) ++s_cap.gaps;
            s_cap.next = h2 > f->ring_samples / 4u ? h2 - f->ring_samples / 4u : 0u;
            continue;
        }
        s_cap.have += (uint32_t)n;
        s_cap.next = a + n;
    }
    if (s_cap.have >= s_cap.want) { s_cap.active = false; s_cap.ready = true; }
}

/* ---------------- LCD row path ---------------- */
/* Colour: per channel, index 256 + y + delta (delta -255..255 clamped by
 * the decoder, plus y 0..255) -> the channel's RGB565 bits, byte-swapped. */
static uint16_t *s_crgb;
/* Colour field buffers (PSRAM). Board run 58: colour rows cost ~19k cycles
 * against ~13k a video line leaves, and the decoder fell behind within each
 * drawn field. In colour mode the decoder only stores Y and chroma here;
 * the LCD task converts and sends the field during the next, undrawn one. */
#define FB_CELLS ((W + CVBS_CHROMA_CELL - 1u) / CVBS_CHROMA_CELL)
_Static_assert(W % 4u == 0u && CVBS_CHROMA_CELL == 8u, "send_field converts 4-px half cells, one word of luma each");
static uint8_t *s_fb_y[2];
static int16_t *s_fb_c[2];                 /* per row pair: FB_CELLS U/V pairs */
static uint8_t s_fb_cf[2][H];              /* row's chroma slot + 1 (0: none) */
/* The top s_fb_n rows of each field buffer live in internal RAM: a row
 * written to PSRAM costs ~6k cycles (cache line fills and write-backs over
 * the PSRAM bus, run 62), against a few hundred internally. Sized at
 * allocation from what internal RAM is free. */
static uint8_t *s_fb_yi[2];
static unsigned s_fb_n;
#define FB_INTERNAL_RESERVE 12288u         /* internal RAM left for the rest of the firmware */
static inline uint8_t *fb_y(unsigned b, unsigned r)
{
    return r < s_fb_n ? s_fb_yi[b] + (size_t)r * W : s_fb_y[b] + (size_t)r * W;
}
static volatile bool s_fb_busy[2];
static volatile uint8_t s_fb_fill;
static volatile bool s_fb_on;
static void make_colour_lut(void)
{
    /* One field memory under both buffer indices (run 70): only one field
     * parity is drawn, so the LCD task converts and sends a field during the
     * undrawn one (~7 ms CPU, ~10 ms SPI of 16.7) before the decoder writes
     * the next. A late conversion shows a few rows of the newer field, never
     * stale ones. Halving the memory doubles the rows in internal RAM. */
    if (!s_fb_y[0]) s_fb_y[0] = heap_caps_calloc((size_t)W * H, 1, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_fb_c[0]) s_fb_c[0] = heap_caps_calloc((size_t)(H / 2u) * FB_CELLS * 2u, sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_fb_y[0] || !s_fb_c[0]) { printf("COLOUR no PSRAM for the field buffers\n"); return; }
    s_fb_y[1] = s_fb_y[0];
    s_fb_c[1] = s_fb_c[0];

    if (s_crgb) return;
    s_crgb = heap_caps_malloc(3u * 768u * sizeof(uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s_crgb) { printf("COLOUR no memory for the RGB tables\n"); return; }
    for (int k = 0; k < 768; ++k) {
        const int v0 = k - 256;                       /* channel value before clamping */
        const int v = v0 < 0 ? 0 : v0 > 255 ? 255 : v0;
        const uint16_t r = (uint16_t)((v >> 3) << 11), g = (uint16_t)((v >> 2) << 5), b = (uint16_t)(v >> 3);
        s_crgb[k] = (uint16_t)((r >> 8) | (r << 8));
        s_crgb[768 + k] = (uint16_t)((g >> 8) | (g << 8));
        s_crgb[1536 + k] = (uint16_t)((b >> 8) | (b << 8));
    }
}

/* Colour setting: saturation/16 (0 off) and chroma row period, in NVS
 * (namespace "lcdport"). Default on, 16, every 2nd row. */
#define COLOUR_DEFAULT 16
#define CHROMA_EVERY_DEFAULT 2   /* run 69: sharper than 4, ~11 rows skipped/s */
static void colour_set(int k, int every)
{
    if (every > 0 && every <= 8) s_cfg.chroma_every = (uint8_t)every;
    if (!s_cfg.chroma_every) s_cfg.chroma_every = CHROMA_EVERY_DEFAULT;
    k = k < 0 ? 0 : k > 64 ? 64 : k;
    if (k) make_colour_lut();
    s_cfg.colour = s_crgb && s_fb_y[1] && s_fb_c[1] ? (uint8_t)k : 0u;
    s_fb_on = s_cfg.colour != 0;
}
static void colour_save(int k)
{
    k = k < 0 ? 0 : k > 64 ? 64 : k;
    nvs_handle_t h;
    if (nvs_open("lcdport", NVS_READWRITE, &h) != ESP_OK) return;
    /* the request, not the result: a board without PSRAM keeps asking */
    (void)nvs_set_u8(h, "colour", (uint8_t)k);
    (void)nvs_set_u8(h, "chroma_ev", s_cfg.chroma_every);
    (void)nvs_commit(h);
    nvs_close(h);
}
static void colour_load(void)
{
    uint8_t k = COLOUR_DEFAULT, every = CHROMA_EVERY_DEFAULT;
    nvs_handle_t h;
    if (nvs_open("lcdport", NVS_READONLY, &h) == ESP_OK) {
        (void)nvs_get_u8(h, "colour", &k);
        (void)nvs_get_u8(h, "chroma_ev", &every);
        nvs_close(h);
    }
    colour_set(k, every);
    printf("COLOUR boot %u (saturation %u/16, chroma every %u rows%s)\n", s_cfg.colour, s_cfg.colour,
           s_cfg.chroma_every, k && !s_cfg.colour ? "; no PSRAM: gray" : "");
}

/* After boot (the receiver allocates its tasks after the video starts):
 * take what internal RAM is left for the top rows of the field buffers.
 * Takes effect at a field boundary (on_field), dropping that one field. */
static volatile unsigned s_fb_n_next;
static void fb_internal_alloc(void)
{
    static bool tried;
    if (tried || !s_fb_on) return;
    tried = true;
    const size_t fr = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const size_t lg = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t n = fr > FB_INTERNAL_RESERVE ? (fr - FB_INTERNAL_RESERVE) / W : 0u;   /* one shared field */
    if (n > lg / W) n = lg / W;
    if (n > H) n = H;
    if (n >= 8u) {
        s_fb_yi[0] = s_fb_yi[1] = heap_caps_malloc(n * W, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_fb_yi[0]) n = 0;
    } else {
        n = 0;
    }
    s_fb_n_next = (unsigned)n;
    printf("COLOUR field buffer: top %u rows internal (free %u, largest %u), rest PSRAM\n", (unsigned)n,
           (unsigned)fr, (unsigned)lg);
}

static void make_lut(void)
{
    for (unsigned g = 0; g < 256u; ++g) {
        const uint16_t c = (uint16_t)(((g >> 3) << 11) | ((g >> 2) << 5) | (g >> 3));
        s_lut[g] = (uint16_t)((c >> 8) | (c << 8));
    }
}

/* LCD sender task. esp_lcd's tx_color acquires the SPI bus for every call,
 * which waits until the previous block has gone out (~300 us for 4 rows at
 * 60 MHz): done in the video task, every drawn row cost ~70 us, more than a
 * video line, and the decoder lost ~140 lines per drawn field (board runs
 * 24/25). The video task now only queues windows and blocks; this task does
 * the waiting. A full queue or a busy block drops rows, never video lines. */
typedef struct { uint8_t kind, blk; uint16_t y, h; uint32_t bytes; } lcd_item_t;
enum { LCD_ITEM_WINDOW, LCD_ITEM_DATA, LCD_ITEM_FIELD };
static QueueHandle_t s_lcdq;
static volatile uint32_t s_items_in, s_items_done;
static volatile bool s_blk_pending[BLOCKS];

static IRAM_ATTR bool block_free(unsigned b)
{
    return !s_blk_pending[b] && (int32_t)(lcd_blocks_done() - s_ticket[b]) >= 0;
}

static bool queue_idle(void)
{
    if (s_items_in != s_items_done) return false;
    for (unsigned b = 0; b < BLOCKS; ++b)
        if (!block_free(b)) return false;
    return true;
}

static bool lcd_push(const lcd_item_t *it)
{
    if (!s_lcdq) return false;
    ++s_items_in;
    if (xQueueSend(s_lcdq, it, 0) != pdTRUE) { --s_items_in; return false; }
    return true;
}

/* Convert colour field buffer b to RGB565 and send it (LCD task). */
/* LCD conversion profile (wall cycles: the video task preempts the
 * conversion, so the minimum is the clean cost and avg - min the preemption) */
/* Demo mode (Pz, or -DC5VRX_DEMO=1 at boot): cycles 6 looks of the port's
 * history, s_demo_period_s each, labelled in the OSD. The early looks'
 * glitches are re-enacted in the LCD conversion (tears, roll, doubled lines;
 * block colour, hue flicker per row pair, colour dying lower down) or by the
 * decoder settings of the time (2-sample luma, chroma every 4 rows, no comb):
 * the real early bugs (DMA priority, AHB) could black the panel out. */
#ifndef C5VRX_DEMO
#define C5VRX_DEMO 0
#endif
static volatile bool s_demo = C5VRX_DEMO;
static volatile uint8_t s_demo_stage;      /* 1..4 while on, 0 off */
static unsigned s_demo_period_s = 5u;
#define DEMO_STAGES 6u
static const char *const k_demo_label[DEMO_STAGES + 1u] = {"", "1/6 GREY TORN", "2/6 GREY STABLE", "3/6 GREY CLEAN",
                                                           "4/6 COLOUR HUE", "5/6 COLOUR BLOCK", "6/6 COLOUR NOW"};
static uint32_t demo_rand(void)
{
    static uint32_t x = 0x2545f491u;
    x ^= x << 13; x ^= x >> 17; x ^= x << 5;
    return x;
}
static unsigned demo_rng(unsigned n) { return n ? demo_rand() % n : 0u; }

static uint32_t s_lcv_min = UINT32_MAX, s_lcv_n, s_lq_min = UINT32_MAX, s_lq_n, s_lw_n;
static uint64_t s_lcv_sum, s_lq_sum, s_lw_sum;

static void send_field(unsigned b)
{
    /* Convert below the video task's priority: the conversion is ~20 % of
     * the CPU and must not take line time from the decoder in a drawn field
     * (run 62: rows skipped while the LCD task ran at 6). It runs in the
     * decoder's idle time, mostly the undrawn field; a late field only costs
     * a dropped frame (the other buffer stays busy), not decoder time. */
    const UBaseType_t prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, 4);
    const unsigned h = s_h;
    (void)lcd_window(0, s_y0, W, (uint16_t)h);
    const uint16_t *tr0 = s_crgb + 256, *tg0 = s_crgb + 768 + 256, *tb0 = s_crgb + 1536 + 256;
    unsigned k = 0;
    /* demo: this field's glitches */
    const unsigned ds = s_demo ? s_demo_stage : 0u;
    static unsigned roll_left, roll_off;
    unsigned tear_a = 0, tear_b = 0, dup_a = 0, dup_b = 0, climit = h;
    int tear_dx = 0;
    if (ds == 1u) {
        if (roll_left) { --roll_left; roll_off = (roll_off + h / 12u) % h; if (!roll_left) roll_off = 0; }
        else if (!demo_rng(45)) roll_left = 14u;
        if (demo_rng(3)) {
            tear_a = demo_rng(h); tear_b = tear_a + 6u + demo_rng(50);
            tear_dx = (int)(12u + demo_rng(90)) * (demo_rng(2) ? 1 : -1);
        }
        if (!demo_rng(3)) { dup_a = demo_rng(h); dup_b = dup_a + 20u + demo_rng(60); }
    } else if (ds == 4u) {
        climit = h * (35u + demo_rng(55)) / 100u;     /* colour holds only this far down */
        if (!demo_rng(6)) { tear_a = demo_rng(h); tear_b = tear_a + 4u + demo_rng(20); tear_dx = (int)(8u + demo_rng(40)); }
    } else {
        roll_left = 0; roll_off = 0;
    }
    /* stage 4 hue errors: cos, sin x256 of 40..80 deg around the 60 deg of the
     * first colour test (red as yellow, blue as purple) */
    static const int16_t k_rot[7][2] = {{196, 165}, {165, 196}, {128, 222}, {128, 222}, {128, 222}, {88, 241}, {44, 252}};
    const bool demo_grey = ds >= 1u && ds <= 3u, demo_flat = ds == 4u || ds == 5u;
    const bool cgrab = s_cgrab_state == 1u && s_cgrab;
    if (cgrab) s_cgrab_state = 2u;
    for (unsigned r0 = 0; r0 < h; r0 += BLOCK_ROWS) {
        const unsigned n = h - r0 < BLOCK_ROWS ? h - r0 : BLOCK_ROWS;
        { const uint32_t w0 = lcd_cycles(); lcd_wait_done(s_ticket[k]); s_lw_sum += lcd_cycles() - w0; ++s_lw_n; }
        for (unsigned r = r0; r < r0 + n; ++r) {
            const uint32_t rc0 = lcd_cycles();
            unsigned sr = r;   /* demo: the source row (roll, doubled lines) */
            int dx = 0;        /* demo: horizontal tear */
            const bool osd_row = s_osd && r < OSD_Y + OSD_ROWS;
            if (ds && !osd_row) {
                if (roll_off) { sr = (r + roll_off) % h; if (s_osd && sr < OSD_Y + OSD_ROWS) sr += OSD_Y + OSD_ROWS; if (sr >= h) sr = h - 1u; }
                if (r >= dup_a && r < dup_b && sr > 0u) sr &= ~1u;
                if (r >= tear_a && r < tear_b) dx = tear_dx;
            }
            const uint8_t *y = fb_y(b, sr);
            uint16_t *dst = s_block[k] + (r - r0) * W;
            if (!s_fb_cf[b][sr] || demo_grey || (ds == 4u && r >= climit && !osd_row)) {
                if (!dx) {
                    for (unsigned i = 0; i < W; ++i) dst[i] = s_lut[y[i]];
                } else {
                    const unsigned o = (unsigned)((dx % (int)W) + (int)W) % W;
                    for (unsigned i = 0; i < W; ++i) dst[i] = s_lut[y[(i + o) % W]];
                }
                continue;
            }
            /* Run 70: flat U/V per 8-px cell and per row pair showed as colour
             * blocks. Interpolated here (LCD task, below the decoder): the
             * second row of a pair averages its chroma with the next pair's,
             * and each half cell weighs 3:1 towards its neighbour cell. */
            const uint8_t sl = s_fb_cf[b][sr];
            uint8_t sl2 = sl;
            if (!demo_flat && sr > 0 && s_fb_cf[b][sr - 1u] == sl && sr + 1u < h && s_fb_cf[b][sr + 1u]) sl2 = s_fb_cf[b][sr + 1u];
            /* demo stage 4: a hue error per row pair, flickering per field */
            static const int16_t k_none[2] = {256, 0};
            const int16_t *rot = k_none;
            if (ds == 4u) {
                static uint8_t last_sl, pick;
                if (sl != last_sl) { last_sl = sl; pick = (uint8_t)demo_rng(7); }
                rot = k_rot[pick];
            }
            const int16_t *c = s_fb_c[b] + (size_t)(sl - 1u) * FB_CELLS * 2u;
            const int16_t *c2 = s_fb_c[b] + (size_t)(sl2 - 1u) * FB_CELLS * 2u;
            /* Colour deltas once per cell (linear in U/V, so the half cells
             * interpolate the deltas); 4 pixels a half cell = one 32-bit luma
             * load and two 32-bit stores (run 71: the per-half-cell version
             * took the LCD task from 19 % to 29 % and ran into the next field). */
            int ddr[FB_CELLS], ddg[FB_CELLS], ddb[FB_CELLS];
            for (unsigned j = 0; j < FB_CELLS; ++j) {
                int u = (c[2 * j] + c2[2 * j]) >> 1, v = (c[2 * j + 1] + c2[2 * j + 1]) >> 1;
                if (rot[1]) { const int ur = (u * rot[0] - v * rot[1]) >> 8; v = (u * rot[1] + v * rot[0]) >> 8; u = ur; }
                ddr[j] = (1167 * v) >> 10;
                ddg[j] = -((404 * u + 595 * v) >> 10);
                ddb[j] = (2081 * u) >> 10;
            }
            const uint32_t *y4 = (const uint32_t *)y;
            uint32_t *d2 = (uint32_t *)dst;
            for (unsigned hc = 0; hc < W / 4u; ++hc) {   /* W 284: the last cell is one half */
                {
                    const unsigned j = hc >> 1, half = hc & 1u;
                    const unsigned jn = demo_flat ? j : half ? (j + 1u < FB_CELLS ? j + 1u : j) : (j ? j - 1u : 0u);   /* demo 4-5: flat cells */
                    /* clamped to -256..255: 256 + delta + y stays inside 0..767 */
                    int dr = (3 * ddr[j] + ddr[jn]) >> 2, dg = (3 * ddg[j] + ddg[jn]) >> 2, db = (3 * ddb[j] + ddb[jn]) >> 2;
                    dr = dr < -256 ? -256 : dr > 255 ? 255 : dr;
                    dg = dg < -256 ? -256 : dg > 255 ? 255 : dg;
                    db = db < -256 ? -256 : db > 255 ? 255 : db;
                    const uint16_t *tr = tr0 + dr, *tg = tg0 + dg, *tb = tb0 + db;
                    const uint32_t q = y4[hc];
                    const unsigned a0 = q & 255u, a1 = (q >> 8) & 255u, a2 = (q >> 16) & 255u, a3 = q >> 24;
                    d2[2u * hc] = (uint32_t)(tr[a0] | tg[a0] | tb[a0]) | (uint32_t)(tr[a1] | tg[a1] | tb[a1]) << 16;
                    d2[2u * hc + 1u] = (uint32_t)(tr[a2] | tg[a2] | tb[a2]) | (uint32_t)(tr[a3] | tg[a3] | tb[a3]) << 16;
                }
            }
            const uint32_t rc = lcd_cycles() - rc0;
            if (rc < s_lcv_min) s_lcv_min = rc;
            s_lcv_sum += rc; ++s_lcv_n;
        }
        if (cgrab) memcpy(s_cgrab + (size_t)r0 * W, s_block[k], n * W * 2u);
        const uint32_t q0 = lcd_cycles();
        const uint32_t t = lcd_queue(s_block[k], n * W * 2u);
        { const uint32_t qc = lcd_cycles() - q0; if (qc < s_lq_min) s_lq_min = qc; s_lq_sum += qc; ++s_lq_n; }
        if (t) s_ticket[k] = t;
        k = (k + 1u) % BLOCKS;
    }
    if (cgrab) { s_cgrab_h = h; s_cgrab_state = 3u; }
    s_fb_busy[b] = false;
    vTaskPrioritySet(NULL, prio);
}

static void lcd_task(void *arg)
{
    (void)arg;
    lcd_item_t it;
    for (;;) {
        if (xQueueReceive(s_lcdq, &it, portMAX_DELAY) != pdTRUE) continue;
        if (it.kind == LCD_ITEM_FIELD) {
            send_field(it.blk);
        } else if (it.kind == LCD_ITEM_WINDOW) {
            /* (The 2 s lcd_refresh() of run 42 is gone: it did not cure the
             * black panel, and its 6 ms pause stalled the decoder behind it,
             * run 47: a burst of missed syncs and a relock every ~2 s.) */
            (void)lcd_window(0, it.y, W, it.h);
        } else {
            const uint32_t t = lcd_queue(s_block[it.blk], it.bytes);
            if (t) s_ticket[it.blk] = t;
            s_blk_pending[it.blk] = false;
        }
        ++s_items_done;
    }
}

static IRAM_ATTR void flush_block(void)
{
    if (!s_rows_in_block) return;
    s_blk_pending[s_cur] = true;
    const lcd_item_t it = {.kind = LCD_ITEM_DATA, .blk = (uint8_t)s_cur, .bytes = s_rows_in_block * W * 2u};
    if (!lcd_push(&it)) {
        s_blk_pending[s_cur] = false;
        ++s_st.drops;
        s_next_row = NO_ROW;   /* the window lost its rows: reopen */
    }
    s_cur = (s_cur + 1u) % BLOCKS;
    s_rows_in_block = 0;
}

static volatile bool s_ui_active;

static IRAM_ATTR void fb_row(uint16_t row, const uint8_t *px, uint16_t width)
{
    const unsigned b = s_fb_fill;
    if (s_fb_busy[b] || row >= H) { ++s_st.drops; return; }
    uint8_t *y = fb_y(b, row);
    memcpy(y, px, width);
    unsigned cells;
    const int16_t *c = cvbs_row_chroma(s_dec, &cells);
    const bool osd = s_osd && row >= OSD_Y && row < OSD_Y + OSD_ROWS;
    if (osd) osd_row(y, row);
    if (c && !osd) {
        /* copy only when the decoder computed it for this row (every Nth
         * row), into that row pair's slot; the rows reusing it point there */
        static uint8_t slot;
        if (cvbs_row_chroma_row(s_dec) == row || !slot) {
            slot = (uint8_t)(row / 2u + 1u);
            memcpy(s_fb_c[b] + (size_t)(slot - 1u) * FB_CELLS * 2u, c, (cells < FB_CELLS ? cells : FB_CELLS) * 2u * sizeof(int16_t));
        }
        s_fb_cf[b][row] = slot;
    } else {
        s_fb_cf[b][row] = 0;
    }
}

static IRAM_ATTR void on_row(void *ctx, uint16_t row, const uint8_t *px, uint16_t width)
{
    (void)ctx;
    ++s_st.rows;
    if (s_ui_active || !lcd_ready() || esp_timer_get_time() < s_pause_until) return;
    if (s_fb_on) { fb_row(row, px, width); return; }
    if (row != s_next_row) {
        flush_block();
        /* The window is opened by the LCD task, in order with the blocks. */
        const lcd_item_t it = {.kind = LCD_ITEM_WINDOW, .y = (uint16_t)(s_y0 + row), .h = (uint16_t)(s_h - row)};
        if (!lcd_push(&it)) {
            ++s_st.drops;
            s_next_row = NO_ROW;
            return;
        }
        s_next_row = row;
    }
    if (s_rows_in_block == 0 && !block_free(s_cur)) {
        /* The block is still being sent: drop, and reopen the window later. */
        ++s_st.drops;
        s_next_row = NO_ROW;
        return;
    }
    const uint8_t *src = px;
    if (s_osd && row >= OSD_Y && row < OSD_Y + OSD_ROWS) {
        memcpy(s_row_copy, px, width);
        osd_row(s_row_copy, row);
        src = s_row_copy;
    }
    uint16_t *dst = s_block[s_cur] + s_rows_in_block * W;
    for (unsigned i = 0; i < width; ++i) dst[i] = s_lut[src[i]];
    if (s_grab_band >= 0) {
        const unsigned b0 = (unsigned)s_grab_band * s_grab_band_rows;
        if (row >= b0 && row < b0 + s_grab_band_rows) {
            memcpy(s_grab + (row - b0) * W, src, width);
            ++s_grab_rows_seen;
        }
    }
    ++s_rows_in_block;
    s_next_row = (uint16_t)(row + 1u);
    if (s_rows_in_block == BLOCK_ROWS || row + 1u == s_h) flush_block();
}

static int64_t s_last_drawn_us;

static void on_field(void *ctx, const cvbs_field_info_t *f)
{
    (void)ctx;
    ++s_st.fields;
    s_st.found += f->syncs_found;
    s_st.missed += f->syncs_missed;
    s_st.lost += f->lines_lost;
    s_st.last = *f;
    if (s_fb_n_next && s_fb_n_next != s_fb_n && !s_fb_busy[0] && !s_fb_busy[1]) {
        s_fb_n = s_fb_n_next;      /* this field was written with the old split: not sent */
    } else if (f->rows_out && s_fb_on) {
        const unsigned b = s_fb_fill;
        if (!s_fb_busy[b]) {
            s_fb_busy[b] = true;
            const lcd_item_t it = {.kind = LCD_ITEM_FIELD, .blk = (uint8_t)b};
            if (lcd_push(&it)) s_fb_fill = (uint8_t)(b ^ 1u);
            else s_fb_busy[b] = false;
        }
    }
    if (f->rows_out) {
        if (!s_fb_on) flush_block();
        ++s_st.drawn;
        s_last_drawn_us = esp_timer_get_time();
        if (s_grab_band >= 0) {
            if (s_grab_rows_seen >= s_grab_band_rows) s_grab_ready = true;
            s_grab_rows_seen = 0;
        }
    }
    s_next_row = NO_ROW;
}

/* ---------------- menu / status screens ---------------- */
/* menu.c: the current UI rows (384 x 56 logical pixels as DAC codes). */
const uint8_t *menu_ui_rows(void);
extern volatile bool s_menu_active;

static void draw_ui(void)
{
    const uint8_t *ui = menu_ui_rows();
    if (!ui || !queue_idle()) return;
    /* 56 rows x 4 = 224 LCD rows, centred; 384 columns scaled to 284. */
    const unsigned y0 = (H - MENU_UI_LINES * 4u) / 2u;
    if (lcd_window(0, (uint16_t)y0, W, MENU_UI_LINES * 4u) != ESP_OK) return;
    for (unsigned r = 0; r < MENU_UI_LINES; ++r) {
        /* wait BEFORE writing: the block may still be on its way out
         * (run 29: rows repeated on the start screen) */
        while (!block_free(s_cur)) vTaskDelay(1);
        uint16_t *dst = s_block[s_cur];
        for (unsigned x = 0; x < W; ++x) {
            const unsigned col = x * MENU_UI_WIDTH / W;
            const unsigned sample = col * MENU_UI_X_SCALE_NUM / MENU_UI_X_SCALE_DEN + 2u;
            const int code = ui[r * MENU_UI_BYTES + (sample < MENU_UI_BYTES ? sample : MENU_UI_BYTES - 1u)];
            int g = (code - 20) * 255 / 40;   /* black 20 .. white 60 */
            dst[x] = s_lut[g < 0 ? 0 : g > 255 ? 255 : g];
        }
        for (unsigned k = 1; k < 4u; ++k) memcpy(dst + k * W, dst, W * 2u);
        s_rows_in_block = 4u;
        flush_block();
    }
}

static void ui_service(void)
{
    static int64_t next;
    const bool want = s_menu_active;
    if (want != s_ui_active) {
        s_ui_active = want;
        if (want) { (void)lcd_fill(0, 0, W, H, 0x0000); next = 0; }
        else { s_bars = true; s_next_row = NO_ROW; }
    }
    if (!s_ui_active) return;
    const int64_t now = esp_timer_get_time();
    if (now < next) return;
    next = now + 100000;
    draw_ui();
}

/* ---------------- task ---------------- */
/* Demo: the decoder settings of each stage, the real settings back when it ends. */
static void demo_service(void)
{
    static int64_t t0;
    static bool was;
    static cvbs_filter_t filt;
    static uint8_t every, smooth;
    if (!s_demo) {
        if (was) {
            was = false; s_demo_stage = 0;
            s_cfg.filter = filt; s_cfg.chroma_every = every; s_cfg.chroma_smooth = smooth;
            s_reconfig = true;
            printf("DEMO off (settings restored)\n");
        }
        return;
    }
    const int64_t now = esp_timer_get_time();
    if (!was) {
        was = true; t0 = now;
        filt = s_cfg.filter; every = s_cfg.chroma_every; smooth = s_cfg.chroma_smooth;
    }
    const uint8_t st = (uint8_t)(1u + (unsigned)((now - t0) / ((int64_t)s_demo_period_s * 1000000)) % DEMO_STAGES);
    if (st == s_demo_stage) return;
    s_demo_stage = st;
    s_cfg.filter = st <= 2u ? CVBS_FILTER_LINEAR : filt;
    s_cfg.chroma_every = st == 4u || st == 5u ? 4u : every;
    s_cfg.chroma_smooth = st == 4u || st == 5u ? 0u : smooth;
    s_reconfig = true;
    snprintf(s_osd_text, sizeof(s_osd_text), "%s", k_demo_label[st]);
    printf("DEMO stage %u %s\n", st, k_demo_label[st]);
}

static void apply_geometry(void)
{
    s_h = s_letterbox ? LETTERBOX_H : H;
    s_y0 = (uint16_t)((H - s_h) / 2u);
    s_cfg.height = s_h;
    if (s_dec) cvbs_reconfigure(s_dec, &s_cfg);
    s_bars = true;
}

static uint64_t s_cyc[3];
static unsigned cyc_pct(uint64_t *last, uint64_t now)
{
    const uint64_t dlt = now - *last;
    *last = now;
    return (unsigned)(dlt * 100u / esp_clk_cpu_freq());
}

static void stats_service(void)
{
    static int64_t next;
    const int64_t now = esp_timer_get_time();
    if (!next) next = now + 1000000;
    if (now < next) return;
    next += 1000000;
    const cvbs_stats_t *t = cvbs_stats(s_dec);
    s_fps = s_st.drawn;
    const uint32_t lines = s_st.found + s_st.missed;
    const unsigned cpu = (unsigned)(s_st.cycles * 100u / esp_clk_cpu_freq());
    /* busy: the whole video task (decoder, LCD queueing, synthetic source). */
    const unsigned busy = s_st.wait_us >= 1000000u ? 0u : (unsigned)((1000000u - s_st.wait_us) / 10000u);
    /* Input sample rate seen by the decoder (20000 ksps when the stream is
     * real time; more = repeated data, less = lost data). */
    static uint64_t last_head;
    const video_feed_t *vf = feed();
    const uint64_t now_head = vf && vf->head ? vf->head() : 0u;
    const uint64_t in_rate = now_head >= last_head ? now_head - last_head : 0u;
    last_head = now_head;
    static const char *const lock_name[] = {"NONE", "LOCKING", "LOCKED"};
    /* per emitted row / per chroma computation, this interval */
    static uint64_t l_emit, l_cb, l_ch; static uint32_t l_rows, l_nch;
    const uint32_t drows = t->n_rows - l_rows, dnch = t->n_chroma - l_nch;
    const uint64_t row_cyc = drows ? (t->cyc_emit - l_emit) / drows : 0u, rowcb_cyc = drows ? (t->cyc_rowcb - l_cb) / drows : 0u;
    const uint64_t chroma_cyc = dnch ? (t->cyc_chroma - l_ch) / dnch : 0u;
    l_emit = t->cyc_emit; l_cb = t->cyc_rowcb; l_ch = t->cyc_chroma; l_rows = t->n_rows; l_nch = t->n_chroma;
    const cvbs_lock_t lk = cvbs_lock_state(s_dec);
    if (s_stats_on)
        printf("VSTAT src=%s fps=%lu fields=%lu lock=%s std=%s vlock=%u sync=%lu.%lu%% missed=%lu lost=%lu relocks=%lu "
               "cpu=%u%% busy=%u%% yields=%lu spi_mhz=%lu max_us=%lu lcd_drop=%lu tip=%u blank=%u jit=%d.%02d period=%lu.%02lu synth_stall=%lu "
               "cyc_acq=%u%% cyc_edge=%u%% cyc_emit=%u%% row_cyc=%lu rowcb_cyc=%lu chroma_cyc=%lu rows_skipped=%lu rephase=%lu relock_miss=%lu relock_lap=%lu locking_fail=%lu in_ksps=%lu holes=%lu holes_dropped=%lu\n",
               s_src == VIDEO_SRC_SYNTH ? "SYNTH" : "DEMOD", (unsigned long)s_st.drawn, (unsigned long)s_st.fields,
               lock_name[lk], cvbs_standard(s_dec) == CVBS_STD_NTSC ? "NTSC" : "PAL", s_st.last.vlocked,
               (unsigned long)(lines ? s_st.found * 100u / lines : 0u), (unsigned long)(lines ? s_st.found * 1000u / lines % 10u : 0u),
               (unsigned long)s_st.missed, (unsigned long)s_st.lost, (unsigned long)t->relocks, cpu, busy, (unsigned long)s_st.yields,
               (unsigned long)(lcd_settings()->spi_hz / 1000000u),
               (unsigned long)s_st.max_us, (unsigned long)s_st.drops, s_st.last.tip, s_st.last.blank,
               s_st.last.jitter_q8 / 256, (s_st.last.jitter_q8 % 256) * 100 / 256,
               (unsigned long)(s_st.last.period_q16 >> 16), (unsigned long)((s_st.last.period_q16 & 0xffffu) * 100u >> 16),
               (unsigned long)s_synth_stalls, cyc_pct(&s_cyc[0], t->cyc_acq), cyc_pct(&s_cyc[1], t->cyc_edge),
               cyc_pct(&s_cyc[2], t->cyc_emit), (unsigned long)row_cyc, (unsigned long)rowcb_cyc, (unsigned long)chroma_cyc,
               (unsigned long)t->rows_skipped, (unsigned long)t->rephase, (unsigned long)t->relock_miss, (unsigned long)t->relock_lap,
               (unsigned long)t->locking_fail, (unsigned long)(in_rate / 1000u), (unsigned long)t->holes,
               (unsigned long)t->holes_dropped);
    if (s_stats_on && s_lcv_n)
        printf("LCDCONV rows=%lu row_min=%lu row_avg=%lu queue_min=%lu queue_avg=%lu blocks=%lu wait_avg=%lu (cycles; colour rows)\n",
               (unsigned long)s_lcv_n, (unsigned long)s_lcv_min, (unsigned long)(s_lcv_sum / s_lcv_n),
               (unsigned long)s_lq_min, (unsigned long)(s_lq_n ? s_lq_sum / s_lq_n : 0u), (unsigned long)s_lq_n,
               (unsigned long)(s_lw_n ? s_lw_sum / s_lw_n : 0u));
    s_lcv_min = s_lq_min = UINT32_MAX; s_lcv_n = s_lq_n = s_lw_n = 0; s_lcv_sum = s_lq_sum = s_lw_sum = 0;
    /* OSD: channel, lock, sync %, fps */
    const fpv_channel_t *ch = s_src == VIDEO_SRC_SYNTH ? NULL : rf_channel();
    /* OSD: channel, lock, sync %, input level in dBm + the RSSI bars */
    const rx_level_t lv = receiver_level();
    /* The level is valid only with >= 50 unclipped probes in its second
     * (rx_level.h). Run 77: the bars fell to 0 with a good picture. Mostly
     * clipped probes = a strong carrier: all bars, "MAX". Otherwise invalid:
     * hold the last reading for 3 s. */
    static char dbm[12] = "--";
    static unsigned bars;
    static int64_t valid_us;
    const int64_t now_us = esp_timer_get_time();
    if (s_src == VIDEO_SRC_DEMOD && lv.valid) {
        const int d = lv.input_dbm_x10 / 10;
        snprintf(dbm, sizeof(dbm), "%d", d);
        const int c = d < OSD_DBM_MIN ? OSD_DBM_MIN : d > OSD_DBM_MAX ? OSD_DBM_MAX : d;
        bars = (unsigned)((c - OSD_DBM_MIN) * (int)OSD_BARS + (OSD_DBM_MAX - OSD_DBM_MIN) / 2) / (unsigned)(OSD_DBM_MAX - OSD_DBM_MIN);
        if (!bars && lv.above_noise) bars = 1;
        valid_us = now_us;
    } else if (s_src == VIDEO_SRC_DEMOD && lv.clipped_pm >= 500u) {
        snprintf(dbm, sizeof(dbm), "MAX");
        bars = OSD_BARS;
        valid_us = now_us;
    } else if (now_us - valid_us > 3000000) {
        snprintf(dbm, sizeof(dbm), "--");
        bars = 0;
    }
    s_osd_bars = (uint8_t)bars;
    if (s_demo && s_demo_stage) snprintf(s_osd_text, sizeof(s_osd_text), "%s", k_demo_label[s_demo_stage]);
    else snprintf(s_osd_text, sizeof(s_osd_text), "%s %s %lu%% %s", ch ? ch->name : "SYN",
             lk == CVBS_LOCKED ? (s_st.last.vlocked ? "LOCK" : "HLOCK") : "NOSYNC",
             (unsigned long)(lines ? s_st.found * 100u / lines : 0u), dbm);
    memset(&s_st, 0, sizeof(s_st));
}

/* No picture for 0.5 s: a dark screen with the status line, redrawn every
 * 0.5 s, so a lost signal never looks like a frozen picture. */
static void no_signal_service(void)
{
    static int64_t last;
    const int64_t now = esp_timer_get_time();
    if (now - s_last_drawn_us < 500000 || now - last < 500000 || s_ui_active || now < s_pause_until ||
        !lcd_ready() || !queue_idle())
        return;
    last = now;
    flush_block();
    if (lcd_window(0, (uint16_t)s_y0, W, (uint16_t)s_h) != ESP_OK) return;
    uint8_t g[W];
    for (unsigned r = 0; r < s_h; r += BLOCK_ROWS) {
        while (!block_free(s_cur)) vTaskDelay(1);
        uint16_t *dst = s_block[s_cur];
        const unsigned n = s_h - r < BLOCK_ROWS ? s_h - r : BLOCK_ROWS;
        for (unsigned k = 0; k < n; ++k) {
            memset(g, 24, W);
            if (s_osd) osd_row(g, r + k);
            for (unsigned i = 0; i < W; ++i) dst[k * W + i] = s_lut[g[i]];
        }
        s_rows_in_block = n;
        flush_block();
    }
    s_next_row = NO_ROW;
}

/* Dispatched from the timer interrupt (ESP_TIMER_ISR): run 68 spent 8.8 %
 * of the CPU in the esp_timer task, two context switches per 200 us tick.
 * Paces the loopback independent of how busy the video task is, also
 * during flash writes (everything it calls is in IRAM). */
static IRAM_ATTR void tick(void *arg)
{
    (void)arg;
    BaseType_t woken = pdFALSE;
    if (s_src == VIDEO_SRC_DEMOD) {
        transport_demod_service();
        static uint32_t acc;   /* drive the gain tasks every ~500 us */
        acc += s_tick_us;
        if (acc >= RECEIVER_TICK_EVERY_US) {
            acc -= RECEIVER_TICK_EVERY_US;
            if (acc > RECEIVER_TICK_EVERY_US) acc = 0;
            receiver_tick_from_isr(&woken);
        }
    }
    if (s_task) vTaskNotifyGiveFromISR(s_task, &woken);
    if (woken) esp_timer_isr_dispatch_need_yield();
}

/* AHB at 48 MHz (240 / 5) instead of ESP-IDF's 40 (the chip's limit is 48).
 * The radio RX DMA, the demod loopback, the BitScrambler and the LCD DMA share
 * the AHB: at 40 MHz the loopback ran 7-8 of 9 input nodes behind in ~45 %
 * of service calls and lapped ~25 times a minute; at 48 it stayed within 2 nodes
 * 98.5 % of the time, ~6 re-phases a minute (board run 75). Every peripheral
 * this firmware uses has its own clock source. Applied once the receiver
 * runs, as tested; Pb 6 returns to 40 MHz until the next boot. */
static void ahb_set(unsigned div)
{
    extern void transport_lb_lag_reset(void);
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    clk_ll_ahb_set_divider(div);
    clk_ll_bus_update();
    portEXIT_CRITICAL(&mux);
    transport_lb_lag_reset();
    printf("AHB div=%u ahb_mhz=%u (Pb <5|6>; boot default 5 = 48 MHz after 12 s; lag histogram reset)\n", div, 240u / div);
}

static void video_task(void *arg)
{
    (void)arg;
    int64_t run_since = esp_timer_get_time();
    /* watched instead of IDLE (sdkconfig.defaults.sensairshuttle) */
    const bool wdt = esp_task_wdt_add(NULL) == ESP_OK;
    for (;;) {
        if (wdt) (void)esp_task_wdt_reset();
        if (esp_timer_get_time() > 12000000) {
            fb_internal_alloc();   /* after the receiver's boot allocations */
            static bool ahb_done;
            if (!ahb_done) { ahb_done = true; if (s_src == VIDEO_SRC_DEMOD) ahb_set(5u); }
        }
        /* Never hog the CPU: at priority 4 the receiver's control and gain
         * tasks only run when this task blocks. When it has not blocked for
         * 3 ms (a source or a search faster than the decoder), sleep one
         * loopback tick so they get time. Counted as yields. */
        /* Run 67: with this yield unconditional every 3 ms, a decoder that
         * fell slightly behind never blocked again, yielded ~80 times a
         * second and stayed behind for 10-15 s (~500 rows skipped/s, against
         * ~30 when caught up). So: no yield while it is catching up (backlog
         * over 1/8 ring, ~0.4 ms), unless it has not blocked for 12 ms (a
         * field's drawn part; the undrawn field leaves the lower tasks time). */
        int64_t now = esp_timer_get_time();
        const int64_t unblocked = now - run_since;
        if (unblocked > 3000) {
            const video_feed_t *yf = s_dec ? feed() : NULL;
            uint64_t backlog = 0u;
            if (yf && yf->ring == s_attached) {
                const uint64_t h = yf->head(), c = cvbs_consumed(s_dec);
                backlog = h > c ? h - c : 0u;
            }
            if (unblocked > 12000 || !yf || backlog < yf->ring_samples / 8u) {
                ++s_st.yields;
                /* one loopback tick (~200 us), not a 1 ms RTOS tick */
                (void)ulTaskNotifyTake(pdTRUE, 0);
                (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
                run_since = esp_timer_get_time();
            }
        }
        const int64_t w0 = esp_timer_get_time();
        if (ulTaskNotifyTake(pdTRUE, 0) == 0) {
            ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
            run_since = esp_timer_get_time();
        }
        s_st.wait_us += (uint32_t)(esp_timer_get_time() - w0);
        if (s_reinit) {
            s_reinit = false;
            lcd_settings_t ls = *lcd_settings();
            if (s_reinit_hz) ls.spi_hz = s_reinit_hz;
            while (!queue_idle()) vTaskDelay(1);
            (void)lcd_init(&ls);
            s_bars = true;
            s_next_row = NO_ROW;
        }
        if (s_apply_req && queue_idle()) {
            s_apply_req = false;
            (void)lcd_apply(&s_apply_set);
            s_next_row = NO_ROW;
            printf("LCD madctl=0x%02x off=%u,%u invert=%u\n", lcd_settings()->madctl, lcd_settings()->x_off,
                   lcd_settings()->y_off, lcd_settings()->invert);
        }
        if (s_test_req && queue_idle()) {
            s_test_req = false;
            s_pause_until = esp_timer_get_time() + 5000000;
            (void)lcd_test_pattern();
            s_bars = true;          /* redraw the letterbox bars afterwards */
            s_next_row = NO_ROW;
            printf("LCD test pattern: white 1-px frame, red TL, green TR, blue BL, white centre (5 s)\n");
        }
        demo_service();
        if (s_reconfig) { s_reconfig = false; apply_geometry(); }
        if (s_bars && !s_ui_active && queue_idle()) {
            s_bars = false;
            if (s_y0) { (void)lcd_fill(0, 0, W, s_y0, 0); (void)lcd_fill(0, (uint16_t)(s_y0 + s_h), W, (uint16_t)(H - s_y0 - s_h), 0); }
            /* The fill opened its own window: the decoder must open a new one
             * for its next row, or the rest of the field lands in the bar
             * (seen: bottom bar left with stale picture lines). */
            s_next_row = NO_ROW;
        }
        if (s_dumping) { vTaskDelay(1); run_since = esp_timer_get_time(); continue; }
        ui_service();
        no_signal_service();
        const video_feed_t *f = feed();
        if (!f || !f->ring) { stats_service(); continue; }
        static uint32_t holes_seen;
        if (f->ring != s_attached) {
            s_attached = f->ring;
            cvbs_attach(s_dec, f->ring, f->ring_samples, f->stride, f->head());
            /* behind by more than half the ring: skip drawing lines rather
             * than be lapped (run 59: colour rows lost sync after ~2/3 of
             * each field) */
            if (s_cfg.skip_lag != f->ring_samples / 2u) {
                s_cfg.skip_lag = f->ring_samples / 2u;
                s_reconfig = true;
            }
        }
        if (f->holes) {
            uint64_t at[8]; uint32_t len[8]; unsigned n;
            while ((n = f->holes(&holes_seen, at, len, 8u)) != 0u)
                for (unsigned i = 0; i < n; ++i) cvbs_hole(s_dec, at[i], len[i]);
        }
        const uint64_t head = f->head();
        capture_service(f, head);
        /* While capturing, only copy: with the decoder running the copy into
         * PSRAM fell behind the ring every 15 k samples (board run 9). */
        if (s_cap.active) { stats_service(); continue; }
        const uint32_t c0 = esp_cpu_get_cycle_count();
        const int64_t t0 = esp_timer_get_time();
        (void)cvbs_process(s_dec, head);
        s_st.cycles += (uint32_t)(esp_cpu_get_cycle_count() - c0);
        const uint32_t us = (uint32_t)(esp_timer_get_time() - t0);
        if (us > s_st.max_us) s_st.max_us = us;
        stats_service();
    }
}

bool video_lcd_locked(void) { return s_dec && cvbs_lock_state(s_dec) == CVBS_LOCKED; }

esp_err_t video_lcd_start(video_source_t src)
{
    s_src = src;
    make_lut();
    lcd_settings_t ls;
    lcd_default_settings(&ls);
    esp_err_t err = lcd_init(&ls);
    if (err != ESP_OK) return err;
    if (cvbs_decoder_size() > sizeof(s_dec_mem)) {
        /* (Board run 13: the hole queue grew the decoder past 1024 bytes and
         * the video silently never started.) */
        printf("VIDEO start FAILED decoder_bytes=%u > %u\n", (unsigned)cvbs_decoder_size(), (unsigned)sizeof(s_dec_mem));
        return ESP_ERR_NO_MEM;
    }
    s_cfg = (cvbs_config_t){.width = W, .height = H, .standard = CVBS_STD_AUTO, .filter = CVBS_FILTER_BOX, .chroma_smooth = 6u,
                            .hcrop_permille = 0, .field_mask = 1, .frame_div = 1, .acq_budget = 1024,
                            .cycles = lcd_cycles,
                            .lap_samples = src == VIDEO_SRC_DEMOD ? RAW_RING_BYTES / 2u : 0u};
    colour_load();
    s_dec = cvbs_init(s_dec_mem, &s_cfg);
    cvbs_set_callbacks(s_dec, on_row, on_field, NULL);
    apply_geometry();
    if (src == VIDEO_SRC_SYNTH) {
        s_synth_ring = heap_caps_malloc(SYNTH_RING, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_synth_ring) return ESP_ERR_NO_MEM;
        cvbs_synth_init(&s_synth, false);
        s_synth_feed.ring = s_synth_ring;
        s_synth_t0 = esp_timer_get_time();
    }
    /* Priority 2: below the receiver's control and gain tasks (3, 4). The
     * loopback is paced from the esp_timer task, so a late decoder only
     * drops lines; it must never starve the receiver. */
    /* Priority 4: above the receiver's control (3, ~8 ms of work per 50 ms
     * tick) and gain observer (3), whose bursts would otherwise lap the
     * 0.8 ms demod ring; equal to the 64-sample overload sentinel (4). The
     * decoder blocks whenever it has caught up, and the 20 ms guard in the
     * loop yields to the lower tasks if it ever cannot. (Board run 3: at
     * priority 2 the video task got 10% of the CPU and max_us 35 ms.) */
    if (!s_lcdq) s_lcdq = xQueueCreate(2u * BLOCKS + 4u, sizeof(lcd_item_t));
    static TaskHandle_t lcd_th;
    if (!s_lcdq || (!lcd_th && xTaskCreate(lcd_task, "lcd", 3072, NULL, 6, &lcd_th) != pdPASS)) return ESP_ERR_NO_MEM;
    /* Priority 5 (run 27): at 4 the gain sentinel (4) time-sliced it out for
     * whole 1 ms ticks and the demod ring lapped (~4000 lines/s lost). The
     * sentinel now waits for the decoder's blocks (every 200 us tick when
     * caught up; at most the 12 ms guard while it catches up). */
    if (xTaskCreate(video_task, "video", 4096, NULL, 5, &s_task) != pdPASS) return ESP_ERR_NO_MEM;
    const esp_timer_create_args_t ta = {.callback = tick, .dispatch_method = ESP_TIMER_ISR, .name = "video"};
    err = esp_timer_create(&ta, &s_tick_timer);
    if (err == ESP_OK) err = esp_timer_start_periodic(s_tick_timer, s_tick_us);
    if (err == ESP_OK && src == VIDEO_SRC_DEMOD) receiver_tick_external();
    printf("VIDEO start src=%s decoder_bytes=%u\n", src == VIDEO_SRC_SYNTH ? "SYNTH" : "DEMOD",
           (unsigned)cvbs_decoder_size());
    return err;
}

/* ---------------- console ---------------- */
void video_lcd_command(const char *line)
{
    while (*line == ' ') ++line;
    const char c = *line ? *line++ : 0;
    lcd_settings_t ls = *lcd_settings();
    switch (c) {
    case 'h':   /* colour grab: the next field as sent to the LCD */
        if (s_cgrab_state) { printf("CGRAB_REFUSED busy\n"); break; }
        if (!s_cgrab) s_cgrab = heap_caps_malloc((size_t)W * H * 2u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_cgrab) { printf("CGRAB_REFUSED no_memory\n"); break; }
        s_cgrab_state = 1u;
        break;
    case 'g':
        if (s_grab_band >= 0) { printf("GRAB_REFUSED busy\n"); break; }
        /* Allocated on demand: the whole picture with PSRAM, 40-row bands
         * over several fields without (a still picture is assumed). */
        if (!s_grab) {
            s_grab_band_rows = H;
            s_grab = heap_caps_malloc((size_t)W * H, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (!s_grab) {
                s_grab_band_rows = 40u;
                s_grab = heap_caps_malloc((size_t)W * s_grab_band_rows, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
            }
        }
        if (!s_grab) { printf("GRAB_REFUSED no_memory\n"); break; }
        s_grab_ready = false; s_grab_rows_seen = 0; s_grab_band = 0;
        printf("GRAB_ARMED band_rows=%u\n", s_grab_band_rows);
        break;
    case 'r': {
        const unsigned kib = (unsigned)atoi(line);
        if (s_cap.active || s_cap.ready || !kib) { printf("RAW_REFUSED busy_or_zero\n"); break; }
        free(s_cap.buf);
        s_cap.buf = heap_caps_malloc(kib * 1024u, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_cap.buf) s_cap.buf = heap_caps_malloc(kib * 1024u, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!s_cap.buf) { printf("RAW_REFUSED no_memory kib=%u\n", kib); break; }
        s_cap.want = kib * 1024u; s_cap.have = 0; s_cap.gaps = 0; s_cap.next = 0;
        const video_feed_t *f = feed();
        if (f && f->head) s_cap.next = f->head();
        s_cap.active = true;
        printf("RAW_ARMED kib=%u\n", kib);
        break;
    }
    case 's': s_stats_on = !s_stats_on; printf("VSTAT %s\n", s_stats_on ? "on" : "off"); break;
    case 't': s_test_req = true; break;
    case 'o': { unsigned x = 0, y = 0;
        if (sscanf(line, "%u %u", &x, &y) == 2) { ls.x_off = (uint16_t)x; ls.y_off = (uint16_t)y; s_apply_set = ls; s_apply_req = true; }
        else printf("LCD off=%u,%u\n", ls.x_off, ls.y_off);
        break; }
    case 'm': { unsigned m = 0;
        if (sscanf(line, "%x", &m) == 1) { ls.madctl = (uint8_t)m; s_apply_set = ls; s_apply_req = true; }
        else printf("LCD madctl=0x%02x\n", ls.madctl);
        break; }
    case 'i': ls.invert = !ls.invert; s_apply_set = ls; s_apply_req = true; break;
    case 'f': { const unsigned mhz = (unsigned)atoi(line);
        if (mhz < 1u || mhz > 80u) { printf("LCD spi=%lu Hz (Pf <MHz> to change, re-initialises the panel)\n", (unsigned long)lcd_settings()->spi_hz); break; }
        s_reinit_hz = mhz * 1000000u; s_reinit = true; printf("LCD re-init at %u MHz\n", mhz); break; }
    case 'c': s_cpu_req = true; printf("TASKCPU measuring 2 s\n"); break;
    case 'k': s_reinit_hz = 0; s_reinit = true; printf("LCD re-init\n"); break;
    case 'l': s_letterbox = !s_letterbox; s_reconfig = true; printf("LETTERBOX %u\n", s_letterbox); break;
    case 'd': s_osd = !s_osd; printf("OSD %u\n", s_osd); break;
    case 'e': {
        if (!s_dec) break;
        static cvbs_event_t ev[CVBS_EV_N];
        const unsigned n = cvbs_events(s_dec, ev, CVBS_EV_N);
        printf("CVBS_EVENTS n=%u (kind parity coast k val line)\n", n);
        for (unsigned i = 0; i < n; ++i)
            printf("  %c p%u c%u k=%d v=%d line=%lu\n", ev[i].kind, ev[i].parity, ev[i].coast, ev[i].k, ev[i].val, (unsigned long)ev[i].line);
        break;
    }
    case 'b': {   /* AHB divider of the 240 MHz root: 5 = 48 MHz (default after boot), 6 = 40 MHz (IDF) */
        const unsigned div = (unsigned)atoi(line);
        if (div == 5u || div == 6u) ahb_set(div);
        else printf("AHB div=%lu ahb_mhz=%lu (Pb <5|6>)\n", (unsigned long)clk_ll_ahb_get_divider(), 240ul / clk_ll_ahb_get_divider());
        break; }
    case 'z': {   /* demo: Pz toggles, Pz <s> on with s seconds a stage (not saved) */
        const int sec = *line ? atoi(line) : 0;
        if (sec > 0 && sec <= 60) { s_demo_period_s = (unsigned)sec; s_demo = true; }
        else s_demo = !s_demo;
        printf("DEMO %s (%u s a stage; Pz toggles, Pz <s> sets the time)\n", s_demo ? "on" : "off", s_demo_period_s);
        break; }
    case 'q': {   /* colour noise: Pq <0..7> (bit 0 vertical average, bit 1 coring, bit 2 line comb), this boot */
        const int q = *line ? atoi(line) : -1;
        if (q >= 0 && q <= 7) { s_cfg.chroma_smooth = (uint8_t)q; s_reconfig = true; }
        printf("CHROMA_SMOOTH %u (bit 0 vertical average, bit 1 coring, bit 2 line comb; Pq <0..7>, not saved)\n", s_cfg.chroma_smooth);
        break; }
    case 'x':   /* luma filter: BOX (4-sample mean, default) <-> LINEAR (2 samples), this boot */
        s_cfg.filter = s_cfg.filter == CVBS_FILTER_BOX ? CVBS_FILTER_LINEAR : CVBS_FILTER_BOX;
        s_reconfig = true;
        printf("FILTER %s (Px toggles; not saved)\n", s_cfg.filter == CVBS_FILTER_BOX ? "BOX4" : "LINEAR2");
        break;
    case 'y': { const unsigned us = (unsigned)atoi(line);
        if (us < 100u || us > 500u) { printf("TICK us=%lu (Py <100..500>)\n", (unsigned long)s_tick_us); break; }
        s_tick_us = us;
        if (s_tick_timer) (void)esp_timer_restart(s_tick_timer, us);
        printf("TICK us=%u (video timer; demod service and gain ticks)\n", us);
        break; }
    case 'w': while (*line == ' ') ++line;   /* touch: Pw status, Pw <map> set */
        if (*line) touch_set_map((unsigned)atoi(line)); else touch_print();
        break;
    case 'u': {   /* colour: Pu <saturation/16> [chroma every N rows], 0 = off */
        char *rest = NULL;
        const int k = (int)strtol(line, &rest, 10);
        const int every = rest ? atoi(rest) : 0;
        colour_set(k, every);
        colour_save(k);
        s_reconfig = true;
        printf("COLOUR %u (saturation %u/16, chroma every %u rows, NTSC only; 0 off; saved)\n", s_cfg.colour,
               s_cfg.colour, s_cfg.chroma_every);
        break;
    }
    default:
        printf("P commands: g grab, r <KiB> raw, s stats, t LCD test, f <MHz> LCD clock, k LCD re-init, o <x> <y>, m <hex>, i invert, l letterbox, d OSD, "
               "c CPU, u <k> [N] colour, w [map] touch, e events\n");
    }
}

/* Per-task CPU over 2 s (FreeRTOS run-time stats), from the console task. */
static void task_cpu_report(void)
{
    enum { MAX_TASKS = 28 };
    TaskStatus_t *a = calloc(2u * MAX_TASKS, sizeof(TaskStatus_t));
    if (!a) { printf("TASKCPU no memory\n"); return; }
    TaskStatus_t *b = a + MAX_TASKS;
    configRUN_TIME_COUNTER_TYPE t0 = 0, t1 = 0;
    const UBaseType_t n0 = uxTaskGetSystemState(a, MAX_TASKS, &t0);
    vTaskDelay(pdMS_TO_TICKS(2000));
    const UBaseType_t n1 = uxTaskGetSystemState(b, MAX_TASKS, &t1);
    const uint64_t total = (uint64_t)(t1 - t0);
    printf("TASKCPU window_us=%llu", (unsigned long long)total);
    for (UBaseType_t i = 0; i < n1 && total; ++i) {
        configRUN_TIME_COUNTER_TYPE before = 0;
        for (UBaseType_t j = 0; j < n0; ++j)
            if (a[j].xHandle == b[i].xHandle) { before = a[j].ulRunTimeCounter; break; }
        const uint64_t used = (uint64_t)(b[i].ulRunTimeCounter - before);
        const unsigned pm = (unsigned)(used * 1000u / total);
        if (pm) printf(" %s(p%u)=%u.%u%%", b[i].pcTaskName, (unsigned)b[i].uxCurrentPriority, pm / 10u, pm % 10u);
    }
    printf("\n");
    free(a);
}

static void hex_line(const char *tag, unsigned a, unsigned b, const uint8_t *p, unsigned n)
{
    static const char hex[] = "0123456789abcdef";
    static char out[2 * 2 * W + 1];
    for (unsigned i = 0; i < n; ++i) { out[2 * i] = hex[p[i] >> 4]; out[2 * i + 1] = hex[p[i] & 15u]; }
    out[2 * n] = 0;
    printf("%s %u %u %s\n", tag, a, b, out);
}

void video_lcd_console_poll(void)
{
    if (s_cpu_req) { s_cpu_req = false; task_cpu_report(); }
    /* A grab needs drawn fields: without a picture it would wait forever. */
    if (s_grab_band >= 0 && !s_grab_ready && esp_timer_get_time() - s_last_drawn_us > 1000000) {
        printf("GRAB_REFUSED no_picture (no field drawn for 1 s)\n");
        s_grab_band = -1;
    }
    if (s_grab_band >= 0 && s_grab_ready) {
        const unsigned band = (unsigned)s_grab_band, b0 = band * s_grab_band_rows;
        s_dumping = true;
        if (band == 0) printf("GRAB_BEGIN w=%u h=%u y0=%u letterbox=%u\n", W, s_h, s_y0, s_letterbox);
        for (unsigned r = 0; r < s_grab_band_rows && b0 + r < s_h; ++r) {
            hex_line("GRAB_ROW", b0 + r, W, s_grab + r * W, W);
            if (!(r & 7u)) vTaskDelay(1);
        }
        s_dumping = false;
        if (b0 + s_grab_band_rows >= s_h) { printf("GRAB_END\n"); s_grab_band = -1; }
        else { s_grab_rows_seen = 0; s_grab_ready = false; s_grab_band = (int)band + 1; }
    }
    static int64_t cgrab_t0;
    if (s_cgrab_state != 1u) cgrab_t0 = 0;
    else if (!cgrab_t0) cgrab_t0 = esp_timer_get_time();
    if (s_cgrab_state == 1u && (esp_timer_get_time() - s_last_drawn_us > 1000000 || esp_timer_get_time() - cgrab_t0 > 3000000)) {
        printf("CGRAB_REFUSED no_colour_field (no colour field drawn for 1-3 s)\n");
        s_cgrab_state = 0;
    }
    if (s_cgrab_state == 3u) {
        s_dumping = true;
        const unsigned h = s_cgrab_h;
        printf("CGRAB_BEGIN w=%u h=%u y0=%u format=rgb565be\n", W, h, s_y0);
        for (unsigned r = 0; r < h; ++r) {
            hex_line("CGRAB_ROW", r, W, (const uint8_t *)(s_cgrab + (size_t)r * W), W * 2u);
            if (!(r & 7u)) vTaskDelay(1);
        }
        printf("CGRAB_END\n");
        s_dumping = false;
        s_cgrab_state = 0;
    }
    if (s_cap.ready) {
        s_dumping = true;
        printf("RAW_BEGIN n=%lu gaps=%lu rate=20000000 src=%s\n", (unsigned long)s_cap.have, (unsigned long)s_cap.gaps,
               s_src == VIDEO_SRC_SYNTH ? "SYNTH" : "DEMOD");
        for (unsigned g = 0; g < s_cap.gaps && g < 16u; ++g) printf("RAW_GAP at=%lu\n", (unsigned long)s_cap.gap_at[g]);
        for (uint32_t o = 0; o < s_cap.have; o += 512u) {
            const unsigned n = s_cap.have - o > 512u ? 512u : (unsigned)(s_cap.have - o);
            hex_line("RAW_DATA", (unsigned)o, n, s_cap.buf + o, n);
            if (!((o >> 9) & 7u)) vTaskDelay(1);
        }
        printf("RAW_END\n");
        s_dumping = false;
        s_cap.ready = false;
        free(s_cap.buf);
        s_cap.buf = NULL;
    }
}
