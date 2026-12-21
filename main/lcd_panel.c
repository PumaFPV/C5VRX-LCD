/* C5VRX-LCD port: ST7789P3 panel driver (see lcd_panel.h).
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * The vendor register values (porch, gate, VCOM, power, gamma, gate position)
 * are the ones esp-board-manager uses for this module
 * (esp_boards/esp_sensairshuttle/setup_device.c, Apache-2.0, Espressif). */
#include "lcd_panel.h"
#include "board_sensairshuttle.h"
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
static portMUX_TYPE s_mx_spin = portMUX_INITIALIZER_UNLOCKED;

#define LCD_HOST SPI2_HOST
#define LCD_MAX_BLOCK 8192u
#define LCD_POOL 8

/* spi_master directly (run 30: esp_lcd's tx_color acquires and releases the
 * bus around every block, which waits for the previous one and cost ~25k
 * cycles per transfer). Commands are polled after draining the queue; pixel
 * blocks are queued and only counted done in the post callback. D/C comes
 * from the transaction's user flags in the pre callback. */
static spi_device_handle_t s_io;
static spi_transaction_t s_pool[LCD_POOL];
static unsigned s_pool_next, s_inflight;
#define U_DC 1u
#define U_COUNT 2u
static lcd_settings_t s_set;
static bool s_ready;
static uint32_t s_io_hz;
static volatile uint32_t s_done, s_queued;

static void IRAM_ATTR pre_cb(spi_transaction_t *t)
{
    gpio_set_level(BOARD_LCD_DC_GPIO, ((uintptr_t)t->user & U_DC) ? 1 : 0);
}

static TaskHandle_t volatile s_waiter;

static void IRAM_ATTR post_cb(spi_transaction_t *t)
{
    if ((uintptr_t)t->user & U_COUNT) {
        ++s_done;
        TaskHandle_t w = s_waiter;
        if (w) {
            BaseType_t hp = pdFALSE;
            vTaskNotifyGiveFromISR(w, &hp);
            if (hp) portYIELD_FROM_ISR();
        }
    }
}

/* Sleep (not spin) until lcd_blocks_done() reaches ticket. One waiter. */
void lcd_wait_done(uint32_t ticket)
{
    if ((int32_t)(s_done - ticket) >= 0) return;
    s_waiter = xTaskGetCurrentTaskHandle();
    while ((int32_t)(s_done - ticket) < 0) (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5));
    s_waiter = NULL;
}

/* Collect finished queued transactions; all = wait for every one. */
static void drain(bool all)
{
    spi_transaction_t *r;
    while (s_inflight && spi_device_get_trans_result(s_io, &r, all ? portMAX_DELAY : 0) == ESP_OK) --s_inflight;
}

static esp_err_t poll_tx(const uint8_t *data, size_t len, bool dc)
{
    static DMA_ATTR uint8_t buf[16];
    spi_transaction_t t = {0};
    t.length = len * 8u;
    t.user = (void *)(uintptr_t)(dc ? U_DC : 0u);
    if (len <= 4u) {
        t.flags = SPI_TRANS_USE_TXDATA;
        memcpy(t.tx_data, data, len);
    } else {
        if (len > sizeof(buf)) return ESP_ERR_INVALID_SIZE;
        memcpy(buf, data, len);
        t.tx_buffer = buf;
    }
    return spi_device_polling_transmit(s_io, &t);
}

typedef struct { uint8_t cmd; uint8_t len; uint16_t delay_ms; uint8_t data[14]; } init_cmd_t;
static const init_cmd_t k_init[] = {
    {0x11, 0, 120, {0}},                                        /* sleep out */
    {0x3A, 1, 0, {0x05}},                                       /* RGB565 */
    {0xB2, 5, 0, {0x0C, 0x0C, 0x00, 0x33, 0x33}},               /* porch */
    {0xB7, 1, 0, {0x05}},                                       /* gate control */
    {0xBB, 1, 0, {0x21}},                                       /* VCOM */
    {0xC0, 1, 0, {0x2C}},                                       /* LCM control */
    {0xC2, 1, 0, {0x01}},                                       /* VDV/VRH enable */
    {0xC3, 1, 0, {0x15}},                                       /* VRH */
    {0xC6, 1, 0, {0x0F}},                                       /* frame rate 60 Hz */
    {0xD0, 1, 0, {0xA7}},
    {0xD0, 2, 0, {0xA4, 0xA1}},                                 /* power control 1 */
    {0xD6, 1, 0, {0xA1}},
    {0xE0, 14, 0, {0xF0, 0x05, 0x0E, 0x08, 0x0A, 0x17, 0x39, 0x54, 0x4E, 0x37, 0x12, 0x12, 0x31, 0x37}},
    {0xE1, 14, 0, {0xF0, 0x10, 0x14, 0x0D, 0x0B, 0x05, 0x39, 0x44, 0x4D, 0x38, 0x14, 0x14, 0x2E, 0x35}},
    {0xE4, 3, 0, {0x23, 0x00, 0x00}},                           /* gate position */
};

void lcd_default_settings(lcd_settings_t *s)
{
    /* 25 fps of 284 x 240 RGB565 needs >= 27 Mbit/s: 40 MHz. Espressif's own
     * board files use 17-20 MHz (no video). Pf <MHz> changes it at runtime. */
    s->spi_hz = 80000000u;   /* run 44: 80 MHz works once the LCD DMA is not starved (DMA priority mode 2); before that it stalled video (run 23) */
    s->madctl = 0x60;   /* MV | MX: landscape, upright with the USB connector at the bottom (checked on the board) */
    s->x_off = 0;
    s->y_off = 0;
    s->invert = true;
}

bool lcd_ready(void) { return s_ready; }
const lcd_settings_t *lcd_settings(void) { return &s_set; }
uint32_t lcd_blocks_done(void) { return s_done; }

void lcd_power(bool on)
{
    gpio_set_level(BOARD_LCD_PWR_GPIO, on ? 0 : 1);
}

static esp_err_t cmd(uint8_t c, const uint8_t *data, size_t len)
{
    drain(true);
    esp_err_t err = poll_tx(&c, 1u, false);
    if (err == ESP_OK && len) err = poll_tx(data, len, true);
    return err;
}

static esp_err_t lcd_apply_u(const lcd_settings_t *s)
{
    if (!s_io) return ESP_ERR_INVALID_STATE;
    const uint32_t hz = s_set.spi_hz;
    s_set = *s;
    s_set.spi_hz = hz;
    esp_err_t err = cmd(0x36, &s_set.madctl, 1);
    if (err == ESP_OK) err = cmd(s_set.invert ? 0x21 : 0x20, NULL, 0);
    return err;
}

__attribute__((weak)) int transport_lb_priority_get(void) { return 0; }
__attribute__((weak)) void transport_lb_priority(int on) { (void)on; }

static esp_err_t lcd_init_body(const lcd_settings_t *s);
/* The LCD's SPI DMA is lowest in the AHB arbitration (see transport.c):
 * lift that while the panel is initialised, or the init gets garbled. */
static esp_err_t lcd_init_u(const lcd_settings_t *s)
{
    const int prio = transport_lb_priority_get();
    if (prio) transport_lb_priority(0);
    const esp_err_t err = lcd_init_body(s);
    if (prio) transport_lb_priority(prio);
    return err;
}

static esp_err_t lcd_init_body(const lcd_settings_t *s)
{
    s_set = *s;
    if (!s_io) {
        const gpio_config_t out = {
            .pin_bit_mask = 1ull << BOARD_LCD_PWR_GPIO,
            .mode = GPIO_MODE_OUTPUT,
        };
        gpio_config(&out);
        /* Power cycle: the panel has no reset line. */
        lcd_power(false);
        vTaskDelay(pdMS_TO_TICKS(30));
        lcd_power(true);
        vTaskDelay(pdMS_TO_TICKS(50));
        const spi_bus_config_t bus = {
            .mosi_io_num = BOARD_LCD_MOSI_GPIO,
            .miso_io_num = -1,
            .sclk_io_num = BOARD_LCD_SCLK_GPIO,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = LCD_MAX_BLOCK,
        };
        esp_err_t err = spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO);
        if (err != ESP_OK) return err;
        const gpio_config_t dc = {.pin_bit_mask = 1ull << BOARD_LCD_DC_GPIO, .mode = GPIO_MODE_OUTPUT};
        gpio_config(&dc);
    }
    if (s_io && s_io_hz != s->spi_hz) {
        /* New SPI clock: recreate the device (after the queue drained). */
        drain(true);
        spi_bus_remove_device(s_io);
        s_io = NULL;
    }
    if (!s_io) {
        /* The driver toggles CS around every transfer, as Espressif's board
         * files do. A CS held low across the bus's first mode-3 clock edge
         * desynchronises the panel for good (seen on the first board run:
         * init ok, screen black). ST7789 continues a memory write across CS
         * pauses (MIPI DBI), so rows can still be separate transfers. */
        const spi_device_interface_config_t dev = {
            .mode = 3,
            .clock_speed_hz = (int)s->spi_hz,
            .spics_io_num = BOARD_LCD_CS_GPIO,
            .queue_size = LCD_POOL,
            .pre_cb = pre_cb,
            .post_cb = post_cb,
        };
        esp_err_t err = spi_bus_add_device(LCD_HOST, &dev, &s_io);
        if (err != ESP_OK) return err;
        s_io_hz = s->spi_hz;
    }
    esp_err_t err = cmd(0x01, NULL, 0);           /* software reset */
    vTaskDelay(pdMS_TO_TICKS(150));
    for (size_t i = 0; err == ESP_OK && i < sizeof(k_init) / sizeof(k_init[0]); ++i) {
        err = cmd(k_init[i].cmd, k_init[i].len ? k_init[i].data : NULL, k_init[i].len);
        if (k_init[i].delay_ms) vTaskDelay(pdMS_TO_TICKS(k_init[i].delay_ms));
    }
    if (err == ESP_OK) err = lcd_apply(s);
    if (err == ESP_OK) err = lcd_fill(0, 0, BOARD_LCD_W, BOARD_LCD_H, 0x0000);
    if (err == ESP_OK) err = cmd(0x29, NULL, 0);  /* display on */
    s_ready = err == ESP_OK;
    printf("LCD init %s spi_hz=%lu madctl=0x%02x off=%u,%u invert=%u\n", err == ESP_OK ? "ok" : esp_err_to_name(err),
           (unsigned long)s_set.spi_hz, s_set.madctl, s_set.x_off, s_set.y_off, s_set.invert);
    return err;
}

static esp_err_t lcd_window_u(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h)
{
    if (!s_io || !w || !h) return ESP_ERR_INVALID_STATE;
    const uint16_t xa = x0 + s_set.x_off, xb = xa + w - 1u, ya = y0 + s_set.y_off, yb = ya + h - 1u;
    const uint8_t ca[4] = {xa >> 8, xa & 255u, xb >> 8, xb & 255u};
    const uint8_t ra[4] = {ya >> 8, ya & 255u, yb >> 8, yb & 255u};
    esp_err_t err = cmd(0x2A, ca, 4);
    if (err == ESP_OK) err = cmd(0x2B, ra, 4);
    if (err == ESP_OK) err = cmd(0x2C, NULL, 0);   /* memory write: the queued blocks follow */
    return err;
}

static uint32_t lcd_queue_u(const void *buf, uint32_t bytes)
{
    if (!s_io || !bytes || bytes > LCD_MAX_BLOCK) return 0;
    drain(false);
    if (s_inflight >= LCD_POOL) {
        spi_transaction_t *r;
        if (spi_device_get_trans_result(s_io, &r, portMAX_DELAY) == ESP_OK) --s_inflight;
    }
    /* FIFO: with fewer than LCD_POOL in flight, the next slot was collected */
    spi_transaction_t *t = &s_pool[s_pool_next];
    s_pool_next = (s_pool_next + 1u) % LCD_POOL;
    memset(t, 0, sizeof(*t));
    t->length = bytes * 8u;
    t->tx_buffer = buf;
    t->user = (void *)(uintptr_t)(U_DC | U_COUNT);
    if (spi_device_queue_trans(s_io, t, portMAX_DELAY) != ESP_OK) return 0;
    ++s_inflight;
    return ++s_queued;
}

static esp_err_t lcd_fill_u(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t rgb565)
{
    static DMA_ATTR uint16_t line[BOARD_LCD_W];
    const uint16_t be = (uint16_t)((rgb565 >> 8) | (rgb565 << 8));
    esp_err_t err = lcd_window(x0, y0, w, h);
    if (err != ESP_OK) return err;
    /* lcd_window drained the queue, so the static line is free to rewrite. */
    for (unsigned i = 0; i < w; ++i) line[i] = be;
    uint32_t last = 0;
    for (unsigned r = 0; r < h; ++r) {
        last = lcd_queue(line, (uint32_t)w * 2u);
        if (!last) return ESP_FAIL;
    }
    while ((int32_t)(s_done - last) < 0) vTaskDelay(1);
    return ESP_OK;
}

static esp_err_t lcd_test_pattern_u(void)
{
    const uint16_t W = BOARD_LCD_W, H = BOARD_LCD_H;
    esp_err_t err = lcd_fill(0, 0, W, H, 0x4208);           /* dark grey */
    if (err == ESP_OK) err = lcd_fill(0, 0, W, 1, 0xffff);  /* 1-pixel white frame */
    if (err == ESP_OK) err = lcd_fill(0, H - 1, W, 1, 0xffff);
    if (err == ESP_OK) err = lcd_fill(0, 0, 1, H, 0xffff);
    if (err == ESP_OK) err = lcd_fill(W - 1, 0, 1, H, 0xffff);
    if (err == ESP_OK) err = lcd_fill(2, 2, 20, 20, 0xf800);         /* red: top left */
    if (err == ESP_OK) err = lcd_fill(W - 22, 2, 20, 20, 0x07e0);    /* green: top right */
    if (err == ESP_OK) err = lcd_fill(2, H - 22, 20, 20, 0x001f);    /* blue: bottom left */
    if (err == ESP_OK) err = lcd_fill(W / 2 - 10, H / 2 - 10, 20, 20, 0xffff);
    return err;
}


/* One user of the LCD at a time: the LCD sender task and the video task's
 * menu / no-signal / bars drawing both call in (in-flight count and pool;
 * board run 26 hung with a black screen without this). */
static SemaphoreHandle_t s_mx;
static void lk(void)
{
    if (!s_mx) {
        static StaticSemaphore_t buf;
        taskENTER_CRITICAL(&s_mx_spin);
        if (!s_mx) s_mx = xSemaphoreCreateRecursiveMutexStatic(&buf);
        taskEXIT_CRITICAL(&s_mx_spin);
    }
    xSemaphoreTakeRecursive(s_mx, portMAX_DELAY);
}
static void ulk(void) { xSemaphoreGiveRecursive(s_mx); }
esp_err_t lcd_apply(const lcd_settings_t *s)
{
    lk();
    const esp_err_t r = lcd_apply_u(s);
    ulk();
    return r;
}
esp_err_t lcd_init(const lcd_settings_t *s)
{
    lk();
    const esp_err_t r = lcd_init_u(s);
    ulk();
    return r;
}
esp_err_t lcd_window(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h)
{
    lk();
    const esp_err_t r = lcd_window_u(x0, y0, w, h);
    ulk();
    return r;
}
uint32_t lcd_queue(const void *buf, uint32_t bytes)
{
    lk();
    const uint32_t r = lcd_queue_u(buf, bytes);
    ulk();
    return r;
}
esp_err_t lcd_fill(uint16_t x0, uint16_t y0, uint16_t w, uint16_t h, uint16_t rgb565)
{
    lk();
    const esp_err_t r = lcd_fill_u(x0, y0, w, h, rgb565);
    ulk();
    return r;
}
esp_err_t lcd_test_pattern(void)
{
    lk();
    const esp_err_t r = lcd_test_pattern_u();
    ulk();
    return r;
}

/* Re-assert the panel's run state (run 41: the panel went black some time
 * after boot while the decoder kept drawing, and only a re-init brought it
 * back: a corrupted command byte, e.g. sleep in / display off / reset, is
 * the likely cause). Harmless when nothing was lost; called between frames. */
esp_err_t lcd_refresh(void)
{
    lk();
    esp_err_t err = cmd(0x11, NULL, 0);                 /* sleep out */
    if (err == ESP_OK) { vTaskDelay(pdMS_TO_TICKS(6)); err = cmd(0x13, NULL, 0); }  /* normal mode */
    static const uint8_t px = 0x05;
    if (err == ESP_OK) err = cmd(0x3A, &px, 1);         /* RGB565 */
    if (err == ESP_OK) err = cmd(0x36, &s_set.madctl, 1);
    if (err == ESP_OK) err = cmd(s_set.invert ? 0x21 : 0x20, NULL, 0);
    if (err == ESP_OK) err = cmd(0x29, NULL, 0);        /* display on */
    ulk();
    return err;
}
