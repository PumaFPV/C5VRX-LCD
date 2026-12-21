/* C5VRX-LCD port: CST816T touch gestures for channel control.
 * Part of a derivative of C5VRX by Twotoz and the C5VRX contributors.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * The controller has no INT/RST line on this board, so it is polled every
 * 20 ms. It sleeps on its own when idle and then does not answer on I2C; a
 * touch wakes it, so a failed read simply counts as "no finger".
 *
 * Gestures, in screen coordinates (landscape, 284 x 240):
 *   horizontal swipe  right = next channel, left = previous channel
 *   vertical swipe    up = next band,       down = previous band
 *   hold 2 s still    channel scan
 * The mapping from the controller's axes to the screen is a stored setting
 * (Pw <bits>: bit0 swap axes, bit1 invert horizontal, bit2 invert vertical),
 * so a mounting that differs can be fixed without a rebuild. */
#include "touch.h"
#include <stdio.h>
#include <stdlib.h>
#include "board_sensairshuttle.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs.h"
#include "receiver.h"   /* s_commands, CONTROL_* */

#define POLL_MS 20
#define SWIPE_PX 40          /* minimum travel for a swipe */
#define HOLD_US 2000000      /* hold to scan */
#define HOLD_SLOP_PX 20      /* a hold may wander this far */
#define MAP_DEFAULT 1u       /* panel is used rotated: screen x = controller y */

static const uint8_t k_addrs[] = {0x15, BOARD_TOUCH_ADDR};
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[sizeof(k_addrs)];
static int s_found = -1;
static uint8_t s_map = MAP_DEFAULT;
static uint32_t s_gestures, s_reads_ok, s_reads_fail;

static void send(int command, const char *what, int dx, int dy)
{
    ++s_gestures;
    printf("TOUCH %s dx=%d dy=%d map=%u\n", what, dx, dy, s_map);
    if (s_commands) (void)xQueueSend(s_commands, &command, 0);
}

/* One read: true with a finger down and its screen position. */
static bool read_point(int *sx, int *sy)
{
    uint8_t reg = 0x02, b[5];
    for (unsigned k = 0; k < sizeof(k_addrs); ++k) {
        const unsigned i = s_found >= 0 ? (unsigned)s_found : k;
        if (i2c_master_transmit_receive(s_dev[i], &reg, 1, b, sizeof(b), 10) == ESP_OK) {
            if (s_found < 0) {
                s_found = (int)i;
                printf("TOUCH controller found at 0x%02x\n", k_addrs[i]);
                const uint8_t no_sleep[2] = {0xFE, 0x01};   /* DisAutoSleep */
                (void)i2c_master_transmit(s_dev[i], no_sleep, 2, 10);
            }
            ++s_reads_ok;
            if ((b[0] & 0x0F) == 0) return false;
            int x = ((b[1] & 0x0F) << 8) | b[2];
            int y = ((b[3] & 0x0F) << 8) | b[4];
            if (s_map & 1u) { const int t = x; x = y; y = t; }
            /* screen y grows downwards; "up" is negative dy */
            *sx = (s_map & 2u) ? -x : x;
            *sy = (s_map & 4u) ? -y : y;
            return true;
        }
        if (s_found >= 0) break;
    }
    ++s_reads_fail;
    return false;
}

static void touch_task(void *arg)
{
    (void)arg;
    bool down = false, held = false;
    int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    int64_t t0 = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        int x, y;
        const bool now = read_point(&x, &y);
        const int64_t t = esp_timer_get_time();
        if (now && !down) { down = true; held = false; x0 = x1 = x; y0 = y1 = y; t0 = t; continue; }
        if (now) {
            x1 = x; y1 = y;
            if (!held && t - t0 >= HOLD_US && abs(x1 - x0) < HOLD_SLOP_PX && abs(y1 - y0) < HOLD_SLOP_PX) {
                held = true;
                send('s', "hold -> scan", x1 - x0, y1 - y0);
            }
            continue;
        }
        if (!down) continue;
        down = false;
        if (held) continue;
        const int dx = x1 - x0, dy = y1 - y0;
        if (abs(dx) >= abs(dy) && abs(dx) >= SWIPE_PX)
            send(dx > 0 ? 'c' : CONTROL_PREV_CHANNEL, dx > 0 ? "swipe right -> next channel" : "swipe left -> previous channel", dx, dy);
        else if (abs(dy) > abs(dx) && abs(dy) >= SWIPE_PX)
            send(dy < 0 ? 'b' : CONTROL_PREV_BAND, dy < 0 ? "swipe up -> next band" : "swipe down -> previous band", dx, dy);
    }
}

void touch_set_map(unsigned map)
{
    s_map = (uint8_t)(map & 7u);
    nvs_handle_t h;
    if (nvs_open("lcdport", NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_set_u8(h, "touch_map", s_map);
        (void)nvs_commit(h);
        nvs_close(h);
    }
    printf("TOUCH map=%u (bit0 swap axes, bit1 invert horizontal, bit2 invert vertical; saved)\n", s_map);
}

void touch_print(void)
{
    printf("TOUCH found=%s map=%u gestures=%lu reads_ok=%lu reads_fail=%lu\n",
           s_found >= 0 ? (k_addrs[s_found] == 0x15 ? "0x15" : "0x2a") : "no", s_map,
           (unsigned long)s_gestures, (unsigned long)s_reads_ok, (unsigned long)s_reads_fail);
}

void touch_start(void)
{
    nvs_handle_t h;
    if (nvs_open("lcdport", NVS_READONLY, &h) == ESP_OK) {
        uint8_t m;
        if (nvs_get_u8(h, "touch_map", &m) == ESP_OK) s_map = m & 7u;
        nvs_close(h);
    }
    const i2c_master_bus_config_t bus = {
        .i2c_port = -1,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,   /* 2.2 k on the board */
    };
    esp_log_level_set("i2c.master", ESP_LOG_NONE);   /* a sleeping controller NACKs every poll */
    if (i2c_new_master_bus(&bus, &s_bus) != ESP_OK) { printf("TOUCH i2c bus failed\n"); return; }
    for (unsigned i = 0; i < sizeof(k_addrs); ++i) {
        const i2c_device_config_t dev = {.dev_addr_length = I2C_ADDR_BIT_LEN_7,
                                         .device_address = k_addrs[i], .scl_speed_hz = 400000};
        if (i2c_master_bus_add_device(s_bus, &dev, &s_dev[i]) != ESP_OK) { printf("TOUCH device add failed\n"); return; }
    }
    static StackType_t stack[3072 / sizeof(StackType_t)];
    static StaticTask_t tcb;
    /* priority 3: the colour path leaves little CPU below the video task */
    xTaskCreateStatic(touch_task, "touch", sizeof(stack) / sizeof(StackType_t), NULL, 3, stack, &tcb);
    printf("TOUCH polling every %d ms (swipe: channel/band, hold 2 s: scan) map=%u\n", POLL_MS, s_map);
}
