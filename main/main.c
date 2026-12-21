/* C5VRX-5 by Twotoz and the C5VRX contributors: ESP32-C5 analog 5.8 GHz FPV
 * receiver. https://github.com/Twotoz/C5VRX - https://twotoz.github.io/C5VRX/ */
#include "receiver.h"
#include <fcntl.h>
#include <stdio.h>
#include <unistd.h>
#include "driver/usb_serial_jtag_vfs.h"
#include "esp_app_desc.h"
#include "esp_timer.h"
#include "rf.h"
#include "phy.h"
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
#include "driver/gpio.h"
#include "board_sensairshuttle.h"
#include "video_lcd.h"
#include "touch.h"

/* C5VRX-LCD port: board pins that must be safe before anything else runs. */
static void board_early_init(void)
{
    /* Speaker amplifier off: GPIO7/8 (its PDM inputs) carry IQ bits. */
    const gpio_config_t amp = {.pin_bit_mask = 1ull << BOARD_AMP_EN_GPIO, .mode = GPIO_MODE_OUTPUT};
    gpio_config(&amp);
    gpio_set_level(BOARD_AMP_EN_GPIO, 0);
}
#endif

volatile const char *s_boot_stage = "start";
static int64_t s_boot_radio_ms = -1, s_boot_ready_ms = -1;
void firmware_boot_timing(int64_t *radio_ms, int64_t *ready_ms)
{
    *radio_ms = s_boot_radio_ms; *ready_ms = s_boot_ready_ms;
}

/* The boot logo while the receiver tasks start and Direct Gain makes its
 * first decision (a hold, also without a carrier). The bar fills evenly
 * over SPLASH_MIN_MS; the logo stays longer, up to SPLASH_MAX_MS, only
 * while the gain has not held yet, so live video starts on a found gain. */
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
/* LCD port: the splash ends once the boot sampling-phase check is done and
 * the decoder holds the picture, after 1 s (board run 73: the gain had not
 * held after 4 s, so the upstream rule always waited the full 4 s). */
#define SPLASH_MIN_MS 1000
#define SPLASH_MAX_MS 3000
#else
#define SPLASH_MIN_MS 3000
#define SPLASH_MAX_MS 4000
#endif

static void splash_wait_gain(int64_t t0, uint32_t holds, int64_t deadline)
{
    int settled_ms = -1;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(50));
        const int ms = (int)((esp_timer_get_time() - t0) / 1000);
        if (settled_ms < 0 && s_gain.state == DG_HOLD && s_gain.holds != holds) settled_ms = ms;
        menu_splash_progress(ms * 100 / SPLASH_MIN_MS);
        if ((settled_ms >= 0 && ms >= SPLASH_MIN_MS) || ms >= SPLASH_MAX_MS || esp_timer_get_time() >= deadline) break;
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
        if (ms >= SPLASH_MIN_MS && calibration_boot_phase_done() && video_lcd_locked()) {
            printf("SPLASH picture locked after %d ms\n", ms);
            return;
        }
#endif
    }
    if (settled_ms >= 0) printf("SPLASH gain G%u held after %d ms\n", s_current_gain, settled_ms);
    else printf("SPLASH ended at %d ms before a gain hold\n", SPLASH_MAX_MS);
}

void app_main(void)
{
    const int64_t app_t0 = esp_timer_get_time();
    /* USB output never blocks a task when no host is attached. */
    setvbuf(stdin, NULL, _IONBF, 0);
    setvbuf(stdout, NULL, _IONBF, 0);
    fcntl(fileno(stdout), F_SETFL, fcntl(fileno(stdout), F_GETFL, 0) | O_NONBLOCK);
    usb_serial_jtag_vfs_use_nonblocking();
    /* The console first: flashing (download key) and diagnostics must stay
     * reachable whatever a later boot step does. */
    console_start();
    firmware_print();   /* first log line names the exact build */
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
    board_early_init();
    printf("BOARD %s (C5VRX-LCD port, not an official C5VRX release)\n", BOARD_NAME);
#ifdef C5VRX_SYNTH
    /* Synthetic-source build: decoder + LCD only, no RF (brief M4). */
    if (video_lcd_start(VIDEO_SRC_SYNTH) != ESP_OK) printf("VIDEO synthetic start failed\n");
    s_boot_stage = "synth";
    return;
#endif
#endif
    if(!control_prepare()) {
        s_boot_stage="control_memory";
        printf("CONTROL stack reservation failed; USB status/download remain available\n");
        return;
    }
    if (!receiver_prepare()) {
        s_boot_stage = "receiver_memory";
        printf("RECEIVER memory reservation failed; USB status/download remain available\n");
        return;
    }
    s_boot_stage = "rf";
    ESP_ERROR_CHECK(rf_start());
    s_boot_radio_ms = (esp_timer_get_time() - app_t0) / 1000;
    printf("BOOT_TIMING radio_ms=%lld\n", s_boot_radio_ms);
    s_boot_stage = "settings";
    settings_load();
    s_boot_stage = "flightlog";
    flightlog_start();
    /* Start at the first index of the highest RF stage; Direct Gain takes
     * over at once (table maximum without a carrier). */
    receiver_set_gain(arc_gain_highest_rf_stage_start(rf_gain_table()));
    s_boot_stage = "calibration";
    calibration_start();
    /* The receive profile (filter class + tracker) of this channel is
     * chosen before live TX starts; it never changes under live video. */
    profile_load();
    profile_boot();
    {   /* Menu choices of the last session (settings prefs). */
        settings_prefs_t p;
        if (settings_prefs_load(&p)) {
            if (p.dfilt_mode != PHY_DFILT_MODE_DEFAULT && !phy_dfilt_select(p.dfilt_mode))
                printf("PREFS dfilt=%u not applied; mode %d\n", p.dfilt_mode, phy_dfilt_mode());
            if (receiver_gain_mode_auto(p.gain_mode) && p.gain_mode != GAIN_MODE_DEFAULT)
                receiver_set_gain_mode(p.gain_mode, false);
            profile_select_restore(p.filter_select);
            printf("PREFS restored filter_select=%d gain_mode=%u dfilt=%d\n", p.filter_select, receiver_gain_mode(),
                   phy_dfilt_mode());
        }
        uint8_t demod;   /* the decoder of the last session (console m, NVS TRANSPORT_DEMOD_KEY); set before the first start */
        if (blob_load(TRANSPORT_DEMOD_KEY, &demod, sizeof(demod)) && demod < TRANSPORT_DEMODS && transport_set_demod(demod))
            printf("PREFS restored demod=%s\n", transport_demod_name(demod));
    }
    s_boot_stage = "transport";
    if (transport_start() != ESP_OK) {
        s_boot_stage = "transport_fault";
        printf("TRANSPORT boot failed: live OFF; USB status/download remain available\n");
        return;
    }
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
    /* The LCD stage shows the splash/menu UI rows; live video arrives on it
     * once the demod feed runs. */
    if (video_lcd_start(VIDEO_SRC_DEMOD) != ESP_OK) printf("VIDEO LCD start failed; receiver continues\n");
#endif
    s_boot_stage = "splash";
    const int64_t splash_t0 = esp_timer_get_time();
    const uint32_t splash_holds = s_gain.holds;
    /* Leave one second of a ten-second target for final TX handover.
     * Never add a fixed warning screen after the normal splash. */
    const int64_t ready_deadline = app_t0 + 9000000;
    const bool splash = esp_timer_get_time() < ready_deadline && menu_splash_begin();
    s_boot_stage = "tasks";
    if (!receiver_start()) {
        menu_splash_end();
        transport_stop_tx();
        s_boot_stage = "receiver_fault";
        printf("RECEIVER start failed: live OFF; USB status/download remain available\n");
        return;
    }
    control_start();
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
    touch_start();   /* before the colour buffer takes the free internal RAM (12 s) */
#endif
    if (splash) splash_wait_gain(splash_t0, splash_holds, ready_deadline);
    menu_splash_end();
    s_boot_stage = "ready";
    s_boot_ready_ms = (esp_timer_get_time() - app_t0) / 1000;
    printf("BOOT_TIMING ready_ms=%lld target_ms=10000\n", s_boot_ready_ms);
    char gain_name[16];
    printf("C5VRX5 %s ready: %s %u MHz, %s, ultrafine IQ, gain %s ('h' for keys) fw=%s\n",
           esp_app_get_description()->version, rf_channel()->name, rf_frequency_mhz(),
           transport_program_name(), receiver_gain_mode_name(receiver_gain_mode(), gain_name, sizeof(gain_name)),
           firmware_id());
}
