/* C5VRX-5 by Twotoz and the C5VRX contributors: realtime transport.
 * MODEM_DIAG -> PARLIO RX 40 MS/s -> 32 KiB cyclic ring -> TX BitScrambler
 * (U80P64-R1) -> PARLIO TX 40 MHz -> 6-bit resistor DAC. Both GDMA rings run
 * with interrupts off and cleared suc_eof (espressif/esp-idf#19091), so no
 * DMA boundary is a stream boundary; the CPU never paces samples. */
#include "receiver.h"
#include "experimental.h"
#include <string.h>
#include <stdlib.h>
#include <stddef.h>
#include "driver/bitscrambler.h"
#include "driver/parlio_rx.h"
#include "driver/parlio_tx.h"
#include "esp_attr.h"
#include "esp_cache.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hal/misc.h"
#include "hal/bitscrambler_ll.h"
#include "transport_lut.h"
#include "transport_guard.h"
#include "transport_recovery.h"
#include "output_level.h"
#include "hal/parlio_ll.h"
#include "p64_tables.h"
#include "u85q_table.h"
#include "u50p64_table.h"
#include "d32_table.h"
#include "snapshot.h"
#include "control_window.h"
#include "phase8_gain_lut.h"
#include "esp_cpu.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_clk.h"
#include "soc/soc_caps.h"
#include "phy.h"
#include "soc/ahb_dma_struct.h"
#include "soc/bitscrambler_struct.h"
#include "soc/parl_io_struct.h"
#include "soc/pcr_struct.h"

/* Two fixed decoders, each a program with its own LUT16 and no runtime policy
 * (no kp ladder, no LP): U80P64-R1 (default) and U85Q (operator decision
 * 2026-10-28, selectable for a like-for-like board comparison; host model:
 * U85Q holds sync ~0.5-1 dB longer at deviation 0.7, P64 longer at 1.0). The
 * selection is applied by the same verified restart as OUTPUT and profiles;
 * a rollback returns to the last verified decoder with its own LUT. */
BITSCRAMBLER_PROGRAM(s_p64, "p64");
BITSCRAMBLER_PROGRAM(s_u85q, "u85q");
/* U50P64-R1 (research/u50p64.py): the P64 program with loop gain 0.50, a range
 * decoder for deviation <= ~1.0; the default since 2026-11-10 (operator), with
 * the deviation fallback to U80P64-R1 in control.c. */
BITSCRAMBLER_PROGRAM(s_u50p64, "u50p64");
/* D32-R2 (research/nl_tracker.py build_d32c): the U85Q program with its own
 * table: sample A's angle in 32 sectors, the tracked sector as state, a full
 * step inside the video window and 0.7 of a step outside it (clicks); the
 * advance made is the DAC code; five token bits. */
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
/* LCD port: the same program writing one byte per sample (main/d32s.bsasm). */
BITSCRAMBLER_PROGRAM(s_d32, "d32s");
#define LB_BPS 1u   /* demod ring bytes per sample */
#else
BITSCRAMBLER_PROGRAM(s_d32, "d32");
#define LB_BPS 2u
#endif
static bool s_started;
static uint8_t s_demod = TRANSPORT_DEMOD_DEFAULT, s_verified_demod = TRANSPORT_DEMOD_P64;
static const void *demod_program(uint8_t d)
{
    return d == TRANSPORT_DEMOD_U85Q ? s_u85q : d == TRANSPORT_DEMOD_U50P64 ? s_u50p64 :
           d == TRANSPORT_DEMOD_D32 ? s_d32 : s_p64;
}
static const uint16_t *demod_table(uint8_t d)
{
    return d == TRANSPORT_DEMOD_U85Q ? u85q_table : d == TRANSPORT_DEMOD_U50P64 ? u50p64_table :
           d == TRANSPORT_DEMOD_D32 ? d32_table : p64_table;
}
static const void *tracker_program(void) { return demod_program(s_demod); }

/* Six-bit DAC only. Baseline wiring stays D4..D9. Clock Pin D10
 * relocates bit 2 (2k resistor) from D6/GPIO11 to D3/GPIO7 at boot.
 * D10/GPIO10 then carries PARLIO TX's clock, never an extra DAC bit. */
#ifndef C5VRX_BOARD_SENSAIRSHUTTLE   /* LCD port: no DAC, no PARLIO TX */
static const int s_dac_gpio[8] = {23, 24, 11, 12, 8, 9, -1, -1};
#endif

DMA_ATTR __attribute__((aligned(64))) uint8_t s_raw_ring[RAW_RING_BYTES];
static parlio_rx_unit_handle_t s_rx;
static parlio_rx_delimiter_handle_t s_rx_delimiter;
#ifndef C5VRX_BOARD_SENSAIRSHUTTLE
static parlio_tx_unit_handle_t s_tx;
#endif
static bitscrambler_handle_t s_bs;
static bool s_tx_enabled;
static bool s_rx_enabled, s_bs_enabled;
static bool s_transport_fault;
static unsigned s_output, s_verified_output, s_output_clipped;
/* AUTO OUTPUT (output_auto.h): the selected affine word, 0 = none. It only
 * applies while the manual level is 1.0x; s_verified_output holds the word
 * that is live (a manual level or an affine word). */
static unsigned s_affine;
static unsigned output_word(void) { return s_output == 0u && s_affine ? s_affine : s_output; }
static bool s_have_verified;
static uint32_t s_restart_errors, s_rollbacks, s_rollback_fail;
#define LIVE_TX_NODES ((RAW_RING_BYTES + 4091u) / 4092u)
#ifndef C5VRX_BOARD_SENSAIRSHUTTLE
DMA_ATTR __attribute__((aligned(64))) static dma_descriptor_t s_live_tx_nodes[LIVE_TX_NODES];
#endif
int s_rx_dma_ch = -1, s_tx_dma_ch = -1;
ring_node_t s_rx_nodes[MAX_RING_DESCRIPTORS];
int s_rx_node_count;
static uint32_t s_tx_empty, s_rx_overflow, s_dma_faults, s_bs_overload;
static struct {
    uint32_t calls, not_ready, source_invalid, pointer_invalid, lapped, timed_out;
    uint32_t max_us, max_advance;
} s_control_copy;

#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
/* C5VRX-LCD port (docs/PORT_NOTES.md, "Demod path into RAM"): no PARLIO TX.
 * The same TX BitScrambler runs the unchanged demod program in loopback,
 * memory -> BS -> memory, on a GDMA pair triggered by the otherwise unused
 * UHCI. Its input chain is the raw ring's own descriptors, released one
 * completed RX descriptor at a time (transport_demod_service, every 200 us
 * from the video timer), so RX paces it as PARLIO TX's clock did and the BS
 * never restarts between chunks (its tracker state carries over). Output:
 * the 16-bit words the composite DAC got, into a 32 KiB demod ring that the
 * LCD decoder reads (byte 0 of each word = the 6-bit code). */
#include "video_lcd.h"
#include "hal/gdma_channel.h"
#include "esp_private/gdma.h"
#include "driver/bitscrambler_loopback.h"
static uint32_t rx_active_addr(void);
#define LB_PERI SOC_GDMA_TRIG_PERIPH_UHCI0
#define LB_NODE 2048u
/* Demod (output) ring: 64 KiB = 1.6 ms when memory allows, else 32 KiB
 * (0.8 ms). Board run 19: with 0.8 ms the decoder lost ~4400 lines/s
 * whenever it yielded the CPU for a 1 ms tick. */
#define LB_RING_MAX 65536u
#define LB_NODES_MAX (LB_RING_MAX / LB_NODE)
static unsigned s_lb_bytes = RAW_RING_BYTES;
#define LB_NODES (s_lb_bytes / LB_NODE)
static uint8_t *s_demod_ring;
DMA_ATTR static dma_descriptor_t s_lb_tx[MAX_RING_DESCRIPTORS];
DMA_ATTR static dma_descriptor_t s_lb_rx[LB_NODES_MAX];
static int s_lb_tx_ch = -1, s_lb_rx_ch = -1;
static volatile bool s_lb_running;
static int s_lb_next, s_lb_tail = -1, s_lb_out_idx;
static uint64_t s_lb_out_total;   /* demod bytes written, monotonic across restarts */
static portMUX_TYPE s_lb_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_lb_starts, s_lb_skips, s_lb_restarts, s_lb_released;
/* Feed mode (Pq): 1 = restart only when the DMA has stopped on the previous
 * tail (its descriptor written back and current), 0 = the first version:
 * restart whenever the descriptor FSM reads idle. The FSM is also idle while
 * the data of the current descriptor still moves; a restart then re-reads
 * that descriptor (suspected: the demod stream repeated ~140 samples every
 * ~0.6 ms, board capture 10). */
static volatile uint8_t s_lb_mode = 2;
static volatile bool s_lb_report_holes;   /* Ph: short output nodes as decoder holes (off: unproven) */
static uint64_t s_lb_in_bytes;            /* input bytes linked to the BitScrambler */
static uint32_t s_lb_adv_hist[4];         /* output nodes per service call: <8, 8-11, 12-14, 15 */
static uint32_t s_lb_owner_nodes;         /* output nodes seen complete by their owner bit */
static int64_t s_lb_last_us;
static uint32_t s_lb_max_gap_us;          /* longest time between two service calls */
/* TX lag behind RX in input nodes (run 15: the stream phase walks in steps of
 * one input-ring lap, +-139 samples per line: is the BitScrambler reading
 * nodes RX has already overwritten?). Index = (active - tx) mod n. */
static uint32_t s_lb_lag_hist[MAX_RING_DESCRIPTORS + 1];
static uint32_t s_lb_lag_max;
void transport_lb_holes(int on) { s_lb_report_holes = on != 0; }
/* GDMA burst for the two loopback channels (Pb): 0 single, 1 incr4, 2 incr8,
 * 3 incr16 (+ descriptor bursts when > 0). The IDF loopback driver leaves
 * them single; board run 13 measured the BitScrambler at 45% of real time
 * (out_bytes / in_bytes), so it lapped the RX ring (+139-sample jumps). The
 * receiver's own PARLIO channels use 32-byte bursts. */
static volatile uint8_t s_lb_burst = 2;
static void lb_apply_priority(void);
static void lb_apply_burst(void)
{
    const uint8_t b = s_lb_burst;
    lb_apply_priority();
    if (s_lb_tx_ch >= 0) {
        AHB_DMA.channel[s_lb_tx_ch].out.out_conf0.outdscr_burst_en_chn = b ? 1u : 0u;
        AHB_DMA.channel[s_lb_tx_ch].out.out_conf0.out_data_burst_mode_sel_chn = b;
    }
    if (s_lb_rx_ch >= 0) {
        AHB_DMA.channel[s_lb_rx_ch].in.in_conf0.indscr_burst_en_chn = b ? 1u : 0u;
        AHB_DMA.channel[s_lb_rx_ch].in.in_conf0.in_data_burst_mode_sel_chn = b;
    }
}
/* AHB DMA arbitration. Run 32: with the LCD at 80 MHz its SPI DMA pushed the
 * loopback into lapping the radio ring. Run 34: loopback above the radio
 * (9 vs 5) raised PARLIO RX FIFO overflows from ~4/s to ~20/s and the
 * receiver dropped out. Order now: radio RX 9 > loopback TX/RX 5 > rest
 * (LCD SPI TX) 5, see below. Pa 0: all 0 (hardware default). */
static volatile uint8_t s_lb_prio = 2;   /* run 44: mode 2 + LCD 80 MHz: complete picture, sync ~99 %, 0 lost lines */
static void lb_apply_priority(void)
{
    const int nch = (int)(sizeof(AHB_DMA.channel) / sizeof(AHB_DMA.channel[0]));
    for (int k = 0; k < nch; ++k) {
        AHB_DMA.channel[k].in.in_pri.rx_pri_chn = 0u;
        AHB_DMA.channel[k].out.out_pri.tx_pri_chn = 0u;
    }
    if (!s_lb_prio) return;
    /* Run 37 (all but the radio at 5): the loopback fell 8 nodes behind and
     * lapped. Back to the run-35 order; the LCD init path turns this off
     * while it talks to the panel (run 35: init starved at 0, black panel). */
    /* Runs 33/35/38: every run with the LCD's SPI TX below the loopback TX
     * showed a black panel while the decoder reported good frames (the SPI
     * sends zeros when its DMA is starved). TX channels all stay equal at 0;
     * only the RX side is ordered: radio 9 > loopback 5 > rest 0. */
    if (s_lb_prio == 3u) {
        /* Mode 3: radio 9, everything else (loopback and LCD) 5. Run 37 was
         * black in this mode, but that was the decoder stall fixed later. */
        for (int k = 0; k < nch; ++k) {
            AHB_DMA.channel[k].in.in_pri.rx_pri_chn = 5u;
            AHB_DMA.channel[k].out.out_pri.tx_pri_chn = 5u;
        }
    }
    if (s_lb_prio == 2u) {
        /* Run 43: Pa 1 (radio RX 9, loopback RX 5, every TX 0) blacked the
         * panel: one arbiter for both directions, the LCD's SPI TX starved.
         * Mode 2: the LCD's TX (every TX but the loopback's) as high as the
         * radio; the loopback 5. The LCD averages only ~4 MB/s. */
        for (int k = 0; k < nch; ++k)
            if (k != s_lb_tx_ch) AHB_DMA.channel[k].out.out_pri.tx_pri_chn = 9u;
        if (s_lb_tx_ch >= 0) AHB_DMA.channel[s_lb_tx_ch].out.out_pri.tx_pri_chn = 5u;
    }
    if (s_lb_rx_ch >= 0) AHB_DMA.channel[s_lb_rx_ch].in.in_pri.rx_pri_chn = 5u;
    if (s_rx_dma_ch >= 0 && s_rx_dma_ch != s_lb_rx_ch) AHB_DMA.channel[s_rx_dma_ch].in.in_pri.rx_pri_chn = 9u;
}
int transport_lb_priority_get(void) { return s_lb_prio; }
void transport_lb_priority(int on) { s_lb_prio = (uint8_t)(on < 0 ? 0 : on > 3 ? 3 : on); lb_apply_priority(); }
void transport_lb_burst(int b) { s_lb_burst = (uint8_t)(b < 0 ? 0 : b > 3 ? 3 : b); lb_apply_burst(); }
static uint32_t s_lb_partial, s_lb_eofs, s_lb_stall_restarts;
static uint32_t s_lb_partial_hist[5];      /* short node lengths: 0, <512, <1024, <1536, <2048 */
static uint16_t s_lb_partial_last[8];
static int s_lb_prev_out_idx = -1;   /* output node index one service tick ago */
static bool s_lb_linked;             /* descriptors linked since the last (re)start */
void transport_lb_mode(int mode) { s_lb_mode = (uint8_t)mode; }

static uint64_t lb_head(void)
{
    portENTER_CRITICAL_SAFE(&s_lb_mux);
    const uint64_t bytes = s_lb_out_total;
    portEXIT_CRITICAL_SAFE(&s_lb_mux);
    return bytes / LB_BPS;
}
/* Output nodes the DMA closed short (it does so around every TX restart):
 * the rest of such a node is stale ring data, the stream continues in the
 * next node. Reported as holes so the decoder skips them (board capture 12:
 * ~20% of nodes short, each inserting ~140 stale samples). */
#define LB_HOLES 64u
static uint64_t s_lb_hole_at[LB_HOLES];
static uint32_t s_lb_hole_len[LB_HOLES];
static volatile uint32_t s_lb_hole_n;   /* holes ever produced */
static unsigned lb_holes(uint32_t *seen, uint64_t *at, uint32_t *len, unsigned max)
{
    portENTER_CRITICAL_SAFE(&s_lb_mux);
    const uint32_t n = s_lb_hole_n;
    if (n - *seen > LB_HOLES) *seen = n - LB_HOLES;
    unsigned k = 0;
    while (*seen != n && k < max) {
        at[k] = s_lb_hole_at[*seen % LB_HOLES];
        len[k] = s_lb_hole_len[*seen % LB_HOLES];
        ++*seen;
        ++k;
    }
    portEXIT_CRITICAL_SAFE(&s_lb_mux);
    return k;
}
static video_feed_t s_lb_feed = {.ring_samples = RAW_RING_BYTES / LB_BPS, .stride = LB_BPS, .head = lb_head, .holes = lb_holes};
const video_feed_t *transport_demod_feed(void) { return s_demod_ring && s_lb_starts ? &s_lb_feed : NULL; }

static void lb_find_channels(void)
{
    s_lb_tx_ch = s_lb_rx_ch = -1;
    for (int k = 0; k < 3; ++k) {
        if (AHB_DMA.channel[k].in.in_peri_sel.peri_in_sel_chn == LB_PERI) s_lb_rx_ch = k;
        if (AHB_DMA.channel[k].out.out_peri_sel.peri_out_sel_chn == LB_PERI) s_lb_tx_ch = k;
    }
}

static void lb_stop(void)
{
    s_lb_running = false;
    if (s_lb_tx_ch >= 0) {
        AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_stop_chn = 1;
        AHB_DMA.channel[s_lb_tx_ch].out.out_conf0.out_rst_chn = 1;
        AHB_DMA.channel[s_lb_tx_ch].out.out_conf0.out_rst_chn = 0;
    }
    if (s_lb_rx_ch >= 0) {
        AHB_DMA.channel[s_lb_rx_ch].in.in_link.inlink_stop_chn = 1;
        AHB_DMA.channel[s_lb_rx_ch].in.in_conf0.in_rst_chn = 1;
        AHB_DMA.channel[s_lb_rx_ch].in.in_conf0.in_rst_chn = 0;
    }
}

/* Called with RX running and its descriptors known (s_rx_nodes). */
static esp_err_t lb_start(void)
{
    if (!s_demod_ring) return ESP_OK;   /* no memory: receiver without LCD video */
    lb_find_channels();
    if (s_lb_tx_ch < 0 || s_lb_rx_ch < 0) return ESP_ERR_NOT_FOUND;
    lb_stop();
    lb_apply_burst();
    for (unsigned m = 0; m < LB_NODES; ++m) {
        dma_descriptor_t *d = &s_lb_rx[m];
        memset(d, 0, sizeof(*d));
        d->dw0.size = LB_NODE;
        d->dw0.owner = 1;
        d->buffer = s_demod_ring + m * LB_NODE;
        d->next = &s_lb_rx[(m + 1u) % LB_NODES];
    }
    portENTER_CRITICAL(&s_lb_mux);
    /* Keep the decoder's sample index monotonic: the ring restarts at node 0.
     * The skipped stretch holds no new signal: a hole. */
    const uint64_t before = s_lb_out_total;
    s_lb_out_total = (s_lb_out_total + s_lb_bytes - 1u) / s_lb_bytes * s_lb_bytes;
    if (s_lb_out_total > before) {
        s_lb_hole_at[s_lb_hole_n % LB_HOLES] = (before + LB_BPS - 1u) / LB_BPS;
        s_lb_hole_len[s_lb_hole_n % LB_HOLES] = (uint32_t)(s_lb_out_total / LB_BPS - (before + LB_BPS - 1u) / LB_BPS);
        ++s_lb_hole_n;
    }
    s_lb_out_idx = 0;
    portEXIT_CRITICAL(&s_lb_mux);
    __asm__ __volatile__("fence rw, rw" ::: "memory");
    AHB_DMA.in_link_addr[s_lb_rx_ch].val = (uint32_t)&s_lb_rx[0];
    AHB_DMA.channel[s_lb_rx_ch].in.in_link.inlink_start_chn = 1;
    const int active = ring_node_index(rx_active_addr());
    if (active < 0) return ESP_ERR_INVALID_STATE;
    s_lb_next = active;   /* released once RX completes it */
    s_lb_tail = -1;
    s_lb_prev_out_idx = -1;
    s_lb_linked = false;
    ++s_lb_starts;
    s_lb_running = true;
    return ESP_OK;
}

void transport_demod_service(void)
{
    if (!s_lb_running || s_rx_node_count < 3) return;
    const int64_t now_us = esp_timer_get_time();
    if (s_lb_last_us && now_us - s_lb_last_us > (int64_t)s_lb_max_gap_us) s_lb_max_gap_us = (uint32_t)(now_us - s_lb_last_us);
    s_lb_last_us = now_us;
    const int n = s_rx_node_count;
    const int active = ring_node_index(rx_active_addr());
    if (active < 0) return;
    if (s_lb_tail >= 0) {
        const uint32_t txd = AHB_DMA.channel[s_lb_tx_ch].out.out_dscr_bf0.val;
        const uint32_t b0 = (uint32_t)&s_lb_tx[0];
        if (txd >= b0 && txd < b0 + (uint32_t)n * sizeof(dma_descriptor_t)) {
            const int t = (int)((txd - b0) / sizeof(dma_descriptor_t));
            /* parked at the tail = caught up (lag 0) */
            const bool idle = AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_park_chn && t == s_lb_tail;
            const uint32_t lag = idle ? 0u : (uint32_t)((active - t + n) % n);
            ++s_lb_lag_hist[lag];
            if (lag > s_lb_lag_max) s_lb_lag_max = lag;
        }
    }
    /* Release only up to the node before the active one: the GDMA may have
     * fetched descriptor x while still writing x-1 (one node = ~100 us of
     * latency for certainty). */
    const int done = (active - 1 + n) % n;
    int pending = (done - s_lb_next + n) % n;
    if (pending > n - 3) {
        /* Released too late (the oldest completed descriptors are about to
         * be overwritten): continue from the newest two. Picture glitch. */
        ++s_lb_skips;
        s_lb_next = (done - 2 + n) % n;
        pending = 2;
    }
    if (pending) {
        const int first = s_lb_next;
        int prev = -1;
        for (int i = 0; i < pending; ++i) {
            const int k = (first + i) % n;
            dma_descriptor_t *d = &s_lb_tx[k];
            d->dw0.size = s_rx_nodes[k].length;
            d->dw0.length = s_rx_nodes[k].length;
            d->dw0.suc_eof = 0;   /* never end the stream: the BS keeps its state */
            d->dw0.owner = 1;
            d->buffer = s_rx_nodes[k].buffer;
            d->next = NULL;
            s_lb_in_bytes += s_rx_nodes[k].length;
            if (prev >= 0) s_lb_tx[prev].next = d;
            prev = k;
        }
        __asm__ __volatile__("fence rw, rw" ::: "memory");
        const int old_tail = s_lb_tail;
        if (s_lb_tail < 0) {
            AHB_DMA.out_link_addr[s_lb_tx_ch].val = (uint32_t)&s_lb_tx[first];
            AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_start_chn = 1;
        } else {
            s_lb_tx[s_lb_tail].next = &s_lb_tx[first];
            __asm__ __volatile__("fence rw, rw" ::: "memory");
        }
        s_lb_tail = prev;
        s_lb_next = done;
        s_lb_released += (uint32_t)pending;
        (void)old_tail;
        s_lb_linked = true;
    }
    /* Mode 1: restart only a DMA that has really stopped: no output node
     * completed during the whole last service tick (200 us; a node takes
     * ~51 us at real time) and the descriptor FSM idle. Then the old tail's
     * data is long gone and the restart can only fetch its new next. */
    const uint32_t cur_out = AHB_DMA.channel[s_lb_rx_ch].in.in_dscr_bf0.val;
    if (s_lb_mode == 1 && s_lb_tail >= 0 && s_lb_prev_out_idx >= 0 &&
        AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_park_chn) {
        const uint32_t base0 = (uint32_t)&s_lb_rx[0];
        const int o = cur_out >= base0 && cur_out < base0 + LB_NODES * sizeof(dma_descriptor_t) ?
                      (int)((cur_out - base0) / sizeof(dma_descriptor_t)) : -1;
        if (o == s_lb_prev_out_idx && s_lb_linked && s_lb_tx[s_lb_tail].dw0.owner == 1) {
            /* new descriptors linked, the tail not consumed: stopped before them */
            s_lb_linked = false;
            AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_restart_chn = 1;
            ++s_lb_restarts;
            ++s_lb_stall_restarts;
        }
    }
    /* Mode 2: the DMA latched a NULL next (out_dscr 0) on a descriptor that
     * is not the newest tail, and its FSM is idle: it stopped at an old tail
     * before the descriptors linked since. Restart at once. */
    if (s_lb_mode == 2 && s_lb_tail >= 0 && s_lb_linked &&
        AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_park_chn &&
        AHB_DMA.channel[s_lb_tx_ch].out.out_dscr.val == 0u &&
        AHB_DMA.channel[s_lb_tx_ch].out.out_dscr_bf0.val != (uint32_t)&s_lb_tx[s_lb_tail]) {
        AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_restart_chn = 1;
        s_lb_linked = false;
        ++s_lb_restarts;
    }
    /* Mode 0 (first version): parked at the end of the chain, re-read the
     * tail's next. */
    if (s_lb_mode == 0 && s_lb_tail >= 0 && AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_park_chn) {
        AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_restart_chn = 1;
        ++s_lb_restarts;
    }
    /* Output nodes: the DMA clears a node's owner bit when it has written it
     * back complete (length valid). Walk those in order; bf0 alone also
     * counted a node still being written (descriptor prefetch). */
    unsigned adv = 0;
    int idx = s_lb_out_idx;
    while (adv < LB_NODES && s_lb_rx[idx].dw0.owner == 0) {
        dma_descriptor_t *rd = &s_lb_rx[idx];
        const unsigned len = rd->dw0.length;
        if (len != LB_NODE) {
            ++s_lb_partial;
            ++s_lb_partial_hist[len == 0 ? 0 : len < 512 ? 1 : len < 1024 ? 2 : len < 1536 ? 3 : 4];
            s_lb_partial_last[s_lb_partial % 8u] = (uint16_t)len;
            if (s_lb_report_holes) {
                const uint64_t start = s_lb_out_total + (uint64_t)adv * LB_NODE;
                const uint64_t at = (start + len + 1u) / 2u, end = (start + LB_NODE) / 2u;
                if (end > at) {
                    portENTER_CRITICAL_SAFE(&s_lb_mux);
                    s_lb_hole_at[s_lb_hole_n % LB_HOLES] = at;
                    s_lb_hole_len[s_lb_hole_n % LB_HOLES] = (uint32_t)(end - at);
                    ++s_lb_hole_n;
                    portEXIT_CRITICAL_SAFE(&s_lb_mux);
                }
            }
        }
        if (rd->dw0.suc_eof) ++s_lb_eofs;
        rd->dw0.length = 0;
        rd->dw0.suc_eof = 0;
        rd->dw0.owner = 1;
        idx = (idx + 1) % (int)LB_NODES;
        ++adv;
    }
    ++s_lb_adv_hist[adv < 8 ? 0 : adv < 12 ? 1 : adv < 15 ? 2 : 3];
    if (adv) {
        s_lb_owner_nodes += adv;
        portENTER_CRITICAL_SAFE(&s_lb_mux);
        s_lb_out_total += (uint64_t)adv * LB_NODE;
        portEXIT_CRITICAL_SAFE(&s_lb_mux);
        s_lb_out_idx = idx;
    }
    {
        const uint32_t base = (uint32_t)&s_lb_rx[0];
        if (cur_out >= base && cur_out < base + LB_NODES * sizeof(dma_descriptor_t))
            s_lb_prev_out_idx = (int)((cur_out - base) / sizeof(dma_descriptor_t));
    }
}
#endif

void sync_dma_c2m(const void *addr, size_t size)
{
    if (!addr || !size) return;
    uint32_t start = (uint32_t)addr & ~63u, end = ((uint32_t)addr + size + 63u) & ~63u;
    (void)esp_cache_msync((void *)start, end - start,
                          ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

void sync_dma_m2c(const void *addr, size_t size)
{
    if (!addr || !size) return;
    uint32_t start = (uint32_t)addr & ~63u, end = ((uint32_t)addr + size + 63u) & ~63u;
    (void)esp_cache_msync((void *)start, end - start,
                          ESP_CACHE_MSYNC_FLAG_DIR_M2C | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}

#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
/* LCD port: "TX" is the BitScrambler loopback; enabling is bookkeeping, the
 * DMA starts in start_rings_tail and stops here. */
static esp_err_t enable_tx(void) { s_tx_enabled = true; return ESP_OK; }
static esp_err_t disable_tx(void) { lb_stop(); s_tx_enabled = false; return ESP_OK; }
#else
static esp_err_t enable_tx(void)
{
    esp_err_t err = parlio_tx_unit_enable(s_tx);
    if (err == ESP_OK) s_tx_enabled = true;
    return err;
}

static esp_err_t disable_tx(void)
{
    esp_err_t err = parlio_tx_unit_disable(s_tx);
    if (err == ESP_OK) s_tx_enabled = false;
    return err;
}
#endif

static esp_err_t prepare_rx(void)
{
    const parlio_rx_unit_config_t cfg = {
        .trans_queue_depth = 1u,
        .max_recv_size = sizeof(s_raw_ring),
        .dma_burst_size = 32u,
        .data_width = 8u,
        .clk_src = PARLIO_CLK_SRC_DEFAULT,
        .exp_clk_freq_hz = IQ_RATE_HZ,
        .clk_in_gpio_num = -1,
        .clk_out_gpio_num = -1,
        .valid_gpio_num = -1,
        /* Share MODEM_DIAG routing's GPIO27 I-LSB / GPIO2 Q-sign pin order. */
        .data_gpio_nums = RF_IQ_GPIO_NUMS,
        .flags = {.free_clk = true, .clk_gate_en = false, .allow_pd = false},
    };
    esp_err_t err = parlio_new_rx_unit(&cfg, &s_rx);
    if (err != ESP_OK) return err;
    const parlio_rx_soft_delimiter_config_t delim = {
        .sample_edge = PARLIO_SAMPLE_EDGE_POS,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
        .eof_data_len = sizeof(s_raw_ring),
        .timeout_ticks = 0u,
    };
    err = parlio_new_rx_soft_delimiter(&delim, &s_rx_delimiter);
    if (err != ESP_OK) return err;
    err = parlio_rx_unit_enable(s_rx, false);
    if (err == ESP_OK) s_rx_enabled = true;
    return err;
}

#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
static esp_err_t prepare_tx(void)
{
    /* 64 KiB only if 32 KiB of internal RAM stay free for the receiver
     * (run 20 ran with heap_min 41 KB). */
    if (heap_caps_get_largest_free_block(MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL) >= LB_RING_MAX &&
        heap_caps_get_free_size(MALLOC_CAP_INTERNAL) >= LB_RING_MAX + 32768u) {
        s_demod_ring = heap_caps_aligned_alloc(64, LB_RING_MAX, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (s_demod_ring) s_lb_bytes = LB_RING_MAX;
    }
    if (!s_demod_ring) {
        /* 32 KiB: a power of two (the decoder masks), whatever the radio ring is */
        s_demod_ring = heap_caps_aligned_alloc(64, 32768u, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        s_lb_bytes = 32768u;
    }
    if (s_demod_ring) memset(s_demod_ring, 0, s_lb_bytes);
    s_lb_feed.ring = s_demod_ring;
    s_lb_feed.ring_samples = s_lb_bytes / LB_BPS;
    esp_err_t err = bitscrambler_loopback_create(&s_bs, SOC_BITSCRAMBLER_ATTACH_UHCI, LB_NODE);
    if (err != ESP_OK) return err;
    s_bs_enabled = true;   /* loopback_create enabled it */
    printf("DEMOD_LOOPBACK bs=TX loopback trigger=UHCI demod_ring=%u%s heap_internal=%u\n",
           s_demod_ring ? s_lb_bytes : 0u, s_demod_ring ? "" : " (no memory: no LCD video)",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    return enable_tx();
}
#else
static esp_err_t prepare_tx(void)
{
    parlio_tx_unit_config_t cfg = {
        .clk_src = PARLIO_CLK_SRC_DEFAULT,
        .clk_in_gpio_num = -1,
        .output_clk_freq_hz = 40000000u,
        .data_width = 8u,
        .clk_out_gpio_num = -1,
        .valid_gpio_num = -1,
        .trans_queue_depth = 1u,
        .max_transfer_size = sizeof(s_raw_ring),
        .dma_burst_size = 32u,
        .shift_edge = PARLIO_SHIFT_EDGE_NEG,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_LSB,
    };
    for (unsigned k = 0; k < 8u; ++k) cfg.data_gpio_nums[k] = s_dac_gpio[k];
#if defined(HWX_NO_DAC) || defined(C5VRX_BOARD_SENSAIRSHUTTLE)
    /* Hardware experiment without the resistor DAC, or the SensairShuttle
     * LCD port (no composite output): TX runs on no pads. */
    for (unsigned k = 0; k < 8u; ++k) cfg.data_gpio_nums[k] = -1;
#endif
    if (experimental_clock_d10()) {
        cfg.clk_out_gpio_num = 10;
        cfg.data_gpio_nums[2] = 7;
    }
    /* The driver owns these pads through menu and halted restarts. Data
     * shifts on falling edges; capture on rising edges (verify on hardware).
     * Clock can stop with TX: external capture must tolerate interruptions. */
    esp_err_t err = parlio_new_tx_unit(&cfg, &s_tx);
    if (err != ESP_OK) return err;
    const bitscrambler_config_t bs = {.dir = BITSCRAMBLER_DIR_TX, .attach_to = SOC_BITSCRAMBLER_ATTACH_PARL_IO};
    err = bitscrambler_new(&bs, &s_bs);
    if (err != ESP_OK) return err;
    printf("SAMPLE_CLOCK enabled=%u gpio=%d hz=%u dac_bit2_gpio=%d\n",
           experimental_clock_d10(), cfg.clk_out_gpio_num,
           experimental_clock_d10() ? 40000000u : 0u, cfg.data_gpio_nums[2]);
    return enable_tx();
}
#endif

static esp_err_t start_rx(void)
{
    esp_err_t err = parlio_rx_soft_delimiter_start_stop(s_rx, s_rx_delimiter, true);
    if (err != ESP_OK) return err;
    const parlio_receive_config_t cfg = {
        .delimiter = s_rx_delimiter,
        .flags = {.partial_rx_en = true, .indirect_mount = false},
    };
    return parlio_rx_unit_receive(s_rx, s_raw_ring, sizeof(s_raw_ring), &cfg);
}

/* Use an owned fixed raw-ring TX chain, just as the menu uses an owned
 * raster chain. Re-submitting IDF loop transactions after repeated P hung
 * in its unbounded FIFO-ready spin. This chain never remounts driver loop
 * buffers, and the readiness wait yields with a bounded deadline. */
#ifndef C5VRX_BOARD_SENSAIRSHUTTLE
static esp_err_t start_tx(void)
{
    size_t offset = 0;
    for (unsigned k = 0; k < LIVE_TX_NODES; ++k) {
        dma_descriptor_t *d = &s_live_tx_nodes[k];
        size_t length = sizeof(s_raw_ring) - offset;
        if (length > 4092u) length = 4092u;
        memset(d, 0, sizeof(*d));
        d->dw0.size = length;
        d->dw0.length = length;
        d->dw0.owner = 1;
        d->buffer = s_raw_ring + offset;
        d->next = &s_live_tx_nodes[(k + 1u) % LIVE_TX_NODES];
        offset += length;
    }
    sync_dma_c2m(s_live_tx_nodes, sizeof(s_live_tx_nodes));
    parlio_ll_tx_enable_clock(&PARL_IO, false);
    parlio_ll_tx_reset_clock(&PARL_IO);
    parlio_ll_tx_reset_fifo(&PARL_IO);
    parlio_ll_tx_set_idle_data_value(&PARL_IO, DAC_IDLE_CODE);
    parlio_ll_tx_set_eof_condition(&PARL_IO, PARLIO_LL_TX_EOF_COND_DATA_LEN);
    parlio_ll_tx_set_trans_bit_len(&PARL_IO, 1);
    __asm__ __volatile__("fence iorw, iorw" ::: "memory");
    AHB_DMA.out_link_addr[s_tx_dma_ch].val = (uint32_t)&s_live_tx_nodes[0];
    AHB_DMA.channel[s_tx_dma_ch].out.out_link.outlink_start_chn = 1;
    int64_t deadline = esp_timer_get_time() + 20000;
    while (!parlio_ll_tx_is_ready(&PARL_IO)) {
        if (esp_timer_get_time() >= deadline) return ESP_ERR_TIMEOUT;
        vTaskDelay(1);   /* taskYIELD alone would still starve lower-priority IDLE */
    }
    parlio_ll_tx_start(&PARL_IO, true);
    parlio_ll_tx_enable_clock(&PARL_IO, true);
    return ESP_OK;
}
#endif

/* The CPU LUT port follows lut_mode (ESP32-C5 TRM 44.3.1). On this
 * board, writes/readback under RUN or PAUSE fail; HALT with the normal
 * load/reset/start sequence succeeds. Do not claim a seamless live update. */
static uint16_t s_lut_live[1024];   /* what the LUT RAM holds */
static bool s_lut_known;            /* shadow valid: the verified decoder's LUT16 */
/* IDF V1 image: 3 header words, 8 instructions of 9 words, LUT16.
 * Reuse the target LUT storage; only the 300-byte prefix is additional.
 * Prepare before halting so the driver writes the target exactly once. */
typedef struct {
    uint32_t prefix[3u + 8u * 9u];
    uint16_t lut[1024];
} tracker_image_t;
static tracker_image_t s_program_work;
#define s_lut_work s_program_work.lut
_Static_assert(offsetof(tracker_image_t, lut) == 300u, "BitScrambler V1 LUT offset");
static uint32_t s_lut_writes, s_lut_verify_fail;
static bool resume_live(const uint16_t *restore_lut);
static transport_guard_t s_switch_guard;

static void select_lut_entry(void *ctx, unsigned entry)
{
    (void)ctx;
    BITSCRAMBLER.lut_cfg[BITSCRAMBLER_DIR_TX].cfg0.lut_idx = entry;
    __asm__ __volatile__("fence iorw, iorw" ::: "memory");
}

static uint32_t read_lut_entry(void *ctx)
{
    (void)ctx;
    return BITSCRAMBLER.lut_cfg[BITSCRAMBLER_DIR_TX].cfg1.lut;
}

/* Apply one complete target using the normal pipeline restart. Copy the
 * shadow only after the halted RAM verifies; a failed load resumes baseline
 * video instead of repeatedly retrying writes under the running core. */
static int64_t stage_now(void);
static void stage_note(int stage, int64_t us);
static void stage_hooks(void) { tr_hook_now = stage_now; tr_hook_note = stage_note; }

static uint32_t s_prog_verify_fail;

static bool program_words(const uint8_t *bin, const uint8_t **inst)
{
    /* bitscrambler_program_hdr_t (esp_driver_bitscrambler): version, hw_rev,
     * hdr_len (words), inst_ct, ... */
    if (bin[0] != 1u || bin[2] != 3u || bin[3] != 8u || bin[4] != 0u || bin[5] != 2u || bin[6] != 1u)
        return false;
    *inst = bin + (size_t)bin[2] * 4u;
    return true;
}

/* The analog profile has already changed its filter; restart the same
 * decoder image through the shared guard and verified rollback coordinator. */
bool transport_restart_profile(void)
{
    if (s_transport_fault || !s_lut_known || !s_started || s_menu_active ||
        !transport_guard_ready(&s_switch_guard, esp_timer_get_time())) return false;
    stage_hooks();
    const bool ok = resume_live(demod_table(s_demod));
    transport_guard_mark(&s_switch_guard, esp_timer_get_time());
    return ok;
}

uint32_t transport_switch_wait_ms(void)
{
    int64_t now = esp_timer_get_time();
    return transport_guard_ready(&s_switch_guard, now) ? 0 :
           (uint32_t)((TRANSPORT_SWITCH_GAP_US - (now - s_switch_guard.last_switch_us) + 999) / 1000);
}

const char *transport_demod_name(uint8_t d)
{
    return d == TRANSPORT_DEMOD_U85Q ? U85Q_MODEL_ID : d == TRANSPORT_DEMOD_U50P64 ? U50P64_MODEL_ID :
           d == TRANSPORT_DEMOD_D32 ? D32_MODEL_ID : P64_MODEL_ID;
}
const char *transport_demod_short(uint8_t d)
{
    return d == TRANSPORT_DEMOD_U85Q ? "U85Q" : d == TRANSPORT_DEMOD_U50P64 ? "U50" :
           d == TRANSPORT_DEMOD_D32 ? "D32" : "P64";
}
const char *transport_program_name(void) { return transport_demod_name(s_demod); }
uint8_t transport_demod(void) { return s_demod; }
/* The live, verified decoder's LUT16 (without the OUTPUT scaling) and its
 * token width, for the picture measure (picture_sync.h); NULL while unknown. */
const uint16_t *transport_decoder_lut(unsigned *token_bits)
{
    if (!s_lut_known || s_transport_fault || !s_started) return NULL;
    *token_bits = s_verified_demod == TRANSPORT_DEMOD_U85Q || s_verified_demod == TRANSPORT_DEMOD_D32 ? 5u : 4u;
    return demod_table(s_verified_demod);
}

/* Select the decoder: at once while the menu owns TX or before the first
 * start, else a verified restart behind the shared guard. A failed restart
 * rolls back to the last verified decoder (restart_stage). */
bool transport_set_demod(uint8_t d)
{
    if (s_transport_fault || d >= TRANSPORT_DEMODS) return false;
    if (d == s_demod) return true;
    if (s_menu_active || !s_started) { s_demod = d; return true; }
    if (!transport_guard_ready(&s_switch_guard, esp_timer_get_time())) return false;
    s_demod = d;
    const bool ok = resume_live(demod_table(d));
    transport_guard_mark(&s_switch_guard, esp_timer_get_time());
    return ok;
}
bool transport_live(void) { return s_started; }
bool transport_faulted(void) { return s_transport_fault; }
uint32_t transport_restart_errors(void) { return s_restart_errors; }
unsigned transport_output(void) { return s_output; }
const char *transport_output_name(void)
{
    static const char *const names[OUTPUT_LEVELS] = {
        "1.0x", "1.5x", "2.0x", "2.5x", "3.0x", "3.5x", "4.0x", "4.5x", "5.0x", "0.5x"
    };
    const unsigned word = output_word();
    if (output_is_affine(word)) {
        static char name[24];
        const unsigned g = output_affine_gain_q3(word) * 125u;   /* gain x1000 */
        snprintf(name, sizeof(name), "AUTO %u.%02ux", g / 1000u, g % 1000u / 10u);
        return name;
    }
    return names[s_output];
}
unsigned transport_output_word(void) { return s_have_verified ? s_verified_output : 0u; }
/* AUTO OUTPUT: apply an affine word (0: back to the manual level) by the
 * same verified restart and guard as a manual change. Refused while a manual
 * level other than 1.0x is selected: the operator's choice wins. */
bool transport_set_output_affine(unsigned word)
{
    if (s_transport_fault || (word && !output_is_affine(word)) || (word && s_output != 0u)) return false;
    if (word == s_affine) return true;
    if (s_menu_active || !s_started) { s_affine = word; return true; }
    if (!transport_guard_ready(&s_switch_guard, esp_timer_get_time())) return false;
    s_affine = word;
    bool ok = resume_live(s_lut_known ? demod_table(s_demod) : NULL);
    transport_guard_mark(&s_switch_guard, esp_timer_get_time());
    return ok;
}
bool transport_set_output(unsigned level)
{
    if (s_transport_fault || level >= OUTPUT_LEVELS) return false;
    if (level == s_output) return true;
    /* A manual change starts from the manual level: AUTO measures again. */
    if (s_menu_active || !s_started) { s_output = level; s_affine = 0u; return true; }
    if (!transport_guard_ready(&s_switch_guard, esp_timer_get_time())) return false;
    s_output = level;
    s_affine = 0u;
    bool ok = resume_live(s_lut_known ? demod_table(s_demod) : NULL);
    transport_guard_mark(&s_switch_guard, esp_timer_get_time());
    return ok;
}

/* Selected configuration stays separate from the last fully verified live
 * configuration. Publication waits for both DMA starts, including readback
 * of the complete program and LUT on boot/menu/rollback as well as OUTPUT/format changes. */
typedef struct {
    const uint8_t *program;
    unsigned output, clipped;
} restart_t;

static bool stop_part(void *ctx, tr_part_t part)
{
    (void)ctx;
    esp_err_t err = part == TR_TX ? disable_tx() : part == TR_BS ? bitscrambler_disable(s_bs) :
                    parlio_rx_unit_disable(s_rx);
    if (err != ESP_OK) printf("TRANSPORT teardown part=%d error=%s\n", part, esp_err_to_name(err));
    return err == ESP_OK;
}
/* Where a restart's picture gap goes (T TRANSPORT_STAGES_US, range audit
 * PR #230): the last restart's time per stage. */
static uint32_t s_stage_us[TR_STAGES], s_quiesce_us;
static int64_t stage_now(void) { return esp_timer_get_time(); }
static void stage_note(int stage, int64_t us)
{
    if (stage < 0) s_quiesce_us = (uint32_t)us;
    else if (stage < TR_STAGES) s_stage_us[stage] = (uint32_t)us;
}
static bool quiesce(void *ctx)
{
    bool ok = tr_stop_parts(ctx, stop_part, &s_tx_enabled, &s_bs_enabled, &s_rx_enabled, true);
    s_started = false;
    s_rx_node_count = 0; /* observers cannot consume stopped/stale DMA */
    return ok;
}

static esp_err_t start_rings_tail(void);
static bool restart_stage(void *ctx, tr_stage_t stage, bool rollback)
{
    restart_t *r = ctx;
    if (stage == TR_BS_ENABLE && rollback) {
        if (output_is_affine(s_verified_output)) { s_output = 0u; s_affine = s_verified_output; }
        else { s_output = s_verified_output; s_affine = 0u; }
        r->output = s_verified_output;
        s_demod = s_verified_demod;   /* its program goes with the verified LUT below */
        r->program = tracker_program();
        const uint8_t *inst;
        if (!program_words(r->program, &inst)) return false;
        memcpy(s_program_work.prefix, r->program, sizeof(s_program_work.prefix));
        memcpy(s_lut_work, s_lut_live, sizeof(s_lut_work));
    }
    esp_err_t err = ESP_OK;
    switch (stage) {
    case TR_BS_ENABLE:
        err = bitscrambler_enable(s_bs);
        if (err == ESP_OK) s_bs_enabled = true;
        break;
    case TR_PROGRAM_LOAD:
        err = bitscrambler_load_program(s_bs, &s_program_work);
        if (err == ESP_OK) s_lut_writes += TRANSPORT_LUT_ENTRIES;
        break;
    case TR_INSTRUCTION_VERIFY: {
        const uint8_t *inst;
        if (!program_words(r->program, &inst)) { ++s_prog_verify_fail; return false; }
        bool verified = true;
        for (unsigned i = 0; i < 8u; ++i)
            for (unsigned w = 0; w < BITSCRAMBLER_LL_INST_LEN_WORDS; ++w) {
                uint32_t expected;
                memcpy(&expected, inst + (i * BITSCRAMBLER_LL_INST_LEN_WORDS + w) * 4u, 4);
                /* Instructions have 257 bits: only bit 0 of word 8 exists. */
                uint32_t mask = w == 8u ? 1u : UINT32_MAX;
                uint32_t actual = bitscrambler_ll_instmem_read(&BITSCRAMBLER, BITSCRAMBLER_DIR_TX, i, w);
                if ((actual & mask) != (expected & mask)) { ++s_prog_verify_fail; verified = false; }
            }
        if (!verified) {
            printf("TRANSPORT restart instruction_verify failed rollback=%u\n", rollback);
            return false;
        }
        break;
    }
    case TR_LUT_VERIFY:
        if (!transport_lut_verify(s_lut_work, NULL, select_lut_entry, read_lut_entry, &s_lut_verify_fail)) {
            printf("TRANSPORT restart lut_verify failed rollback=%u\n", rollback);
            return false;
        }
        break;
    case TR_BS_RESET: err = bitscrambler_reset(s_bs); break;
    case TR_BS_START: err = bitscrambler_start(s_bs); break;
    case TR_RX_ENABLE:
        err = parlio_rx_unit_enable(s_rx, false);
        if (err == ESP_OK) s_rx_enabled = true;
        break;
    case TR_TX_ENABLE:
        err = enable_tx();
        break;
    case TR_RX_START: err = start_rx(); break;
    case TR_TX_START: err = start_rings_tail(); break;
    default: return false;
    }
    if (err != ESP_OK)
        printf("TRANSPORT restart stage=%d rollback=%u error=%s\n", stage, rollback, esp_err_to_name(err));
    return err == ESP_OK;
}


static int find_dma(bool rx)
{
    for (int k = 0; k < 3; ++k) {
        if (rx && AHB_DMA.channel[k].in.in_peri_sel.peri_in_sel_chn == 9) return k;
        if (!rx && AHB_DMA.channel[k].out.out_peri_sel.peri_out_sel_chn == 9) return k;
    }
    return -1;
}

/* Clear suc_eof on every ring descriptor: the ring becomes endless. */
static int clear_eof(int ch, bool rx)
{
    if (ch < 0 || ch >= 3) return 0;
    uint32_t first = rx ? AHB_DMA.channel[ch].in.in_dscr_bf0.val : AHB_DMA.channel[ch].out.out_dscr_bf0.val;
    if (first < 0x40800000u || first >= 0x40860000u) return 0;
    dma_descriptor_t *d = (dma_descriptor_t *)(uintptr_t)first;
    int count = 0;
    while (d && count < MAX_RING_DESCRIPTORS) {
        d->dw0.suc_eof = 0;
        sync_dma_c2m(d, sizeof(*d));
        if (rx) {
            s_rx_nodes[count].dscr = d;
            s_rx_nodes[count].buffer = (uint8_t *)d->buffer;
            s_rx_nodes[count].length = d->dw0.size ? d->dw0.size : CONTROL_BYTES;
        }
        d = d->next;
        ++count;
        if ((uintptr_t)d == first) break;
    }
    if (rx) s_rx_node_count = count;
    __asm__ __volatile__("fence rw, rw" ::: "memory");
    return count;
}

static void quiet_interrupts(void)
{
    for (int k = 0; k < 3; ++k) { AHB_DMA.in_intr[k].ena.val = 0; AHB_DMA.out_intr[k].ena.val = 0; }
    PARL_IO.int_ena.val = 0;
    /* External-enable EOF selection: soft-delimiter RX never stalls on EOF. */
    PARL_IO.rx_genrl_cfg.rx_eof_gen_sel = 1;
}

/* RX first, TX three quarters of a ring later (nominal614us). Compared with
 * half a ring this buys8192 bytes for whole-descriptor/write-history guards,
 * for205us more video latency and no extra memory. */
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
static esp_err_t start_rings_tail(void)
{
    quiet_interrupts();
    s_rx_dma_ch = find_dma(true);
    if (s_rx_dma_ch < 0) return ESP_ERR_NOT_FOUND;
    if (clear_eof(s_rx_dma_ch, true) < 3) return ESP_ERR_INVALID_STATE;
    const esp_err_t err = lb_start();
    PARL_IO.int_clr.val = UINT32_MAX;
    AHB_DMA.in_intr[s_rx_dma_ch].clr.val = UINT32_MAX;
    BITSCRAMBLER.state[BITSCRAMBLER_DIR_TX].val = 1u << 31;
    return err;
}
#else
static esp_err_t start_rings_tail(void)
{
    quiet_interrupts();
    /* Make RX endless BEFORE any wait for TX. start_tx may wait/yield for
     * FIFO readiness; deferring this until afterward could let RX reach EOF. */
    s_rx_dma_ch = find_dma(true);
    if (s_rx_dma_ch < 0) return ESP_ERR_NOT_FOUND;
    const int rx_channel = s_rx_dma_ch;
    if (clear_eof(s_rx_dma_ch, true) < 3) return ESP_ERR_INVALID_STATE;
    esp_rom_delay_us((uint64_t)LIVE_PIPELINE_LAG_BYTES * 1000000ULL / IQ_RATE_HZ);
    s_tx_dma_ch = find_dma(false);
    if (s_tx_dma_ch < 0) return ESP_ERR_NOT_FOUND;
    const int tx_channel = s_tx_dma_ch;
    esp_err_t err = start_tx();
    if (err != ESP_OK) return err;
    int rx_after = find_dma(true), tx_after = find_dma(false);
    if (rx_after < 0 || tx_after < 0) return ESP_ERR_NOT_FOUND;
    if (rx_after != rx_channel || tx_after != tx_channel) return ESP_ERR_INVALID_STATE;
    quiet_interrupts();
    if (clear_eof(s_tx_dma_ch, false) < 1)
        return ESP_ERR_INVALID_STATE;
    PARL_IO.int_clr.val = UINT32_MAX;
    if (s_rx_dma_ch >= 0) AHB_DMA.in_intr[s_rx_dma_ch].clr.val = UINT32_MAX;
    if (s_tx_dma_ch >= 0) AHB_DMA.out_intr[s_tx_dma_ch].clr.val = UINT32_MAX;
    BITSCRAMBLER.state[BITSCRAMBLER_DIR_TX].val = 1u << 31;
    return ESP_OK;
}
#endif

esp_err_t transport_start(void)
{
    memset(s_raw_ring, 0, sizeof(s_raw_ring));
    sync_dma_c2m(s_raw_ring, sizeof(s_raw_ring));
    esp_err_t err = prepare_rx();
    if (err == ESP_OK) err = prepare_tx();
    if (err != ESP_OK) {
        (void)quiesce(NULL);
        s_transport_fault = true;
        return err;
    }
    return resume_live(NULL) ? ESP_OK : ESP_FAIL;
}

/* Live -> menu: the raster takes TX, but RX keeps collecting IQ for filter,
 * DC and profile calibration. Full recovery quiesce stops RX as well. */
void transport_stop_tx(void)
{
    bool ok = tr_stop_parts(NULL, stop_part, &s_tx_enabled, &s_bs_enabled, &s_rx_enabled, false);
    s_started = false;
    if (!ok) {
        s_transport_fault = true;
        printf("TRANSPORT ERROR: teardown failed; live recovery latched OFF, USB remains available\n");
    }
}

/* Start a standalone descriptor chain (menu raster) on the TX GDMA. */
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
void transport_start_chain(dma_descriptor_t *first) { (void)first; }   /* LCD port: no composite chain */
void transport_stop_chain(void) {}
#else
void transport_start_chain(dma_descriptor_t *first)
{
    if (s_transport_fault || enable_tx() != ESP_OK) return;
    s_tx_dma_ch = find_dma(false);
    if (s_tx_dma_ch < 0) { (void)disable_tx(); s_transport_fault = true; return; }
    AHB_DMA.out_intr[s_tx_dma_ch].ena.val = 0;
    AHB_DMA.out_intr[s_tx_dma_ch].clr.val = UINT32_MAX;
    PARL_IO.int_ena.val = 0;
    parlio_ll_tx_enable_clock(&PARL_IO, false);
    parlio_ll_tx_reset_clock(&PARL_IO);
    parlio_ll_tx_reset_fifo(&PARL_IO);
    parlio_ll_tx_set_idle_data_value(&PARL_IO, DAC_IDLE_CODE);
    parlio_ll_tx_set_eof_condition(&PARL_IO, PARLIO_LL_TX_EOF_COND_DATA_LEN);
    parlio_ll_tx_set_trans_bit_len(&PARL_IO, 1);
    __asm__ __volatile__("fence rw, rw" ::: "memory");
    AHB_DMA.out_link_addr[s_tx_dma_ch].val = (uint32_t)first;
    AHB_DMA.channel[s_tx_dma_ch].out.out_link.outlink_start_chn = 1;
    /* Wait up to 50 ms, yielding; PARLIO outputs the idle code meanwhile. */
    int64_t deadline = esp_timer_get_time() + 50000;
    while (!parlio_ll_tx_is_ready(&PARL_IO) && esp_timer_get_time() < deadline) vTaskDelay(1);
    if (!parlio_ll_tx_is_ready(&PARL_IO)) {
        (void)disable_tx(); s_transport_fault = true;
        printf("TRANSPORT ERROR: menu TX timeout, USB remains available\n");
        return;
    }
    parlio_ll_tx_start(&PARL_IO, true);
    parlio_ll_tx_enable_clock(&PARL_IO, true);
}

void transport_stop_chain(void)
{
    if (s_tx_enabled && disable_tx() != ESP_OK) s_transport_fault = true;
}
#endif

/* Menu -> live: the exact boot topology again. */
static bool resume_live(const uint16_t *restore_lut)
{
    if (s_transport_fault) return false;
    stage_hooks();
    restart_t r = {.program = tracker_program(), .output = output_word()};
    const uint8_t *program_inst;
    if (!program_words(r.program, &program_inst)) return false;
    memcpy(s_program_work.prefix, r.program, sizeof(s_program_work.prefix));
    if (!restore_lut) restore_lut = demod_table(s_demod);
    if (restore_lut == s_lut_live) {
        memcpy(s_lut_work, s_lut_live, sizeof(s_lut_work));
        r.clipped = s_output_clipped;
    } else {
        const uint8_t *inst;
        if (!program_words(r.program, &inst) || r.program[6] != 1u) return false;
        for (unsigned i = 0; i < 1024u; ++i) {
            bool clipped;
            s_lut_work[i] = output_entry(restore_lut[i], r.output, &clipped);
            r.clipped += clipped;
        }
    }
    tr_result_t result = tr_restart(&r, quiesce, restart_stage, s_have_verified);
    if (result != TR_APPLIED) ++s_restart_errors;
    if (result == TR_LATCHED) {
        ++s_rollback_fail;
        s_transport_fault = true;
        s_lut_known = false;
        printf("TRANSPORT ERROR: verified recovery failed; live OFF latched, USB/reflash available\n");
        return false;
    }
    s_started = true;
    if (result == TR_ROLLED_BACK) {
        ++s_rollbacks;
        printf("TRANSPORT rollback=verified program=%s output=%s\n",
               transport_program_name(), transport_output_name());
        return false;
    }
    memcpy(s_lut_live, s_lut_work, sizeof(s_lut_live));
    const bool output_changed = s_have_verified && s_verified_output != r.output;
    s_verified_output = r.output;
    s_verified_demod = s_demod;
    s_output_clipped = r.clipped;
    s_have_verified = true;
    s_lut_known = true;
    /* A failed restart or
     * rollback returns above and cannot replace the remembered output. */
    if (output_changed && !output_is_affine(r.output)) settings_save_output(r.output);
    return true;
}

void transport_resume_live(void)
{
    if (!resume_live(NULL)) printf("TRANSPORT menu return failed; inspect T recovery status\n");
    transport_guard_mark(&s_switch_guard, esp_timer_get_time());
}

void transport_poll_faults(void)
{
#ifndef C5VRX_BOARD_SENSAIRSHUTTLE
    if (PARL_IO.int_raw.tx_fifo_rempty_int_raw) { ++s_tx_empty; PARL_IO.int_clr.tx_fifo_rempty_int_clr = 1; }
#endif
    if (PARL_IO.int_raw.rx_fifo_wovf_int_raw) { ++s_rx_overflow; PARL_IO.int_clr.rx_fifo_wovf_int_clr = 1; }
    if (s_rx_dma_ch >= 0) {
        uint32_t raw = AHB_DMA.in_intr[s_rx_dma_ch].raw.val & 0xfcu;
        if (raw) { ++s_dma_faults; AHB_DMA.in_intr[s_rx_dma_ch].clr.val = raw; }
    }
    if (s_tx_dma_ch >= 0) {
        uint32_t raw = AHB_DMA.out_intr[s_tx_dma_ch].raw.val & 0x7cu;
        if (raw) { ++s_dma_faults; AHB_DMA.out_intr[s_tx_dma_ch].clr.val = raw; }
    }
    if (BITSCRAMBLER.state[BITSCRAMBLER_DIR_TX].eof_overload) {
        ++s_bs_overload;
        BITSCRAMBLER.state[BITSCRAMBLER_DIR_TX].val = 1u << 31;
    }
}

uint32_t transport_fault_count(void)
{
    return s_tx_empty + s_rx_overflow + s_dma_faults + s_bs_overload;
}

void transport_flog_identity(uint8_t *demod, uint8_t *output_level)
{
    const bool verified = s_started && s_tx_enabled && s_bs_enabled && s_have_verified && s_lut_known &&
                          !s_transport_fault;
    if (demod) *demod = !verified ? FLOG_DEMOD_UNKNOWN :
                        s_verified_demod == TRANSPORT_DEMOD_U85Q ? FLOG_DEMOD_U85Q_1A09F5C092E8 :
                        s_verified_demod == TRANSPORT_DEMOD_U50P64 ? FLOG_DEMOD_U50P64_R1 :
                        s_verified_demod == TRANSPORT_DEMOD_D32 ? FLOG_DEMOD_D32_R1 : FLOG_DEMOD_P64_R1;
    /* 0..9 a manual level; 0x80 | gain_q3 an AUTO OUTPUT word (gain = low six bits / 8). */
    if (output_level) *output_level = !verified ? 0xffu : output_is_affine(s_verified_output) ?
        (uint8_t)(0x80u | output_affine_gain_q3(s_verified_output)) : (uint8_t)s_verified_output;
}

/* Flight-log V1 output fields keep their wire slots. Without an output
 * observer only the verified identity is known; lock percentages read
 * 0xff (no fresh samples) and the counters stay zero. */
void transport_flog_output(transport_flog_output_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    transport_flog_identity(&out->demod, &out->output_level);
    out->flags = out->demod ? FLOG_OUT_DEMOD_VERIFIED : 0u;
    out->h_lock_pct = out->v_lock_pct = 0xffu;
}

void transport_print(void)
{
    printf("SAMPLE_CLOCK enabled=%u requested=%u gpio=%d hz=%u dac_bit2_gpio=%d reboot=%u\n",
           experimental_clock_d10(), experimental_get(EXP_CLOCK_D10),
           experimental_clock_d10() ? 10 : -1, experimental_clock_d10() ? 40000000u : 0u,
           experimental_clock_d10() ? 7 : 11, experimental_reboot_needed());
    const char *verified_demod = s_have_verified && s_lut_known && !s_transport_fault ?
        transport_demod_name(s_verified_demod) : "unknown";
    printf("DEMOD selected=%s verified=%s p64_model=%s p64_table_sha256=%s u85q_table_sha256=%s u50p64_table_sha256=%s "
           "d32_table_sha256=%s (console m switches)\n", transport_program_name(), verified_demod, P64_MODEL_ID,
           P64_TABLE_SHA256, U85Q_TABLE_SHA256, U50P64_TABLE_SHA256, D32_TABLE_SHA256);
    printf("TRANSPORT_STAGES_US quiesce=%lu bs_enable=%lu program_load=%lu instruction_verify=%lu lut_verify=%lu "
           "bs_reset=%lu bs_start=%lu rx_enable=%lu tx_enable=%lu rx_start=%lu tx_start=%lu (last restart)\n",
           (unsigned long)s_quiesce_us, (unsigned long)s_stage_us[TR_BS_ENABLE], (unsigned long)s_stage_us[TR_PROGRAM_LOAD],
           (unsigned long)s_stage_us[TR_INSTRUCTION_VERIFY], (unsigned long)s_stage_us[TR_LUT_VERIFY],
           (unsigned long)s_stage_us[TR_BS_RESET], (unsigned long)s_stage_us[TR_BS_START],
           (unsigned long)s_stage_us[TR_RX_ENABLE], (unsigned long)s_stage_us[TR_TX_ENABLE],
           (unsigned long)s_stage_us[TR_RX_START], (unsigned long)s_stage_us[TR_TX_START]);
    printf("VIDEO_OUTPUT source=%s standard=%s\n", s_menu_active ? "MENU" : s_started ? "LIVE" : "OFF",
           s_video_std == VIDEO_STD_PAL ? "PAL" : "NTSC");
    printf("OUTPUT level=%s boot_restore=saved default=1.0x clipped_lut_entries=%u recovery_errors=%lu rollbacks=%lu "
           "rollback_fail=%lu fault_latched=%u live=%u\n", transport_output_name(), s_output_clipped,
           (unsigned long)s_restart_errors, (unsigned long)s_rollbacks, (unsigned long)s_rollback_fail,
           s_transport_fault, s_started);
    printf("TRANSPORT rx_descriptors=%d tx_empty=%lu rx_overflow=%lu dma_faults=%lu bs_overload=%lu "
           "lut_writes=%lu lut_verify_fail=%lu program=%s switch_wait_ms=%lu prog_verify_fail=%lu\n",
           s_rx_node_count, (unsigned long)s_tx_empty, (unsigned long)s_rx_overflow,
           (unsigned long)s_dma_faults, (unsigned long)s_bs_overload,
           (unsigned long)s_lut_writes, (unsigned long)s_lut_verify_fail,
           transport_program_name(),
           (unsigned long)transport_switch_wait_ms(), (unsigned long)s_prog_verify_fail);
#ifdef C5VRX_BOARD_SENSAIRSHUTTLE
    printf("DEMOD_LOOPBACK_BURST setting=%u tx_conf0=%08lx rx_conf0=%08lx\n", s_lb_burst,
           (unsigned long)(s_lb_tx_ch >= 0 ? AHB_DMA.channel[s_lb_tx_ch].out.out_conf0.val : 0u),
           (unsigned long)(s_lb_rx_ch >= 0 ? AHB_DMA.channel[s_lb_rx_ch].in.in_conf0.val : 0u));
    printf("DEMOD_LOOPBACK_FEED mode=%u holes=%u partial_nodes=%lu eof_nodes=%lu stall_restarts=%lu\n", s_lb_mode,
           s_lb_report_holes, (unsigned long)s_lb_partial, (unsigned long)s_lb_eofs, (unsigned long)s_lb_stall_restarts);
    printf("DEMOD_LOOPBACK_PARTIAL hist_len0/<512/<1024/<1536/<2048=%lu/%lu/%lu/%lu/%lu last=%u,%u,%u,%u,%u,%u,%u,%u\n",
           (unsigned long)s_lb_partial_hist[0], (unsigned long)s_lb_partial_hist[1], (unsigned long)s_lb_partial_hist[2],
           (unsigned long)s_lb_partial_hist[3], (unsigned long)s_lb_partial_hist[4],
           s_lb_partial_last[0], s_lb_partial_last[1], s_lb_partial_last[2], s_lb_partial_last[3],
           s_lb_partial_last[4], s_lb_partial_last[5], s_lb_partial_last[6], s_lb_partial_last[7]);
    printf("DEMOD_LOOPBACK_LAG n=%d max=%lu hist=", s_rx_node_count, (unsigned long)s_lb_lag_max);
    for (int i = 0; i < s_rx_node_count && i <= MAX_RING_DESCRIPTORS; ++i) printf("%s%lu", i ? "/" : "", (unsigned long)s_lb_lag_hist[i]);
    printf(" (TX node behind RX active node, per service call)\n");
    for (int k = 0; k < s_rx_node_count; ++k) printf("%s%u", k ? "," : "RX_NODES len=", (unsigned)s_rx_nodes[k].length);
    printf("\n");
    printf("DEMOD_LOOPBACK_RATE in_bytes=%llu out_bytes=%llu owner_nodes=%lu (x2048=%llu) adv_hist=%lu/%lu/%lu/%lu "
           "max_service_gap_us=%lu\n", (unsigned long long)s_lb_in_bytes, (unsigned long long)s_lb_out_total,
           (unsigned long)s_lb_owner_nodes, (unsigned long long)s_lb_owner_nodes * LB_NODE,
           (unsigned long)s_lb_adv_hist[0], (unsigned long)s_lb_adv_hist[1], (unsigned long)s_lb_adv_hist[2],
           (unsigned long)s_lb_adv_hist[3], (unsigned long)s_lb_max_gap_us);
    if (s_lb_tx_ch >= 0) {
        const int t = s_lb_tail;
        printf("DEMOD_LOOPBACK_DMA park=%u bf0=%08lx dscr=%08lx tail=%d tail_addr=%08lx tail_owner=%u tail_next=%08lx tx0=%08lx\n",
               (unsigned)AHB_DMA.channel[s_lb_tx_ch].out.out_link.outlink_park_chn,
               (unsigned long)AHB_DMA.channel[s_lb_tx_ch].out.out_dscr_bf0.val,
               (unsigned long)AHB_DMA.channel[s_lb_tx_ch].out.out_dscr.val, t,
               (unsigned long)(t >= 0 ? (uint32_t)&s_lb_tx[t] : 0u), t >= 0 ? (unsigned)s_lb_tx[t].dw0.owner : 9u,
               (unsigned long)(t >= 0 ? (uint32_t)s_lb_tx[t].next : 0u), (unsigned long)(uint32_t)&s_lb_tx[0]);
    }
    printf("DEMOD_LOOPBACK running=%u ring=%u starts=%lu released=%lu skips=%lu restarts=%lu out_bytes=%llu tx_ch=%d rx_ch=%d\n",
           s_lb_running, s_demod_ring ? s_lb_bytes : 0u, (unsigned long)s_lb_starts, (unsigned long)s_lb_released,
           (unsigned long)s_lb_skips, (unsigned long)s_lb_restarts, (unsigned long long)s_lb_out_total, s_lb_tx_ch, s_lb_rx_ch);
#endif
    printf("CONTROL_COPY calls=%lu not_ready=%lu source_invalid=%lu pointer_invalid=%lu "
           "lapped=%lu timed_out=%lu max_us=%lu max_advance=%lu\n",
           (unsigned long)s_control_copy.calls, (unsigned long)s_control_copy.not_ready,
           (unsigned long)s_control_copy.source_invalid, (unsigned long)s_control_copy.pointer_invalid,
           (unsigned long)s_control_copy.lapped, (unsigned long)s_control_copy.timed_out,
           (unsigned long)s_control_copy.max_us, (unsigned long)s_control_copy.max_advance);
}

int ring_node_index(uint32_t addr)
{
    for (int k = 0; k < s_rx_node_count; ++k)
        if ((uintptr_t)s_rx_nodes[k].dscr == addr) return k;
    return -1;
}

static uint32_t rx_active_addr(void) { return AHB_DMA.channel[s_rx_dma_ch].in.in_dscr_bf0.val; }

static bool completed_plan(int active, size_t need, control_copy_plan_t *out)
{
    if (active < 0 || s_rx_node_count > MAX_RING_DESCRIPTORS) return false;
    size_t lengths[MAX_RING_DESCRIPTORS];
    for (int k = 0; k < s_rx_node_count; ++k) lengths[k] = s_rx_nodes[k].length;
    return control_copy_plan(lengths, (unsigned)s_rx_node_count, (unsigned)active, need, out);
}


/* The newest completed descriptor, copied and proven not lapped. */
bool copy_control_window(uint8_t *dst, size_t bytes)
{
    ++s_control_copy.calls;
    if (s_rx_dma_ch < 0 || s_rx_node_count < 3) { ++s_control_copy.not_ready; return false; }
    /* The control task (priority 3) was preempted mid-copy by the gain
     * observer (same priority, up to ~0.5 ms per window) and the sentinel
     * (4) often enough that 30-44 % of control windows failed the overrun
     * check on the board (T LADDER copy_fail, 2026-10-13). The copy itself
     * takes tens of microseconds: hold the scheduler for it. Interrupts
     * (GDMA, timers) still run. */
    vTaskSuspendAll();
    int64_t start = esp_timer_get_time();
    int active = ring_node_index(rx_active_addr());
    if (active < 0) {
        ++s_control_copy.pointer_invalid;
        (void)xTaskResumeAll();
        return false;
    }
    control_copy_plan_t plan;
    if (!completed_plan(active, bytes, &plan)) {
        ++s_control_copy.source_invalid;
        (void)xTaskResumeAll();
        return false;
    }
    uint8_t *src = s_rx_nodes[plan.index].buffer;
    if (!src || src < s_raw_ring ||
        src + bytes > s_raw_ring + sizeof(s_raw_ring)) {
        ++s_control_copy.source_invalid;
        (void)xTaskResumeAll();
        return false;
    }
    sync_dma_m2c(src, bytes);
    memcpy(dst, src, bytes);
    int after = ring_node_index(rx_active_addr());
    const int64_t took = esp_timer_get_time() - start;
    (void)xTaskResumeAll();
    if ((uint64_t)took > s_control_copy.max_us) s_control_copy.max_us = (uint32_t)took;
    int advance = after < 0 ? s_rx_node_count : (after - active + s_rx_node_count) % s_rx_node_count;
    if (after < 0) { ++s_control_copy.pointer_invalid; return false; }
    if ((uint32_t)advance > s_control_copy.max_advance) s_control_copy.max_advance = (uint32_t)advance;
    if ((unsigned)advance >= plan.distance) { ++s_control_copy.lapped; return false; }
    if (!control_copy_current(&plan, (unsigned)s_rx_node_count, (unsigned)active, (unsigned)after,
                              (uint64_t)took, IQ_RATE_HZ)) { ++s_control_copy.timed_out; return false; }
    return true;
}

/* Four separated 64-byte regions of the newest completed descriptor. */
bool copy_probe_window(uint8_t dst[PROBE_BYTES], int *node)
{
    static const size_t offset[PROBE_REGIONS] = {512u, 1536u, 2560u, 4028u};
    if (s_rx_dma_ch < 0 || s_rx_node_count < 2) return false;
    int64_t start = esp_timer_get_time();
    int active = ring_node_index(rx_active_addr());
    if (active < 0) return false;
    control_copy_plan_t plan;
    if (!completed_plan(active, CONTROL_BYTES, &plan)) return false;
    uint8_t *src = s_rx_nodes[plan.index].buffer;
    if (!src || src < s_raw_ring ||
        src + CONTROL_BYTES > s_raw_ring + sizeof(s_raw_ring)) return false;
    for (unsigned r = 0; r < PROBE_REGIONS; ++r) {
        sync_dma_m2c(src + offset[r], PROBE_REGION_BYTES);
        memcpy(dst + r * PROBE_REGION_BYTES, src + offset[r], PROBE_REGION_BYTES);
    }
    const uint64_t took = (uint64_t)(esp_timer_get_time() - start);
    const int after = ring_node_index(rx_active_addr());
    if (took > 300 || after < 0 || !control_copy_current(&plan, (unsigned)s_rx_node_count,
        (unsigned)active, (unsigned)after, took, IQ_RATE_HZ)) return false;
    if (node) *node = (int)plan.index;
    return true;
}

bool copy_sentinel_window(uint8_t dst[64])
{
    if (s_rx_dma_ch < 0 || s_rx_node_count < 3) return false;
    const int64_t start = esp_timer_get_time();
    const int active = ring_node_index(rx_active_addr());
    control_copy_plan_t plan;
    if (!completed_plan(active, 1984u + 64u, &plan)) return false;
    uint8_t *src = s_rx_nodes[plan.index].buffer;
    if (!src || src < s_raw_ring || src + 2048u > s_raw_ring + sizeof(s_raw_ring)) return false;
    sync_dma_m2c(src + 1984u, 64u);
    memcpy(dst, src + 1984u, 64u);
    const int after = ring_node_index(rx_active_addr());
    return after >= 0 && control_copy_current(&plan, (unsigned)s_rx_node_count,
        (unsigned)active, (unsigned)after, (uint64_t)(esp_timer_get_time() - start), IQ_RATE_HZ);
}

/* 8190 contiguous bytes (204.75 us) ending where the active descriptor
 * began, valid only if RX could not have reached them during the copy. */
bool copy_snapshot(uint8_t *dst)
{
    if (s_rx_dma_ch < 0 || s_rx_node_count < 4) return false;
    int64_t start = esp_timer_get_time();
    int active = ring_node_index(rx_active_addr());
    if (active < 0) return false;
    uintptr_t base = (uintptr_t)s_raw_ring, first = (uintptr_t)s_rx_nodes[0].buffer;
    if (first < base || first - base >= sizeof(s_raw_ring)) return false;
    size_t total = 0;
    for (int k = 0; k < s_rx_node_count; ++k) {
        uintptr_t a = (uintptr_t)s_rx_nodes[k].buffer;
        if (a < base || !c5v4_snapshot_segment(sizeof(s_raw_ring), first - base, total, a - base,
                                               s_rx_nodes[k].length)) return false;
        total += s_rx_nodes[k].length;
    }
    if (total != sizeof(s_raw_ring)) return false;
    size_t end = (size_t)(s_rx_nodes[active].buffer - s_raw_ring);
    c5v4_snapshot_plan_t plan;
    if (!c5v4_snapshot_plan(total, end, s_rx_nodes[active].length, C5V4_LEVEL_SAMPLE_BYTES, &plan)) return false;
    sync_dma_m2c(s_raw_ring + plan.offset, plan.first);
    memcpy(dst, s_raw_ring + plan.offset, plan.first);
    size_t rest = C5V4_LEVEL_SAMPLE_BYTES - plan.first;
    if (rest) { sync_dma_m2c(s_raw_ring, rest); memcpy(dst + plan.first, s_raw_ring, rest); }
    uint64_t elapsed = (uint64_t)(esp_timer_get_time() - start);
    int later = ring_node_index(rx_active_addr());
    if (later < 0) return false;
    size_t after = (size_t)(s_rx_nodes[later].buffer - s_raw_ring);
    return c5v4_snapshot_current(total, C5V4_LEVEL_SAMPLE_BYTES, (after + total - end) % total,
                                 s_rx_nodes[later].length, elapsed, plan.safe_bytes, IQ_RATE_HZ);
}

/* Bench frame sweep (console J): wait for the next RX descriptor boundary,
 * time it, and copy the 8190 bytes that end there. Interrupts are off only
 * while polling for the boundary (at most FRAME_SWEEP_WAIT_US), so the time
 * is the boundary's to about a microsecond; the copy runs with them on. The
 * realtime path is DMA and the BitScrambler, which do not see this. */
#define FRAME_SWEEP_WAIT_US 400
bool copy_snapshot_at_boundary(uint8_t *dst, int64_t *boundary_us)
{
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    if (s_rx_dma_ch < 0 || s_rx_node_count < 4) return false;
    const int64_t limit = esp_timer_get_time() + FRAME_SWEEP_WAIT_US;
    uint32_t start, now;
    int64_t t;
    portENTER_CRITICAL(&mux);
    start = rx_active_addr();
    do {
        now = rx_active_addr();
        t = esp_timer_get_time();
    } while (now == start && t < limit);
    portEXIT_CRITICAL(&mux);
    /* copy_snapshot ends at the descriptor active when it starts (and checks
     * itself that RX did not reach the copied bytes): still the timed one. */
    if (now == start || rx_active_addr() != now) return false;
    *boundary_us = t;
    return copy_snapshot(dst);
}

/* Endpoint bytes (odd ring byte of each pair) of the newest `n` pairs. */
bool copy_recent_endpoints(uint8_t *dst, size_t n)
{
    if (s_rx_dma_ch < 0 || s_rx_node_count < 2 || 2u * n > sizeof(s_raw_ring) / 2u) return false;
    int idx = ring_node_index(rx_active_addr());
    if (idx < 0) return false;
    uint8_t *buf = s_rx_nodes[idx].buffer;
    if (buf < s_raw_ring || buf >= s_raw_ring + sizeof(s_raw_ring)) return false;
    size_t end = (size_t)(buf - s_raw_ring) & ~(size_t)1u;
    size_t pos = (end + sizeof(s_raw_ring) - 2u * n) % sizeof(s_raw_ring);
    sync_dma_m2c(s_raw_ring, sizeof(s_raw_ring));
    for (size_t k = 0; k < n; ++k) {
        dst[k] = s_raw_ring[pos + 1u];
        pos = (pos + 2u) % sizeof(s_raw_ring);
    }
    return true;
}

/* Sampling phase: holding the RX divider one count higher for ~1 us moves
 * the RX edge against the MODEM_DIAG update by a few 4.17 ns ticks
 * (zerowidth PR #3 does this on its sample clock). */
void rx_clock_slip(uint32_t us)
{
    phy_observation_changed();
    static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
    portENTER_CRITICAL(&mux);
    uint32_t div = PCR.parl_clk_rx_conf.parl_clk_rx_div_num;
    HAL_FORCE_MODIFY_U32_REG_FIELD(PCR.parl_clk_rx_conf, parl_clk_rx_div_num, div + 1u);
    esp_rom_delay_us(us);
    HAL_FORCE_MODIFY_U32_REG_FIELD(PCR.parl_clk_rx_conf, parl_clk_rx_div_num, div);
    portEXIT_CRITICAL(&mux);
}

metrics_t measure_window(const uint8_t *s, size_t n)
{
    metrics_t m = {0};
    uint16_t hist[129] = {0};
    int clip = 0, origin = 0, coherent = 0, pi = 0, pq = 0;
    for (size_t k = 0; k < n; ++k) {
        int q = (int8_t)((s[k] & 0x0fu) << 4) >> 4, i = (int8_t)(s[k] & 0xf0u) >> 4;
        if (i == -8 || i == 7 || q == -8 || q == 7) ++clip;
        int p = i * i + q * q;
        if (p <= 4) ++origin;
        if (k) {
            int dot = i * pi + q * pq, cross = q * pi - i * pq;
            if (p >= 8 && dot > 0 && (cross < 0 ? -cross : cross) <= dot) ++coherent;
        }
        ++hist[p > 128 ? 128 : p];
        pi = i; pq = q;
    }
    unsigned cumulative = 0;
    for (unsigned p = 0; p <= 128u; ++p) {
        cumulative += hist[p];
        if (cumulative >= (n + 1u) / 2u) { m.p_median = (int)p; break; }
    }
    m.q_phase = n > 1u ? coherent * 100 / (int)(n - 1u) : 0;
    m.clip_pm = n ? clip * 1000 / (int)n : 0;
    m.origin_pm = n ? origin * 1000 / (int)n : 1000;
    return m;
}
