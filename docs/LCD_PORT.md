# C5VRX-LCD port: how it works

A derivative of [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and the
C5VRX contributors, not an official release. It receives analog 5.8 GHz FPV
video on an **ESP-SensairShuttle v1.0** (ESP32-C5-WROOM-1-N16R8) and decodes it
in software for the board's own 1.83" 240 × 284 LCD, in colour (NTSC). There is
no composite output.

This page describes the finished design. For why things are the way they are,
run by run, see [PROGRESS](PROGRESS.md). For the upstream recon, the pad audit
and the GDMA/BitScrambler facts, see [PORT_NOTES](PORT_NOTES.md). For building,
flashing and the controls, see the port section at the top of the
[README](../README.md).

## Pipeline

```
radio ─► MODEM_DIAG IQ on 8 pads ─► PARLIO RX 40 MS/s ─► raw IQ ring (32 KiB, 9 GDMA nodes)
                                                              │                    │
                                       gain / AFC / calibration (upstream)   loopback TX chain
                                                                                   │
                         TX BitScrambler, unchanged upstream d32 demod program (mem ► BS ► mem)
                                                                                   │
                                               demod ring: 32 KiB, 16-bit [D,D] words, 20 MS/s
                                                                                   │
                video task (prio 4, woken every 200 µs from the timer interrupt): cvbs_decoder
                                                                                   │
                     ┌─── greyscale: row callback ► RGB565 ► 8-row DMA blocks ─────┤
                     └─── colour: Y + chroma rows ► PSRAM field buffer ► LCD task ─┴─► SPI2 80 MHz ► ST7789P3
```

### Radio side (upstream, kept)

The RF front end, the Direct Gain/LEVEL gain control, AFC, the boot
sampling-phase check, calibration, the BitScrambler demodulator, the menu logic
and the serial console all come from upstream C5VRX-5 (`ba945b0e`).
Board-specific changes:

- **IQ pads:** Q = {7, 8, 9, 11}, I = {0, 10, 27, 12}
  (`main/board_sensairshuttle.h`). The IQ bits really drive these pads at up to
  40 MHz, so the shuttle sensor daughterboard must be removed. GPIO1 is held
  low to keep the speaker amplifier off.
- **Gain tick:** 500 µs instead of 200 µs. At 200 µs the gain tasks took about
  60 % of the CPU, and the decoder needs that time (PROGRESS, third live run).
- **Console:** USB Serial/JTAG. Lines starting with `AT` are dropped. A desktop
  ModemManager probes every new serial port, and each letter of `AT+GCAP` and
  similar commands used to act as a hotkey (runs 79/81).
- **Scan:** keeps the current band's name for a frequency found under several
  names (R7 rather than F8, both 5880 MHz).
- **AHB bus:** raised from 40 MHz to 48 MHz 12 s after boot (`Pb`). The AHB
  carries the radio RX DMA, the loopback, the BitScrambler and the LCD DMA. At
  40 MHz the loopback fell behind and had to re-phase about 25 times a minute
  (run 75).
- **Memory:** PSRAM and flash run at 120 MHz, and the boot skips the PSRAM
  test. Plug-in to first picture takes about 2.8 s (runs 77/78).

### Demodulated samples into RAM: BitScrambler loopback

The LCD build has no PARLIO TX, so the TX BitScrambler is free. It runs the
**unchanged** upstream demod program in loopback (memory to BitScrambler to
memory) on a GDMA pair triggered by the unused UHCI peripheral:

- **Input:** the raw ring's own RX descriptors. Each one is linked into the
  loopback's TX chain once PARLIO RX has written it back (owner bit cleared).
  RX therefore paces the BitScrambler, and the program never restarts between
  chunks, so its state carries over. `transport_demod_service()` does the
  linking every 200 µs.
- **Output:** a 32 KiB ring of 16-bit `[D,D]` words (16 × 2 KiB circular
  descriptors). The decoder reads byte 0 with a stride of 2.
- **Write position:** comes from the loopback RX descriptor pointer, at 2 KiB
  (51 µs) granularity. The sample index stays monotonic across transport
  restarts.
- **Headroom:** the loopback trails RX by a few nodes out of 9. After the 48 MHz
  AHB change it stays within 2 nodes in about 99 % of service calls. If it ever
  laps the ring, it re-phases, and the decoder sees a gap and coasts over it.

The raw ring keeps raw IQ, so gain, AFC and calibration work exactly as
upstream. Attaching the BitScrambler to the RX path instead would have starved
them (PORT_NOTES, "Demod path into RAM: decision").

### Decoder: `components/cvbs_decoder` (portable C)

The decoder has no ESP-IDF headers and builds the same on the C5 and on Linux
(`host/cvbs_tool`). It is written for reuse on an SoC that receives the same
20 MS/s sample stream.

- **Input:** an absolute index of the next sample the producer will write. The
  decoder never paces the producer. If the producer laps it, the lost lines are
  skipped and the line flywheel coasts over them.
- **Sync:** an adaptive sync-tip/blanking level tracker, a pulse-width
  classifier (H-sync, equalising, serration and broad pulses give V-sync and the
  field parity), and PAL/NTSC auto-detection from the line period.
- **Flywheel:** a line-timing PLL. Once locked, the decoder looks for H-sync only
  in a small window around the predicted position. It reads only that window, a
  few back-porch samples for the clamp, and the active samples it outputs
  (about 0.4 reads per input sample). While searching, `acq_budget` caps the
  scan at 1024 samples per call; an unbounded search took 96 % of the CPU and
  starved the radio.
- **Horizontal:** the active line is resampled to 284 px. The default filter is
  a 4-sample box (`BOX`); `Px` switches to 2-sample linear for an A/B.
- **Vertical:** one field parity is drawn (`field_mask = 1`), so NTSC gives 30
  pictures a second. The other field coasts without being read. The default
  view is 4:3 letterbox, 284 × 213 (`Pl`).
- **Overload:** when the decoder falls more than `skip_lag` behind, it skips
  drawing lines (the LCD keeps their old pixels) instead of losing sync.
- **Stats:** each field reports lock state, sync percentage, lost lines,
  relocks, sync-tip depth, jitter and cycles per stage. They feed the OSD, the
  `Ps` VSTAT lines and the demo.

This decoder's flywheel is not upstream's removed one. Upstream regenerated
sync pulses on the composite output in real time, fought the goggles' own PLL
and was taken out. This one is the display's own PLL, working on buffered
samples with absolute indices: a late task drops lines, it never mistimes them.

### Colour (NTSC)

- **Burst:** correlated over 40 samples with an absolute-index subcarrier phase.
  The burst reference is smoothed over lines.
- **Chroma:** one U/V pair per 4-pixel cell, from a 6-sample (about one
  subcarrier cycle) correlation, rotated to the burst. It is computed on every
  2nd row (`Pu <k> [N]`, default saturation 16/16, N = 2, saved in NVS), and the
  rows of a pair share it.
- **Noise:** `chroma_smooth` 6 (`Pq`) means coring plus a **line comb**
  (d_n − d_n−1, one tracked line period back). The comb removes cross-colour,
  where fine luma detail such as the camera's OSD text shows up as purple and
  green fringes. On the host test card it cut false colour from 4.4 to 1.1 and
  kept real saturation (run 84). It cleaned the OSD on the board (run 85).
- **Field buffer:** colour rows (Y plus chroma) go into a double-buffered
  **PSRAM** field buffer. The LCD task, below the video task's priority,
  converts and sends the previous field while the undrawn field passes. The
  conversion interpolates chroma between row pairs, works on 4 pixels per 32-bit
  load, and costs about 8 k cycles a row. Colour adds one field of latency.
- **PAL colour:** not implemented. The decoder locks PAL in greyscale.

### LCD stage: `main/video_lcd.c`, `main/lcd_panel.c`

- **Panel:** ST7789P3 on SPI2, 80 MHz, MADCTL 0x60 (upright with the USB
  connector at the bottom). There is no reset pin, so the panel gets a software
  reset and a power cycle through GPIO5. The init list comes from
  esp-board-manager. Offsets, MADCTL and inversion are console settings saved
  in NVS (`Po`, `Pm`, `Pi`, test pattern `Pt`).
- **No framebuffer:** greyscale rows go through a LUT into three 8-row DMA
  blocks. esp_lcd costs about 25 k cycles per transfer, so fewer, larger blocks
  are used. When the SPI is busy a row is dropped and counted; the decoder never
  waits.
- **OSD:** one line on top, for example `R7 LOCK 99% -62`, plus 8 RSSI bars from
  the calibrated input level (-90 to -40 dBm at the chip pin). The menu, status
  screens and splash are upstream's UI rows drawn by the CPU, with no composite
  GDMA chain. The menu raster (about 95 KB) lives in PSRAM.
- **No picture:** after 0.5 s without a drawn field, the screen goes dark and
  shows the status line.
- **Touch (CST816T, I²C 0x2A, polled):** swipe right/left for the next/previous
  channel, up/down for the next/previous band, hold 2 s to scan. The axis map is
  `Pw`.

## CPU and memory (run 85, NTSC colour, strong signal)

| | |
|---|---|
| Pictures | 30 fps (one field of each frame) |
| Sync | 99.8–99.9 % |
| Row cost | about 13.6 k cycles, of which chroma 9.9 k (only on chroma rows) |
| Rows skipped (old content kept) | about 20/s out of 7,200/s |
| LCD rows dropped | 0 |
| Video task | about 35–46 % of the CPU, depending on the colour settings |
| Hot path in internal SRAM | raw ring, demod ring, LCD blocks, decoder state, RGB tables |
| In PSRAM | colour field buffers, menu raster, cold upstream buffers |

**Latency (estimate, not measured glass to glass):** the decoder runs within a
few hundred µs of the radio, and greyscale rows reach the LCD within about one
field (17 ms). Colour adds one more field. The LCD has no tearing control.

**PSRAM-off build** (`-DC5VRX_PSRAM=0`): builds and runs the receiver, but the
demod ring does not fit in the internal SRAM that is left (about 22 KB static),
so there is no LCD video. The colour field buffers need PSRAM too. For PumaTX
hardware, pick the R8 (PSRAM) variant of the chip.

## Debug tools

You can see what the board sees without looking at the LCD:

| Console | Host tool | Gives |
|---|---|---|
| `Pg` | `tools/grab_frame.py out.png` | the greyscale field the LCD shows |
| `Ph` | `tools/grab_colour.py out.png` | the next colour field, as sent to the LCD |
| `Pr <KiB>` | `tools/capture_raw.py out.u8 --kib 512` | raw demod samples, which feed `host/cvbs_tool` |
| `Ps` | `tools/serial_log.py` | VSTAT every second: fps, sync %, lost lines, cycles, skips |
| `Pc` | | per-task CPU over 2 s |
| `Pe` | | the last decoder sync events |

`tools/serial_log.py --port <port> --seconds N [--send <cmd>]` logs the console
and sends commands. `host/cvbs_gen.py` makes synthetic PAL/NTSC captures with
noise, jitter, drift and dropouts. `host/run_tests.py` checks lock time,
geometry and behaviour under noise. `-DC5VRX_SYNTH=1` builds a firmware that
decodes a synthetic test card with no RF; it runs at about 13 fps because the
generator takes the CPU.

## Demo mode

`Pz` (or a `-DC5VRX_DEMO=1` build, which starts it at boot) cycles six looks
from the port's history, 5 s each, named in the OSD: `GREY TORN`,
`GREY STABLE`, `GREY CLEAN`, `COLOUR HUE`, `COLOUR BLOCK`, `COLOUR NOW`. Stages
2, 3, 5 and 6 use the decoder settings of their time (linear luma, chroma every
4 rows, no comb). Stages 1 and 4 re-create the early glitches in the display
path; bringing back the real bugs (DMA priority, AHB clock) could leave the
screen black until a reboot. `Pz <s>` sets the stage length. Nothing is saved.

## Lessons from the board runs

- **The CPU is the limit, not the algorithm.** Most of the bring-up was about
  scheduling: task priorities, the gain tick, a forced yield that cost lines,
  esp_timer task overhead (now the timer interrupt dispatches it), and the IDLE
  watchdog. Colour keeps the CPU busy for seconds at a time, so only the video
  task is watched.
- **The buses matter.** The LCD DMA stalled video until the DMA priority mode
  changed (runs 23/44), and the loopback lagged until the AHB went to 48 MHz.
- **Count positions from DMA write-backs.** The loopback output position read
  from `in_dscr_bf0` ran one node ahead of the data and gave stale tails. Owner
  bits, read in order, fixed it (run 17).
- **Look before tuning.** The "colour noise" was cross-colour (seen in a `Ph`
  grab), so averaging and coring changed little and the line comb fixed it.
- **A/B on the same flight position.** A weaker signal from a moved drone
  looked like a regression more than once (runs 72/73).

## Possible next steps

Not planned; the current firmware is the keeper.

- Range comparison against the goggles.
- A cheaper comb, to win back the extra skipped rows.
- PAL colour.
- The same decoder on a Linux SBC fed with the raw sample stream (USB FIFO
  bridge, or a parallel camera input where the board has one): every field,
  full width, better filters.
