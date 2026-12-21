# C5VRX-LCD port: progress

Port of C5VRX (by Twotoz and the C5VRX contributors, https://github.com/Twotoz/C5VRX)
to the Espressif ESP-SensairShuttle v1.0, with the picture shown on the board's LCD.
Not an official C5VRX release. Brief: `../brief.md` (outside the repo).

Operator decision 2026-12-19: video goes to the LCD only, no composite/analog output.

## 2026-12-19 — M2: host decoder (done, host only)

- `components/cvbs_decoder/`: portable C (no IDF headers). Acquisition from a
  histogram slicer and H-width runs; line flywheel (PI loop, +/-16 sample window
  when locked, +/-48 while locking or after 8 misses, unlock after 60); edge
  search gated on the sync level (the end of bright video into the front porch is
  a bigger step than the sync edge and pulled the first version 1.5 us late);
  broad-pulse majority probes for V-sync and field parity, a vertical flywheel
  that only accepts the field that is due and snaps 1-2 line offsets unless two
  fields agree; PAL/NTSC auto from line period and field length; nearest/linear/box
  resampling with back-porch clamp and gain from the sync depth.
- `host/`: `cvbs_gen.py` (PAL/NTSC luma, full VBI, burst, noise, clicks, jitter,
  ppm, drift, dropouts, reference rendering), `cvbs_tool` (streams a `.u8`
  through a ring like the DMA, PGM + JSON per field, simulated consumer stalls),
  `run_tests.py` (12 cases).
- Result: all 12 pass. Lock 1.2 ms clean, 3.9 ms at sigma 4 codes, 37 ms at
  sigma 6 (sync SNR ~5 dB). Geometry shift 0. Clean PSNR 26-27 dB (limited by
  the 6-bit input). Reads per input sample: 0.40 (linear), 0.57 (box), against
  the brief's budget of 12 CPU cycles per sample. Not yet run on the target.

## 2026-12-19 — M0: recon (done)

`docs/PORT_NOTES.md`. Main findings: upstream is C5VRX-5, not the C5VRX-3 layout the
brief describes; IQ reaches PARLIO RX through eight physical pads (GPIO-matrix
loopback) and upstream's pads collide with LCD CS/power, I2C, the amp enable and a
100 nF pin on this board; chosen pads {7,8,9,11 | 0,10,27,12} need the shuttle
daughterboard removed and GPIO1 low. 3 AHB GDMA pairs: PARLIO RX + BitScrambler
loopback + SPI LCD fit. Unmodified upstream builds on IDF 6.0.2 with the pinned PHY.

## 2026-12-19 — M1/M4 code: board port, LCD stage, synthetic source (built, NOT yet run on the board)

- Board selection `-DC5VRX_BOARD=sensairshuttle` (`CMakeLists.txt`), one board header
  (`main/board_sensairshuttle.h`), `sdkconfig.defaults.sensairshuttle` (16 MB) plus the
  PSRAM overlay unless `-DC5VRX_PSRAM=0`. The XIAO build is unchanged.
- Upstream changes, all behind `C5VRX_BOARD_SENSAIRSHUTTLE`: IQ pads (`rf.h`), PARLIO TX on
  no pads (`transport.c`, as the upstream FPGA_IQ experiment does), Clock Pin D10 off,
  menu/status/splash drawn on the LCD from the UI rows without a composite GDMA chain
  (`menu.c`), no C5VRX logo or name on the derivative's screens (`menu.c`, `menu_ui.c`),
  console prefix `P` (`console.c`), amp off and LCD stage start (`main.c`).
- `main/lcd_panel.c`: ST7789P3 init (esp-board-manager register values), CS held low, one
  window per field, async row blocks, offset test pattern. `main/video_lcd.c`: 200 us
  timer-driven video task, decoder, gray->RGB565 LUT, 3 x 4-row DMA blocks with drop
  instead of stall, 2x 5x7 OSD, banded frame grab, raw capture, VSTAT lines, LCD menu.
- `components/cvbs_decoder/cvbs_synth.c`: integer-only on-target PAL/NTSC test card (host
  check: both standards decode, lock < 2 ms). `-DC5VRX_SYNTH=1` boots console + LCD only.
- `tools/grab_frame.py`, `tools/capture_raw.py` (pyserial, DTR/RTS low).
- Live video (M3) is not wired yet: in the receiver build the LCD shows the splash and
  menu, and the decoder waits for the demod feed (`transport_demod_feed()`).

Static HP SRAM left (idf.py size): PSRAM build 33.7 KB, PSRAM-off build 21.5 KB (upstream XIAO 35.2 KB);
the PSRAM-off boot no longer allocates the composite menu chain (~18-22 KB at the old boot peak).

Open: LCD offsets and MADCTL orientation (test pattern), maximum SPI clock through the
GPIO matrix (SPI2 IOMUX pins are 6/7, the LCD is on 23/24), IQ sampling phase on these
pads, heap at boot without PSRAM.

## 2026-12-19: first board run (synthetic build)

- The firmware runs: decoder locked on the synthetic card (100% sync, 0 missed, vlock), 37% CPU,
  console and VSTAT fine. The synthetic generator can't produce 20 MS/s in real time, so the card
  runs at about half speed (`synth_stall`); the real demod ring is filled by hardware.
- LCD black with the backlight on, although init reported ok. Probable cause: CS held low by GPIO
  across the SPI bus's first mode-3 clock edge, so the panel was one bit out of step for good.
  Fix: driver-managed CS (as Espressif's board files), 20 MHz default (Espressif: 17-20 MHz),
  `Pf <MHz>` / `Pk` to change the clock / re-initialise at runtime.
- Tooling: the USB console wedged when a tool wrote to a board that wasn't reading; `serial_log.py`
  now has `--wait` (open on plug-in without touching DTR/RTS), write timeouts and a clean close.

## 2026-12-19: LCD clock, orientation, letterbox (board)

- SPI clock 40/60/80 MHz all clean on the panel; default 40 MHz (25 fps needs >= 27 Mbit/s).
- Offsets 0,0 confirmed (1-px border visible on all edges).
- Console LCD commands ran in the console task while the video task used the SPI device:
  `Pm` hit an SPI bus-lock assert and rebooted. All LCD operations now run in the video task.
- Letterbox bars were drawn mid-field without reopening the decoder's window, so the rest of
  that field went into the bottom bar and stayed there. Fixed; letterbox (4:3, 284 x 213) is
  now the default.
- Orientation confirmed: MADCTL 0x60 (default) is upright with the USB connector at the bottom;
  0xE0 is mirrored and offset (RAM is 320 lines on that axis). Letterbox bars stay clean.
- M4 (LCD bring-up, synthetic source) done on the board. The synthetic generator saturates the CPU
  (busy 99%), so its picture runs at ~13 fps; that is a test-source limit only.

## 2026-12-19: M3 code: demod loopback (built, NOT yet run on the board)

- LCD build has no PARLIO TX. The TX BitScrambler runs the unchanged demod program in loopback
  (memory -> BS -> memory) on a GDMA pair triggered by the unused UHCI. Input: the raw ring's own
  RX descriptors, linked into the loopback's TX chain as RX completes them
  (`transport_demod_service`, every 200 us from the esp_timer task), so RX paces the BS and the
  BS never restarts between chunks. Output: a 32 KiB demod ring of 16-bit words, 16 x 2 KiB
  circular descriptors; the decoder reads byte 0 with stride 2. The write position comes from the
  loopback RX descriptor pointer (2 KiB = 51 us granularity); the sample index stays monotonic
  across transport restarts.
- Upstream restart/verify/rollback machinery unchanged: "TX enable/start" are the loopback.
- PSRAM build: the menu raster (~95 KB, no longer read by DMA) moves to PSRAM; HP SRAM left
  129 KB static. PSRAM-off build: 22 KB static left, the demod ring does not fit (receiver runs,
  no LCD video, logged). Needs a compact LCD UI buffer later.
- Status: `T` prints a DEMOD_LOOPBACK line (released descriptors, skips, restarts, bytes out).

## 2026-12-19: first live run

- Loopback ran (11,942 descriptors released, 0 skips, ~19.6 MB of demod output in the first
  seconds), no reboot. The decoder never locked (receiver on A1 5865, VTX channel unknown) and its
  sync search used 96% CPU at priority 4, starving the receiver's tasks (task WDT warnings).
- Fix: `acq_budget` (1024 samples per call while searching; the ring-lap logic jumps ahead), host
  check: lock still within 7 ms on clean and noisy captures. Video task priority 4 -> 2 (below
  the receiver's control/gain tasks); the loopback pacing stays in the esp_timer task.

## 2026-12-19: second live run

- `s` scan chose R7 5880 MHz (NTSC, quality 59); operator's VTX is on R1 (5658): to clarify.
- Decoder sees video (vlock at times, period ~1270 = NTSC) but only 6-38% of syncs, many lost lines
  and relocks: `max_us` 35-55 ms per decode call, i.e. the video task is preempted for tens of ms
  and the 819 us demod ring laps. Added `Pc` (per-task CPU over 2 s, FreeRTOS run-time stats) to
  see what runs instead.

## 2026-12-19: third live run, CPU budget

- VTX is on R7 (5880 MHz, the scan was right); the run stepped to R1, where nothing transmits, and
  the LCD kept the last picture ("froze").
- `Pc` on R1: gain_obs (p3) 40%, gain_fast (p4) 21%, control (p3) 17%, esp_timer 9%, video (p2)
  10-13%. The 200 us gain tick costs ~60% of the CPU, and control runs ~8 ms bursts that lap the
  0.8 ms demod ring when video is below it.
- Changes: video task priority 4; gain tick 500 us on this board (`RECEIVER_TICK_US`, trade-offs
  in receiver.c); decoder coasts through the undrawn field (`field_mask`, LOCKED only; host tests
  pass, single-field reads 0.24 -> 0.20 per sample); "no picture" screen (dark, status line) after
  0.5 s without a drawn field.

## 2026-12-19: live runs 5-7, decoder levels

- With the 3 ms yield guard the board survives retunes (60 s, 6 channel changes, no hang).
- On R7 the upstream FIELD_TRACE reports sync_valid 100%, but the LCD decoder relocks ~90/s: every
  relock is LOCKING -> 60 lines without an edge (`relock_miss = locking_fail`).
- Cause found on the host: `measure_levels` guessed blanking between tip and median. On a bright
  picture that puts the slicer above blanking, so the porches join the sync runs and the tracker's
  edge test (pre > threshold) fails; lock only happened when acquisition hit the vertical interval
  (synthetic "bright" content: 20-40 ms; the board's camera: never). Now blanking is the first
  strong histogram peak above the tip: bright, card and moving pictures all lock at 1.2 ms from any
  start line; host tests pass.
- Grab/capture: dumps pause decoding (console is priority 2); a grab without drawn fields now
  answers GRAB_REFUSED no_picture; the tools print progress and the last lines on a timeout.

## 2026-12-19: capture 10, the demod stream is not continuous

- Tool bug: `lcd_serial.open_port` set DTR/RTS low around the open, which left the chip stopped
  (frozen screen, no output). Every "hang" after a `--port` command was this. Fixed.
- First good capture (256 KiB, contiguous for 54 k samples): clean NTSC, sync every 1271 samples,
  tip 12 / blank 25 / picture ~28-36 (the demod codes step by ~2.6, i.e. ~25 levels). But the
  sync phase jumps by +131..141 samples (once +276) every ~10-27 k samples: a sync pulse is cut
  after 55 samples and starts again 139 samples later, i.e. a stretch of the stream is repeated.
  That is why the decoder never collects 16 clean lines (LOCKING -> relock).
- Suspect: the TX outlink restart. The first version restarted whenever `outlink_park` read 1,
  but that is the descriptor FSM, idle also while the current descriptor's data still moves; a
  restart then re-reads that descriptor. New feed mode 1 (default): restart only when the DMA
  still points at the previous tail and has written it back. `Pq 0|1` switches for A/B; T prints
  short/EOF output nodes; VSTAT `in_ksps` shows the decoder's input rate (20000 = real time).

## 2026-12-19: capture 12, lap loss rather than stale holes

- Both feed modes: sync phase jumps of +131..149 samples, never other sizes, and VSTAT
  `in_ksps` 7.6-9 M (real time is 20 M). A jump of constant +139 = 16384 mod 1271 is what a
  missed lap of the 32 KiB output ring produces (the decoder reads data one lap newer than it
  thinks); short-node holes would give variable jumps and an input rate above real time.
- Implemented anyway, kept off: decoder holes (`cvbs_hole`, skipped by acquisition, flywheel and
  row sampler; host `--holes`: 0 relocks with hole info vs 38 without) and loopback hole reports
  (`Ph 1`).
- This build measures: input bytes linked vs output bytes counted, output nodes by owner bit,
  output nodes per service call (histogram), longest gap between service calls. New feed mode 2
  (default): restart when the DMA latched a NULL next on an old tail (out_dscr 0, bf0 not the
  newest tail) and its FSM is idle.

## 2026-12-19: run 13, the BitScrambler loopback runs at 45% of real time

- `DEMOD_LOOPBACK_RATE`: out_bytes / in_bytes = 0.45 (both feed modes); owner-bit and bf0 node
  counts agree, adv per call < 8 (no missed output laps). The demod program is 1:1 (read 16, write
  16), so the loopback DMA is too slow: the TX descriptors (one per RX node) get relinked before
  the DMA reaches them and it reads RX nodes one ring lap later: +16384 samples = the +139 jumps.
- Likely cause: the IDF loopback driver leaves both GDMA channels at single-beat transfers (the
  receiver's PARLIO channels use 32-byte bursts). Now incr8 + descriptor bursts by default; `Pb
  <0..3>` switches (0 single .. 3 incr16), T prints the channel conf registers.

## 2026-12-20: runs 14/15, bursts give real time; the stream phase still walks by ring laps

- Pb 2 (incr8): in_ksps ~20000, out = in bytes. Picture locks (16-17 fps), sync 40-64 %, ~30 relocks/s.
- Capture 15: line intervals 1271 with steps of +-139/+-420 samples every ~5 lines (= +-1, +-3 input
  ring laps mod the line). Not exact repeats (the demod is stateful). Hypothesis: the BitScrambler
  sometimes trails RX by a whole lap and reads overwritten nodes. Instrumented: DEMOD_LOOPBACK_LAG
  (TX node behind RX node per service call), RX node lengths, Pz decoder pause (bus-load test).

## 2026-12-20: run 16, lag is fine; output head now from owner bits

- DEMOD_LOOPBACK_LAG: TX trails RX by 4-5 input nodes (max 7 of 9): the BitScrambler does not lap
  the input ring. RX nodes are 6 x 4092 + 2 x 2062 + 4092 bytes. Pz (decoder paused) changes nothing.
- First seconds after a reboot (run 15 after a WDT reset) showed sync 90 %, later ~50 %.
- Ph 1 hung the decoder (task WDT in process_line): holes stay off.
- Change: the output head advanced from in_dscr_bf0 (the descriptor already *fetched*), which can
  run one node ahead of the node being written: the decoder could read a node's stale tail. Now
  nodes count only when their owner bit is cleared (written back complete), in order; partial
  lengths get a histogram. Input release keeps one node of margin behind the active RX node.

## 2026-12-20: run 17, no partial nodes; decoder re-phases on source jumps

- With the owner-bit head: partial_nodes = 0 (the earlier ones were the bf0 artefact). TX lag 5-6
  nodes (max 8 of 9). Picture "getting closer"; sync 40-65 %, ~30 relocks/s.
- Capture 17 still has line-phase steps of ~+-140 samples every 5-7 lines; their origin is not yet
  found (not output-node related, not input re-reads: no repeated stretches).
- Decoder: after two missed syncs a wide search (+-192 samples); an edge at the same offset on two
  lines in a row becomes the new phase (`rephase` in VSTAT). Board capture 17 on the host: 13 -> 95
  of 201 lines found, relocks 1 -> 0. Host suite: all pass (dropouts case needed the 2-line check).

## 2026-12-20: run 18, 30 fps; the +-140 line jumps were a capture artefact

- With the re-phase: fps 28-30, sync ~82 %, ~2 relocks/s, ~190 re-phases/s, lcd_drop ~600/s.
  User: "much better, still not perfect but almost".
- Captures 17/18: the jumps cluster mid-way between the capture's own gaps (every 15360 samples):
  the byte-wise copy to PSRAM took longer than a ring lap and copied overwritten stretches. The
  capture now copies 1024-sample chunks and drops (as a gap) any chunk the producer could have
  overwritten meanwhile. Earlier capture-based conclusions (10-18) need re-checking.
- LCD SPI default 40 -> 60 MHz (rows dropped at 30 fps; 80 MHz was clean on the board).

## 2026-12-20: run 19, the stream is clean; the decoder loses lines when it yields

- Validated capture 19: no line jumps apart from the capture's own gaps and the vertical interval.
  The demod stream is continuous. User still sees tearing.
- VSTAT: lost ~4400 lines/s, yields ~110/s, lcd_drop ~600/s at 60 MHz. Each yield slept a 1 ms
  RTOS tick, longer than the 0.8 ms demod ring: every yield lost ~13 lines.
- Change: demod ring 64 KiB (1.6 ms) when 48 KiB of internal RAM stay free (else 32 KiB; T and the
  boot line print the size); the yield blocks for two 200 us loopback ticks instead of a 1 ms tick.

## 2026-12-20: run 20, 64 KiB ring: fewer lost lines, but the decoder runs out of CPU

- Ring 65536 (heap_internal 53 KB left, min 41 KB). lost 4400 -> ~1000 lines/s, but decoder cpu
  47 -> 70 %, busy ~78 %, locking_fail ~70/s, fps 1-10. User: "more tearing". The lost lines had
  been shedding load: the decoder is too slow per line (~10-20k cycles).
- emit_row did 64-bit index math (base + offset, hole compare, mask) for each of ~1100 reads per
  row: rewritten with 32-bit offsets from the line base. Host suite passes (same output).

## 2026-12-20: run 21, emit_row was not the cost: acquisition locked a ring behind

- 32-bit emit_row: decoder cpu unchanged (~65 %), fps 3-14, locking_fail ~50/s.
- Cause: unlocked, the acquisition scans acq_budget (1024) samples per call while ~4000 arrive per
  tick, so it always searched the oldest data and locked a whole ring behind the head; LOCKING then
  had to catch up through it while the producer overwrote it (lost lines -> 60 misses -> fail).
  The 64 KiB ring doubled the catch-up. Now an acquisition that lags > 8192 samples (and has no
  edge chain in progress) restarts 4096 samples behind the head. Host suite passes, also with
  --acq-budget 1024 --chunk 4000 (board-like).

## 2026-12-20: run 22, acquisition fix: on par with run 19

- fps 21-30, sync 70-82 %, lost ~3000-4000 lines/s, relocks ~1/s, lcd_drop ~200/s (60 MHz).
  User: "pretty good, not sure it is better than 19". TASKCPU: IDLE 1.3 %: the CPU is saturated
  (video 48, gain 24, control 12, esp_timer 11 %); the lost lines are the decoder running out of CPU.
- LCD SPI default 80 MHz (user request; clean in the bring-up test). Decoder per-part cycle
  counters (cyc_acq/edge/emit in VSTAT) to find the cost. firmware/shuttle_run19 rebuilt from
  97dd6e47 for an A/B comparison.

## 2026-12-20: run 23 / A-B, 80 MHz LCD stalls the video

- Run-19 firmware: fine at 60 MHz, fps 0 right after `Pf 80`; the latest at 80 MHz: fps 1-5. The
  receiver's own FIELD_TRACE sync stayed 90-100 %: not RF. The LCD pipeline stalls at 80 MHz (the
  bring-up test only showed a still pattern). Back to 60 MHz.
- Cycle counters (at the stalled 80 MHz): find_edge 9-22 % of the CPU, emit_row 1-6 %, acquire ~0.
  find_edge now reads with 32-bit offsets; the +-192 wide search runs on the 2nd/3rd missed line and
  then every 8th (not every missed line).

## 2026-12-20: run 24, CPU-bound: draw every 2nd frame

- 60 MHz again: fps 14-19, sync 62-77 %, lost ~2400 lines/s, relocks ~15/s. Cycle split: emit_row
  (incl. the LCD row callback) ~25 %, find_edge ~11 %, acquire 8-19 %; receiver tasks ~50 %, idle 3 %.
  The decoder cannot do every line plus 30 rows-fields/s; lost lines tear the picture.
- cfg.frame_div: draw every Nth wanted field, coast the others on the flywheel like the undrawn
  parity. Board default 2 (<= 15 fps), `Pv <1..4>` switches live. Host suite unchanged (default 0).

## 2026-12-20: run 25, the decoder waited on the SPI bus

- Pv 1/2/3 looked the same to the user ("more fps is better"). Lost lines scaled with drawn fields
  (~140 per drawn field) while the decoder CPU fell to ~20 %: not CPU. emit_row (incl. the row
  callback) cost ~17k cycles = ~70 us per drawn row, more than a 63.5 us line.
- Cause: esp_lcd's SPI tx_color calls spi_device_acquire_bus for every block, which waits for the
  previous queued block to finish (~300 us per 4-row block at 60 MHz). The video task blocked there.
- Change: an LCD sender task (priority 5) takes window/data items from a queue; the video task
  never touches the SPI for video rows; 6 row blocks; a full queue or busy block drops LCD rows
  (lcd_drop), never video lines. frame_div default back to 1 (Pv still switches).

## 2026-12-20: run 26, black screen: esp_lcd used from two tasks

- No VSTAT, no video/lcd task in TASKCPU, black screen. Suspected: the video task still drew the
  no-signal screen (at boot, before the first field), menu and bars through esp_lcd directly while
  the new LCD task used it; esp_lcd's SPI IO keeps unlocked state (in-flight transaction count), so
  a get_trans_result could wait forever. All lcd_panel entry points now take a recursive mutex.

## 2026-12-20: run 27, LCD task works (lcd_drop 0); lines still lost

- fps 20-26, sync ~50 %, lost ~4000 lines/s, lcd_drop 0, emit ~26 % (~11k cycles/row: the decode
  itself). User: duplicated lines (lost lines leave old rows on screen).
- Video at priority 4 shared time slices with the gain sentinel (4): 1 ms slices vs a 0.8 ms ring
  (32 KiB: the 64 KiB rule wanted 48 KiB spare). Now video 5, LCD task 6; 64 KiB when 32 KiB stay
  free. Trade-off: the sentinel waits up to the 3 ms guard under heavy decoding.

## 2026-12-20: run 28, 64 KiB + priority 5: lost lines halved

- heap_internal 43 KB (64 KiB ring). fps 14-19, sync 64-73 %, lost ~2000 lines/s, lcd_drop 0.
  User: still duplicated lines, end result better. The decoder falls behind during a drawn field
  (emit ~11k cycles/row) until the ring laps it; skipped rows keep stale content.
- emit_row fast path (no hole, no wrap, not NEAREST): pixel = LUT[sum of two adjacent samples],
  the LUT rebuilt only on real level changes. Host suite passes. Decoder state 1720 B (buffer 2048).

## 2026-12-20: run 29, LUT emit; start screen rows repeated

- fps 11-20, sync 65-72 %, lost ~1300 lines/s, lcd_drop ~700/s; LCD task 11 % CPU (~25k cycles per
  4-row esp_lcd transfer). The cyc_* counters include preemption (cycle counter), so they are only
  indicative. User: repeated ("tiled") lines before the video starts.
- draw_ui filled a block before waiting for it to be free: it overwrote blocks still being sent
  (since the LCD task). Fixed. LCD blocks 8 rows x 3 (same RAM), half the transfers.

## 2026-12-20: run 30, start screen fixed; video still CPU-bound

- fps 12-22, lost ~1100 lines/s, lcd_drop ~1200/s, IDLE 1.5 %, LCD task 13 % even with 8-row blocks.
- lcd_panel now uses spi_master directly: commands polled after draining, pixel blocks queued from a
  pool of 8 with D/C in the pre callback and done counting in the post callback. No bus
  acquire/release per block (esp_lcd's tx_color did that and waited for the previous block).

## 2026-12-20: runs 31/32, spi_master LCD; 80 MHz starves the loopback DMA

- Run 31 (60 MHz): LCD task 12 %, lcd_drop ~1600/s (decoder rows 8 MB/s > SPI 7.5 MB/s): bottom of
  the frame worse. Loopback lag already up to 8 of 9 nodes (3559 counts at 8; run 30: 193).
- Run 32 (Pf 80): lcd_drop 0, LCD task 1 %, but decoder sync 35 % (receiver's own 89 %): SPI DMA
  bandwidth pushed the loopback into lapping the radio ring.
- GDMA arbitration priority: loopback 9, other RX channels 5, the rest (LCD SPI TX) 0.
- Run 33 (priority on at boot): no picture, empty log. Priority now off by default; Pa 1 / Pa 0 live.
- Run 33 (log arrived late; it was not empty): priority on + 80 MHz: sync 81-90 %, lcd_drop 0.
- Run 34: Pa 1 raised PARLIO RX FIFO overflows (~4/s -> ~20/s; they occur in every run), the
  receiver dropped out. Priority order now radio RX 9 > loopback 5 > LCD 0, on by default.
- Run 35: best decoder numbers yet (80 MHz: 28 fps, sync 99 %, lcd_drop 0, rx_overflow 0) but the
  panel was black: LCD init ran after the receiver start with the SPI TX starved at priority 0.
  Now radio RX 9, everything else 5.
- Run 37 (all but radio at 5): black; the loopback lagged 8 nodes and lapped, the decoder sat
  LOCKED with no lines. Back to radio 9 > loopback 5 > LCD 0; lcd_init drops the priority while it
  talks to the panel.
- Run 38: decoder good at 80 MHz (28 fps, sync 99 %, lcd_drop 0) but the panel black. Every run
  with the LCD SPI TX below the loopback TX (33/35/38) was black: starved SPI DMA sends zeros.
  TX channels now all equal (0); RX ordered radio 9 > loopback 5. Decoder: seconds LOCKED with no
  line processed (runs 37/38): relock when the flywheel is a ring ahead or its period is off.
- Run 39: picture at both clocks, then seconds of LOCKED with no field (vlock 0, rephase rising,
  nothing drawn): the run-38 guard did not fire. Relock after 4x313 lines without a field start.
- Run 40: decoder healthy all run (20-26 fps, sync 90-99 %) but the panel black after the start
  screen. Run 41: Pa 0 alone did not help, LCD re-init brought the picture back, Pa 1 afterwards
  kept it (sync 90 %+). So the panel state gets lost after boot (likely a corrupted command byte).
  The LCD task now re-sends sleep out / normal mode / format / MADCTL / invert / display on every
  2 s at a window boundary.
- Run 42: refresh did not help (black after the start screen, odd mostly-white frames later). DMA priority off by default again; to be switched on live.
- Run 43: boot (priority off) good with some tearing; Pa 1 at 15 s -> black for good. The LCD's SPI TX starves under any RX priority above it. Pa 2: LCD TX 9 = radio RX 9 > loopback 5.

## 2026-12-21: run 44, complete picture

- Pa 2 (radio RX 9 = LCD SPI TX 9 > loopback 5) and the LCD at 80 MHz: user "complete and almost
  perfect". 20 fps, sync 93-99 %, 0-85 lost lines/s, lcd_drop ~80/s (60 MHz: lcd_drop ~2000/s).
  Both now the defaults. rx_overflow 74 over the run (to watch).
- Run 45 (new defaults from boot): sync ~99 %, 0 lost, rx_overflow 0, but the picture jumps: ~35 re-phases/s, vlock dropping now and then, ~1 relock/s. No re-phase in the vertical interval now.
- Run 46: still ~33 re-phases/s (about one per drawn field), ~80 missed syncs/s, ~1 relock/s. Cause: the undrawn field was coasted whole and the phase drifted out of the locked window. Coasted fields now track every 4th line.
- Run 47: jumps up and down = relocks (~1 every 2-3 s, each after a burst of ~500 missed syncs), matching the 2 s lcd_refresh pause. Refresh removed. Colour: burst present in capture 19 at ~1.5 codes vs ~0.65 noise (sync depth 13 codes).
- Run 48: relocks ~1/s, re-phases ~30/s, ~40 missed syncs/s; user: jumps several times a second. Added a decoder event trace (Pe): re-phases, field offsets, coasted fields, miss bursts, relocks with line index.
- Run 49 event trace: (1) while V-locked every field was coasted, no field start accepted, V-lock
  lost every 4th field (vertical jumps): the parity check rejected the detections. Now any V-sync in
  the expected window counts, parity alternates. (2) Re-phase +139..+141 samples at line ~170-180 of
  every drawn field: the loopback still laps the radio ring while the LCD sends (LCD at 9 starves
  the loopback at 5). Pa 3 added: radio 9, loopback = LCD = 5.
- Run 50: Pa 3 black (LCD below the radio starves). Mode 2 with the V-window fix: still every field coasted; trace now logs every V detection (D/d).
- Run 51: Pa 0 at 80 MHz: line sync broke (laps). Mode 2 trace: V detections at k = 250 / 237
  (= 263 - 13 / - 26): each loopback lap of the 32 KiB radio ring skips 16384 samples = 13 lines - 139
  samples, so the field line count ran 13 lines short per lap and the V-sync fell outside its window.
  The decoder now advances k by the skipped lines on a lap-sized re-phase. The laps themselves
  (tears) remain: the BitScrambler loopback runs barely above real time.
- Run 52: vertical jumps gone (user), 30 fps, sync 99 %. Tears remain: one lap per drawn field at
  line ~170. Radio ring 59.75 KiB on the PSRAM shuttle build (lap = 24 NTSC lines + 87 samples, still
  seen as a re-phase), demod ring 32 KiB. firmware/shuttle_prev holds the run-52 build.
- Run 53: 59.75 KiB radio ring much worse (loopback trailed across the whole ring, still lapped; 32 KiB demod ring lost ~2000 lines/s). Reverted.
- Run 54: 80 MHz every frame best (sync 97-99 %, lost ~0-80/s, ~25 re-phases/s); 60 MHz: lcd_drop ~2000/s, lost ~1000/s, many tears. (Pv 2 was not reached: log too short.) The BitScrambler has no clock control; remaining lever: its [D,D] output doubles the loopback write traffic.

## 2026-12-21: single-byte demod output

- main/d32s.bsasm: D32-R2 with "write 8" (the code byte only) instead of "write 16" ([D,D]); the
  loopback writes 20 MB/s instead of 40. Demod logic and table unchanged. Feed stride 1 (the 64 KiB
  demod ring now holds 3.3 ms). firmware/shuttle_prev holds the run-54 build.
- 100 MHz LCD: not available (GPSPI clock from PLL 160 MHz: 80 MHz is the top step).
- Run 55: user "crystal clear". 30 fps, sync 99.9-100 %, 0 lost lines, 0 dropped LCD rows, no new re-phases (no loopback laps). Loopback lag still 5-7 of 9 nodes typical: headroom is small, watch it.
- Colour feasibility (research/colour/ntsc_colour.py, host): capture 19 burst 2.6 codes peak (whole would be ~6.5: the demod attenuates 3.58 MHz ~8 dB), off-frequency 0.46. With a per-line burst reference the old capture decodes to consistent green/brown + blue areas. Needs a fresh long capture of a colourful scene.

## 2026-12-21: NTSC colour, first board build

- Capture colour1 (1 MiB): the host prototype decodes recognisable colour (red, blue, skin, yellow);
  burst 3.85 codes peak (~5 expected: ~0.77 at 3.58 MHz), off-frequency 0.26.
- Decoder: cfg.colour (saturation/16). Per row on the fast path: burst correlation (40 samples,
  absolute-index subcarrier phase, per-line reference), chroma U/V per 4-pixel cell from a 6-sample
  (~1 cycle) correlation, rotated to the burst. cvbs_row_chroma(). Board: Pu <sat>, off by default;
  YUV -> RGB565 per cell in on_row. Not yet verified on host frames (capture gaps stop field lock);
  capture copy now memcpy for stride 1.
- Run 57/58: colour rows ~19.4k cycles (gray ~10.4k; a line leaves ~13k): chroma ~9.5k per even
  row, RGB conversion +4k. Sync held only for the first rows of each field.
- Colour mode now stores Y + chroma per row in a PSRAM field buffer (double-buffered); the LCD
  task converts and sends the field during the next (undrawn) field. One field more latency.
  lcd_wait_done() sleeps on an SPI completion notification. Burst angle search 64 -> 16 steps.
- Run 60: colour every 4th row held the whole field; two reboots: task watchdog, IDLE starved >5 s (CPU fully used in colour). IDLE no longer watched; the video task is subscribed instead.
- Run 61: 60 s, no reboot. Colour on (every 4th row): 25-30 fps, sync 97-98 %, ~300-800 lost lines/s, ~0.5 relocks/s, ~400 rows skipped/s (old content kept), row ~13.5k cycles, chroma ~8.7k per computation; LCD task 25 % CPU (conversion).
- Run 62 A/B: decoder in IRAM vs flash: same (row ~13.4k, chroma ~7.7k after the table/gain changes; was 8.7k). Stalls are data, not code fetch. IRAM kept. Colour conversion now runs below the video task's priority.
- Run 63: user "clean". Colour on at boot: 22-30 fps, sync 97.7-99.9 %, lost 0-18 lines/s (was ~800), ~250 rows skipped/s, no reboot. User: keep the PSRAM field-buffer design.
- Run 64 (split field buffer): no reboot. row_cyc ~12.3k (run 63 13.4k), rowcb ~5.1k (6.0k), rows skipped ~26/s (run 63 ~270/s), sync 97.4-100 %, lost 0-9/s, 24-30 fps. Internal heap left 12.3 KB (largest block 6.9 KB) after the allocation: little headroom for later internal allocations.

## 2026-12-21: touch, cleanup, shared timer, PSRAM 120 MHz

- Run 65 (80 MHz build, touch): CST816T found at 0x15, 0 read failures in ~5000 reads. All
  gestures recognised and acted on: swipe left/right = previous/next channel (R6/R7), swipe
  down/up = previous/next band (L7/R7), 2 s hold = scan (found video at 5880 MHz, named F8: same
  frequency as R7). Default map 1 (axes swapped) is right. Touch task 1.4 % CPU.
- Run 66 (PSRAM + flash 120 MHz, Py 200/300/200): boots and runs. row_cyc ~10.4k (run 64 at
  80 MHz: 12.3k), chroma ~7.0k (7.6k). But rows skipped ~100/s (run 64 ~26/s), sync dips to
  92-98 %, lost up to 20 lines/s. Py 300 vs 200: no visible or measured difference.
  User: no visible difference. Possible cause: 49 x 120 MHz = 5880 MHz, exactly R7 (not proven;
  an A/B on another channel would show it). The 80 MHz build stays the default; tick stays 200 us.
- Run 67 A/B, VTX farther away, R7: user saw equal quality. 120 MHz: sync 98.9-100 % (one ~1 s
  lock loss, cause unknown), lost ~7 lines/s, 28.8 fps, row_cyc ~10.9k, skips ~120/s. 80 MHz: sync
  98.1-100 %, lost ~6/s, 29.8 fps, row_cyc ~11.4k, skips ~180/s. Both have 10-15 s bursts of
  400-550 skips/s, so the R7 harmonic is not visible. Loopback lag reaches 8 of 9 nodes in both.
  PSRAM + flash at 120 MHz is now the sensairshuttle default (-DC5VRX_PSRAM120=0 for 80 MHz).
- Scan keeps the current channel's name when the found frequency matches (R7 rather than F8).
- Run 68 (video task: no forced yield while the decoder catches up, 200 us yield): user "very
  good, colours pop". 90 s, no reboot: rows skipped ~5/s (max 27; run 67 ~120-180/s with 10-15 s
  bursts of ~500), yields 0-6/s (was 15-80), video task 35 % CPU (was 40-46 %), sync avg 99.4 %
  (min 93.8 %), lost ~1.7 lines/s, 28.7 fps. Gain tasks got more time (gain_obs 7.3 %, gain_fast
  9.6 %). Loopback lag at 8 of 9 nodes: 3 % of service calls (run 67: ~15 %); 2 loopback skips.
- Run 69 (video timer from the interrupt): no esp_timer task in TASKCPU any more (run 68: 8.8 %),
  no reboot in 120 s. Colour every 2nd row (30-90 s): user "sharper"; sync avg 99.3 %, 28.2 fps,
  lost ~6 lines/s, rows skipped ~11/s (one 1 s burst of 223), video task 40 % (35 % at every 4th).
  Every 2nd row is now the default (a saved chroma_ev setting still wins).
- Found: .gitignore's sdkconfig.* had kept sdkconfig.defaults.sensairshuttle out of git (a clean
  checkout would have built without the board settings). Now tracked.
- Run 70 (one shared field memory): no reboot. Every 2nd row: rowcb ~2.0-2.2k cycles (run 69
  ~4k), row ~8.6-10.3k (11.4k), rows skipped ~4-5/s (11), sync 99.4-99.8 %. Every row: skips
  ~54/s with bursts to ~600, video task 46 %: kept at every 2nd row (rows of a pair share one
  chroma slot anyway). User: colour still looks drawn in blocks.
- The LCD conversion now interpolates chroma: the second row of a pair averages with the next
  pair, each half cell weighs 3:1 towards its neighbour (runs in the LCD task, below the decoder).
- Run 71 (interpolated chroma): user "colour edges much better, image noisier". Signal 54-59
  (run 70: 60-63), jitter 2.2 (1.1), sync 98.7 %: a weaker signal. Also the LCD task took 29 %
  (19 %), rows dropped ~6/s (busy buffer: the conversion ran into the next field), 26.8 fps.
  Conversion rewritten: deltas once per cell, 4 px per 32-bit luma load, two 32-bit stores.
- Run 72 (faster conversion): user "much better". No reboot, 0 rows dropped by the LCD (run 71:
  ~6/s), 28.6 fps, sync 99.3 %, rows skipped ~11/s. Signal 44-57 with the drone at the same
  place (run 70: 60-63), gain 46 (42). Loopback lag 8 of 9 nodes in ~29 % of service calls since
  run 71 (run 68: 3 %), no loopback skips, fewer re-phases (30; run 68: 71). Suspect: CPU traffic
  to internal RAM (more field rows there since run 70) slows the loopback DMA. A/B against a
  rebuilt run-68 build (firmware/shuttle_run68) pending.
- Run 73 A/B (rebuilt run-68 build vs current, same drone position): equal. Signal 63 vs 59,
  gain 33 in both, lag 8 of 9 nodes 29 % vs 28 %, sync 99.8/99.9 %, 29.9 fps: the weaker signal
  and the loopback lag are not regressions (run 68 had colour every 4th row: less CPU traffic
  to internal RAM). Run 74: VTX off (signal 2).
- Run 75, AHB 40 vs 48 MHz (Pb, 240 MHz root / 6 vs / 5; the chip's AHB limit is 48): at 40 the
  loopback was <= 2 nodes behind in 37 % of service calls, 7-8 in 45 %, 25 re-phases a minute;
  at 48 within 2 nodes 98.5 %, 8 never, 6 re-phases a minute. Sync 99.6 -> 99.7 %, 29.5 fps
  both, signal 63-65; user: looks the same. The AHB carries the radio RX DMA, the loopback, the
  BitScrambler and the LCD DMA. 48 MHz is now the default, applied 12 s after boot.
- Run 76 (AHB 48 MHz by default, 12 s after boot): 90 s, no reboot. After the switch: loopback
  within 2 nodes 98.9 % of service calls (>= 7: 0.13 %), 3 loopback skips, 6 re-phases,
  sync 99.7 % (min 96.0), lost ~7 lines/s, rows skipped ~4/s, 29.6 fps, 0 LCD drops.
- Boot (runs 77/78): no PSRAM memory test, bootloader logs warnings only, LCD splash 1-3 s
  (ends when the boot sampling-phase check is done and the decoder holds line lock). First app
  log at 0.28 s (was 1.0 s); user: 2.78 s from plugging in to the first image (was ~6 s).
  BOOT_PHASE 1.0 s. In the logged run 78 the gain sat at G79 for the first ~8 s and the splash
  ran its full 3 s (no picture to lock on); not reproduced since.
- OSD: "R7 LOCK 99% -62" plus an 8-bar RSSI graph from the calibrated input level (-90..-40 dBm
  at the chip pin). Run 77: the bars fell to 0 with a good picture (the level needs >= 50
  unclipped probes a second); now a mostly clipped second shows all bars ("MAX"), any other
  invalid second holds the last reading for 3 s.
- Runs 79/80 (luma 4-sample box, Px A/B): user "new seems less noisy". Box: row ~11.8k cycles,
  rows skipped ~13/s; linear: ~10.3k, ~6/s; sync 99.7-99.9 % both. Box stays the default.
- Run 81 A/B (burst smoothing, weak signal ~-79 dBm): user "maybe new holds colour better, hard
  to say". Chroma cost unchanged (~6.7k cycles a chroma row). Not a clean A/B: in the new run a
  status dump, an IQ snapshot, gain MAX and a manual full RF optimisation ('B') arrived on the
  console mid-test (not from serial_log) and the video stopped for the calibration. Since run 79
  the gain mode was RSSI (EXP active=0x1, saved); MAX is this boot only, the next boot is LEVEL.
  Burst smoothing kept (host-measured benefit, no cost).
- Run 82: LCDCONV profile: the YUV -> RGB565 conversion costs 8.3k cycles a colour row clean
  (~19 % CPU at 30 fps), 14k average with the video task's preemption; SPI queue 1.6k a block.
  No modem probes that run (console now drops "AT..." lines: ModemManager sent T/I/G/C/M/F keys
  in runs 79/81). User: some purple / yellow-green colour noise.
- Run 83 (Pq A/B: vertical chroma average + coring): stable, 30 fps, sync 96-100 %. Cost ~1.7k
  cycles a chroma row (shifts instead of divisions since). Host, noise 2: colour noise 26 -> 17,
  speckle on grey 18.7 -> 6.3.
- Run 84 (colour grab, Ph): the "purple / yellow-green noise" is cross-colour, fringes on sharp
  luma edges (camera OSD text, fine detail), not random colour noise (so the vertical average
  and coring of run 83 changed little). Added an NTSC line comb to the chroma demodulator
  (d_n - d_n-1, one tracked line period back): host test card false colour 4.4 -> 1.1, real
  colour kept (saturation 24.9 vs 24.9, hue +2.7 deg). Default now comb + coring (Pq 6).
- Run 85 (line comb on board): user "OSD is clean". The comb-off grab (cgrab_off.png) shows the
  cross-colour plainly: purple / green fringes on the camera OSD text and rainbow sparkle on
  edges. Cost: chroma ~9.9k cycles a chroma row (was 6.9k), row 13.6k; rows skipped ~20/s
  (peaks 60), sync 99.8-99.9 %, 30 fps, no LCD drops.
