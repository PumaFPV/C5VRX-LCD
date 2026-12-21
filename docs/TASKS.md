# C5VRX-LCD port: tasks

Tick a box when a task is done; add the date or the run number if it helps.
Design: [LCD_PORT](LCD_PORT.md). Run log: [PROGRESS](PROGRESS.md).

## Now

- [ ] Run the 6-stage demo on the board (`Pz`, or flash the `-DC5VRX_DEMO=1` build) and check each stage looks right
- [ ] Range test against the goggles: note where each one breaks up

## Next

- [ ] Measure latency, camera to screen (e.g. film a stopwatch shown on both)
- [ ] Re-test the PSRAM-off build (`-DC5VRX_PSRAM=0`): does LCD video still not fit?
- [x] Push the `sensairshuttle-lcd` branch to github.com/PumaFPV/C5VRX-LCD (2026-12-22)
- [ ] Send upstream: ignore modem probes (`AT...`) on the console
- [ ] Send upstream: scan keeps the current band's channel name (R7, not F8)

## Maybe

- [ ] Cheaper line comb, to win back the extra skipped rows (~20/s)
- [ ] PAL colour (only if a camera can switch to PAL)
- [ ] Gain timer from the interrupt on upstream boards (saved ~9 % CPU here; needs testing there)
- [ ] End the boot screen on video lock on upstream too (picture ~1 s sooner)
- [ ] Decoder on a Linux SBC fed with raw samples (USB FIFO bridge or a parallel camera input)

## Done

### 2026-12-19: recon, board port, decoder, LCD bring-up
- [x] M0 recon: upstream is C5VRX-5; IQ goes through 8 real pads, upstream pads collide with the LCD, I²C and amp (PORT_NOTES)
- [x] New IQ pads {7, 8, 9, 11 | 0, 10, 27, 12}; shuttle sensor board removed, amp held off
- [x] M1 board port: `-DC5VRX_BOARD=sensairshuttle`, board header, 16 MB flash, PSRAM overlay, USB console; XIAO build unchanged
- [x] M2 host decoder: portable C, sync + flywheel + PAL/NTSC auto, synthetic generator, 12 host tests passing
- [x] Menu, status and splash drawn on the LCD (no composite chain), no C5VRX logo on the port
- [x] M4 LCD bring-up: ST7789P3 init, offsets 0,0, orientation (MADCTL 0x60), 4:3 letterbox, synthetic test card on screen
- [x] M3 demod loopback: unchanged BitScrambler program, memory to BS to memory, fed from the RX ring
- [x] First live picture; decoder search capped so it no longer starves the radio; gain tick 500 µs

### 2026-12-20: getting a clean, stable picture
- [x] Loopback at real time (DMA bursts), output position from owner bits (no stale tails)
- [x] Raw capture tool fixed (its own copy gaps had looked like stream jumps); stream proved continuous
- [x] Decoder re-phase on source jumps, acquisition restarts near the head
- [x] LCD sender task, so the decoder never waits on SPI; esp_lcd behind a mutex
- [x] Task priorities and yields sorted out; first 30 fps

### 2026-12-21: complete picture, colour, polish
- [x] Run 44: complete picture; LCD at 80 MHz after the DMA priority fix
- [x] Run 55: "crystal clear" greyscale, 30 fps, sync 99.9–100 %
- [x] NTSC colour: burst lock, U/V per 4-pixel cell, PSRAM field buffer, colour on by default
- [x] Touch: swipe for channel/band, hold to scan
- [x] Video timer from the interrupt, shared field memory, chroma every 2nd row with interpolation
- [x] PSRAM and flash at 120 MHz; AHB 48 MHz (loopback stops lagging)
- [x] Boot to first picture in ~2.8 s (was ~6 s)
- [x] OSD "R7 LOCK 99% -62" plus 8 RSSI bars
- [x] Console ignores ModemManager `AT` probes; scan keeps the band's channel name
- [x] 4-sample box luma filter, burst smoothing, chroma coring
- [x] NTSC line comb: cross-colour gone, OSD text clean (run 85)
- [x] Demo mode, 6 stages, plus a boot-into-demo build (not yet run on the board)

### 2026-12-22: docs
- [x] README port section, LCD_PORT design page, PORT_NOTES fixes, this task list
