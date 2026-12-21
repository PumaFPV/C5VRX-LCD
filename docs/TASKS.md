# C5VRX-LCD port: tasks

Tick a box when a task is done; add the date or the run number if it helps.
Design: [LCD_PORT](LCD_PORT.md). Run log: [PROGRESS](PROGRESS.md).

## Now

- [ ] Run the 6-stage demo on the board (`Pz`, or flash the `-DC5VRX_DEMO=1` build) and check each stage looks right
- [ ] Range test against the goggles: note where each one breaks up

## Next

- [ ] Measure latency, camera to screen (e.g. film a stopwatch shown on both)
- [ ] Re-test the PSRAM-off build (`-DC5VRX_PSRAM=0`): does LCD video still not fit?
- [ ] Push the `sensairshuttle-lcd` branch
- [ ] Send upstream: ignore modem probes (`AT...`) on the console
- [ ] Send upstream: scan keeps the current band's channel name (R7, not F8)

## Maybe

- [ ] Cheaper line comb, to win back the extra skipped rows (~20/s)
- [ ] PAL colour (only if a camera can switch to PAL)
- [ ] Gain timer from the interrupt on upstream boards (saved ~9 % CPU here; needs testing there)
- [ ] End the boot screen on video lock on upstream too (picture ~1 s sooner)
- [ ] Decoder on a Linux SBC fed with raw samples (USB FIFO bridge or a parallel camera input)

## Done

- [x] M0 recon, M1 board port, M2 host decoder, M3 demod loopback, M4 LCD bring-up, M5 live video
- [x] M6 polish: NTSC/PAL auto, OSD + RSSI bars, letterbox, touch, NVS settings
- [x] NTSC colour with line comb (run 85: clean OSD, 30 fps, sync 99.8 %)
- [x] Boot to first picture in ~2.8 s
- [x] Demo mode, 6 stages (built, not yet run on the board)
- [x] Docs: README port section, LCD_PORT, PORT_NOTES
