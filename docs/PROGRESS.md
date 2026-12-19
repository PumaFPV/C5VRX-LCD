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
