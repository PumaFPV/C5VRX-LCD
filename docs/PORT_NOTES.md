# C5VRX-LCD port: recon notes (M0)

Port of [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and the C5VRX
contributors to the Espressif ESP-SensairShuttle v1.0, picture on the board's
LCD. Not an official C5VRX release. Base: upstream `main` at `ba945b0e`
(C5VRX-5). Operator decision 2026-12-19: **LCD only, no composite output.**

Sources checked: upstream `main/` (transport.c, rf.c/h, receiver.h, menu*.c/h,
control.c, picture_sync.h, *.bsasm), `docs/FINDINGS.md`, `AGENTS.md`; ESP-IDF
v6.0.2 source (`esp_driver_bitscrambler`, `esp_hal_dma/esp32c5`, `soc/esp32c5`);
the board schematic `SCH_SCH-ESP-SensairShuttle-MainBoard-V1_0_2025-12-16.pdf`
(dl.espressif.com), the esp-bsp `esp_sensairshuttle` BSP and the
esp-board-manager `esp_sensairshuttle` board files.

## Note: upstream differs from the brief

The brief describes the C5VRX-3 layout (`video.c`, `fm_phase8_hr_live.bsasm`,
`direct_gain_v3.c`, binary `c5vrx3.bin`). Upstream root is now **C5VRX-5**:
`transport.c` (pipeline), `rf.c` (RF/MODEM_DIAG), `gain.c`/`agc.c` (Direct
Gain V6, LEVEL model), `control.c` (UI, AFC, buttons), `menu*.c` (composite
menu raster), four BitScrambler decoders (`d32.bsasm` default, `u50p64`,
`p64`, `u85q`), binary `c5vrx5.bin`. C5VRX-3 is archived under `legacy/c5vrx3`.
The facts below are for C5VRX-5.

Build confirmed: unmodified upstream builds with ESP-IDF **v6.0.2** (this
host: native install, gdb/openocd skipped because they do not run on musl).
The pinned-PHY check passes (`libphy.a` SHA-256 `dbf33c41...` matches
`main/CMakeLists.txt`), so the filter/DC PHY internals are enabled.

## How IQ reaches PARLIO RX: through physical pads

**Yes, a pad is involved, eight of them.** `rf.c` routes the PHY's
`MODEM_DIAG` signals (ADC ultrafine lane, Q4/I4 bits) to eight GPIOs with
`esp_rom_gpio_connect_out_signal()`, configured `GPIO_MODE_INPUT_OUTPUT`;
PARLIO RX reads the same eight GPIOs through the input matrix
(`RF_IQ_GPIO_NUMS`, shared by rf.c and `transport.c prepare_rx()`). The ESP32-C5
GPIO matrix has no internal output-to-input path, so each IQ bit **drives a
physical pad at up to 40 MHz**, and anything on that pad loads it.

Upstream order (Q low..high, I low..high): `{1, 0, 25, 2, 27, 5, 3, 4}`.
On the SensairShuttle this collides with LCD CS (25), LCD power enable (5),
the I2C bus with 2.2 k pull-ups and the touch controller (2, 3), the speaker
amplifier enable (1) and a pin with 100 nF to ground (4). **Remap is mandatory.**

### SensairShuttle pad audit (schematic V1.0)

| GPIO | On the board | Usable for 40 MHz IQ? |
|---|---|---|
| 0 | BM_G2 (shuttle INT2) through an LBSS138 level shifter, 10 k pull-up. No 32 kHz crystal. | yes, shuttle board removed |
| 1 | PA_CTL: NS4150B amplifier enable through 10 k | **no**: must stay low (amp off) |
| 2 / 3 | I2C SDA/SCL, 2.2 k pull-ups, touch CST816T, shuttle, I2C header | no (touch) |
| 4 | EXT_IO1 on the 4-pin header **with C38 = 100 nF to GND** | **no** |
| 5 | PWR_CTRL: AO3401 high-side switch for LCD_3V3 / AUDIO_3V3 (active low) | no |
| 6 | Mic op-amp (LMV321) output through C7 4.7 uF, 56 k/8.2 k bias | **no**: would fight the op-amp while LCD_3V3 is on |
| 7 / 8 | PDM_P/N into a 3-pole RC filter (1 k + 4.7/2.2/1 nF) to the amplifier inputs | yes, amp disabled (≈1 k load each) |
| 9 / 10 | BM_SDO / BM_CS through a PCA9306 translator to the shuttle header (4.7 k pull-ups on the sensor side) | yes, shuttle board removed |
| 11 / 12 | UART0 TX/RX to the USB-C SBU1/SBU2 pins with ESD diodes | yes (light load) |
| 13 / 14 | USB D-/D+ (console) | no |
| 15..22 | in-package PSRAM / flash (N16R8) | no |
| 23..26 | LCD MOSI / SCLK / CS / DC | no |
| 27 | WS2812 header DIN only | yes |
| 28 | BOOT button (10 k pull-up), shuttle INT1 via level shifter | no (button) |

Schematic BOOT is **GPIO28** (the esp-bsp header says GPIO9, which is wrong for
this board revision; esp-board-manager and the user guide agree on 28).

**Chosen IQ pads: Q = {7, 8, 9, 11}, I = {0, 10, 27, 12}** (low..high; the
sign bits sit on the lightly loaded SBU pads 11 and 12). Requirements:
GPIO1 held low (amplifier off), shuttle sensor daughterboard **removed**
(otherwise the sensor can drive GPIO0/9 against the IQ outputs). 7 and 27 are
strapping pins; they are inputs during reset and only driven after boot, as
upstream already does with 25/2/27/3. The sampling-phase calibration that runs
at every boot must be checked on this board (pad loads differ from the XIAO).

## GDMA channels

The ESP32-C5 has one AHB GDMA group with **3 pairs**
(`GDMA_LL_AHB_PAIRS_PER_GROUP 3`, `esp_hal_dma/esp32c5/include/hal/ahb_dma_ll.h`).
Upstream uses PARLIO RX (one RX channel, the raw ring) and PARLIO TX (one TX
channel, which reads the **same** raw ring through the TX BitScrambler; see
`find_dma()`: peri_sel 9 = PARLIO). `esp_async_memcpy` takes a pair only for
the PSRAM capture experiment (console `J`).

LCD build: PARLIO RX (RX) + BitScrambler loopback (one TX + one RX, same pair,
required by the IDF loopback driver) + SPI2 for the LCD (TX). That is 2 RX and
2 TX channels out of 3 pairs, so it fits. PARLIO TX is not used.

## BitScrambler attach point

Upstream: **TX path**, `bitscrambler_new({.dir = BITSCRAMBLER_DIR_TX,
.attach_to = SOC_BITSCRAMBLER_ATTACH_PARL_IO})`. The PARLIO TX DMA chain points
at `s_raw_ring` (the RX ring), so TX replays the IQ that RX writes, paced by the
40 MHz TX clock; the BitScrambler turns each 16-bit IQ pair into a 16-bit
output (byte 0: 6-bit code, byte 1: the same code with two flag bits), which is
the [D,D] 20 MS/s composite at 40 MHz. The C5 has one TX and one RX
BitScrambler; the IDF loopback driver uses the **TX** instance attached to an
otherwise unused peripheral's DMA trigger (`bitscrambler_esp32c5.c`: GPSPI2,
UHCI, I2S0, AES, SHA, ADC, PARL_IO) with a GDMA TX+RX pair. In the LCD build the
TX BitScrambler is free (no PARLIO TX), so the unchanged program can run in
loopback (Option A). Attaching to the RX path (Option B) would put demodulated
bytes in the raw ring and starve the gain/AFC/calibration code of raw IQ.

## Memory map / SRAM budget (upstream XIAO build, IDF 6.0.2)

`idf.py size`: HP SRAM 285,682 of 320,928 bytes used (.data 145,440, .bss
71,624, IRAM .text 68,618), 35,246 left for heap; LP SRAM 15,040 of 16,384.
FINDINGS records the runtime picture on the XIAO without PSRAM: ~41 KB free
after `rf_start`, ~28 KB after `transport_start`, **~2 KB at the boot peak**
(menu splash chain ~18-22 KB in 384-byte chunks, held while the receiver tasks
start), ~17-20 KB free once running. Fixed hot-path buffers: `s_raw_ring` 32 KiB
(DMA), `s_live_tx_nodes`, `s_raster` (menu raster, ~95 KB static, DMA).

LCD build changes: no composite menu chain (the splash peak goes away), no
`s_live_tx_nodes`; the menu raster's sync/equalising/broad segments are not
needed (only the 56 x 1600 UI rows). Added: demod ring (same size as the part
of the raw ring it mirrors), LCD row blocks (ping-pong, internal DMA), decoder
state (~0.5 KB), one video task stack. Measured results: [LCD_PORT](LCD_PORT.md)
(CPU and memory) and [PROGRESS](PROGRESS.md).

## PSRAM use

Standard upstream image: `CONFIG_SPIRAM=n` (boards without PSRAM must boot).
Opt-in overlay `sdkconfig.psram.defaults`: quad, 80 MHz, `USE_CAPS_ALLOC`,
Wi-Fi `.bss` in PSRAM. Only cold buffers go there (`EXT_RAM_BSS_ATTR`: lab
profiles, diag trace, flight-log queue; console `J` sweep buffers). FINDINGS:
PSRAM writes at 40 MB/s starve PARLIO RX DMA, so the video path stays internal.
The SensairShuttle module is N16R8 (8 MB quad PSRAM, the same
ESP32-C5HR8 die as the XIAO) with **16 MB** flash (upstream config: 8 MB).

## Every hard-coded pin in upstream

| Where | Pins | LCD build |
|---|---|---|
| `rf.h RF_IQ_GPIO_NUMS` (MODEM_DIAG out + PARLIO RX in) | 1,0,25,2,27,5,3,4 | 7,8,9,11,0,10,27,12 |
| `transport.c s_dac_gpio` (PARLIO TX, 6-bit DAC) | 23,24,11,12,8,9 | none (no DAC) |
| `transport.c` Clock Pin D10 option | TX clock on 10, DAC bit 2 to 7 | disabled |
| `control.c BOOT_BUTTON` | 28 | 28 (same) |
| `hardware_experiments/fpga_iq/hwx.h` | 1,0,25,7,10,5,3,4 | not used |
| Board (new) | LCD 23/24/25/26, LCD power 5 (low = on), amp enable 1 (low), I2C 2/3, touch 0x2A | `main/board_sensairshuttle.h` |

## Upstream's removed flywheel, and why ours is different

FINDINGS "Sync flywheel removed" (2026-10-25) and PR #212/#218: upstream's
flywheel **regenerated sync pulses on the composite output** (comparator
observer on GPIO2/RMT, GPTimer alarms writing the DAC output enable) so a
goggle would see clean sync. It fought the goggle's own line PLL; ISR delays
up to 1.63 ms made it clamp at wrong times and roll the picture ("extreme
desyncs", poor range). The operator removed it.

The LCD decoder's flywheel is the display's own line PLL, as in a goggle: it
regenerates nothing and has no realtime deadline. It works on buffered samples
with absolute sample indices, so a stalled task only drops lines (the LCD
keeps their old pixels); it never mistimes them. Lessons kept: positions are
absolute sample counts, never timer reads; a lapped ring skips whole lines and
coasts; missing syncs never trigger corrective action on the RF side.

## LCD facts

ST7789P3 on the P183B001-V4-CTP module, 240 x 284, 4-wire SPI on SPI2
(MOSI 23, SCLK 24, CS 25, DC 26), no reset pin (software reset + power cycle
through GPIO5), no backlight control (backlight follows LCD_3V3).
esp-board-manager drives it with the ili9341 driver and a vendor init list
(SLPOUT, MADCTL 0x00, COLMOD 0x05, porch B2, gate B7 0x05, VCOM BB 0x21,
C0 0x2C, C2 0x01, C3 0x15, frame rate C6 0x0F, power D0, D6, gamma E0/E1, gate
position E4 0x23 0x00 0x00, INVON, DISPON), SPI mode 3 at 20 MHz, RGB order,
inversion on. No column/row gap is documented: the port makes the offsets a
console/NVS setting and checks them with a border test pattern.
Touch: CST816T at I2C 0x2A, no INT/RST lines, y mirrored relative to the panel.

## Demod path into RAM: decision

Option A (BitScrambler loopback, mem -> BS -> mem) is the plan: the program
runs unchanged, the raw ring keeps raw IQ for gain/AFC/calibration, and PARLIO
TX's GDMA channel and BitScrambler are free in the LCD build. The pacing
problem is solved by feeding the loopback per completed chunk of the RX ring
(GDMA descriptor progress, `in_dscr_bf0`), without resetting the BitScrambler
between chunks so its tracker state carries over. As built and measured on the board
(descriptor linking from RX write-backs, lag, AHB 48 MHz): [LCD_PORT](LCD_PORT.md).

Fallback if loopback cannot keep up: the CPU replays the decoder LUT
(`picture_sync.h picture_decode()`, the bit-exact software model of the TX
program) only over the samples the composite decoder needs. Cost estimate:
~20 cycles per pair over ~330 k pairs per field, too slow for every field
(~330 Mcycles/s at 50 fields/s), possible at reduced rate. Kept as plan B.
