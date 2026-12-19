/* C5VRX-LCD port: ESP-SensairShuttle v1.0 board definition (the one place
 * for this board's pins and LCD facts). Part of a derivative of C5VRX by
 * Twotoz and the C5VRX contributors; see docs/PORT_NOTES.md for the pad audit.
 * SPDX-License-Identifier: GPL-3.0-only
 *
 * Built with idf.py -DC5VRX_BOARD=sensairshuttle (defines C5VRX_BOARD_SENSAIRSHUTTLE). */
#pragma once

#define BOARD_NAME "ESP-SensairShuttle v1.0"

/* MODEM_DIAG -> pad -> PARLIO RX loopback, Q low..high, I low..high.
 * Pads chosen from the schematic (PORT_NOTES "SensairShuttle pad audit"):
 *   GPIO7/8  PDM_P/N into the speaker RC filter (amplifier kept off)
 *   GPIO9/10 shuttle SDO/CS through the PCA9306 (shuttle board removed)
 *   GPIO11/12 UART0 on the USB-C SBU pins (sign bits: lightest load)
 *   GPIO0    shuttle INT2 level shifter (no 32 kHz crystal; shuttle board removed)
 *   GPIO27   WS2812 header DIN
 * Not usable: 1 (amp enable), 2/3 (I2C, touch), 4 (100 nF to GND), 5 (LCD
 * power), 6 (mic op-amp output), 13/14 (USB), 15-22 (flash/PSRAM), 23-26
 * (LCD), 28 (BOOT). */
#define BOARD_IQ_GPIO_NUMS {7, 8, 9, 11, 0, 10, 27, 12}

/* No composite DAC on this board (operator decision 2026-12-19: LCD only). */
#define BOARD_NO_DAC 1

#define BOARD_BOOT_GPIO 28          /* BOOT button, active low, 10 k pull-up */
#define BOARD_AMP_EN_GPIO 1         /* NS4150B CTRL, active high: held low */

/* LCD: ST7789P3, P183B001-V4-CTP module, 240 x 284 portrait, SPI2. */
#define BOARD_LCD_MOSI_GPIO 23
#define BOARD_LCD_SCLK_GPIO 24
#define BOARD_LCD_CS_GPIO 25
#define BOARD_LCD_DC_GPIO 26
#define BOARD_LCD_PWR_GPIO 5        /* LCD_3V3 (and mic/audio 3V3) high-side switch, active LOW */
#define BOARD_LCD_NATIVE_W 240
#define BOARD_LCD_NATIVE_H 284
/* Landscape: the decoder's 284 x 240 picture. */
#define BOARD_LCD_W 284
#define BOARD_LCD_H 240

/* Touch: CST816T on the I2C bus, no INT/RST lines. */
#define BOARD_I2C_SDA_GPIO 2
#define BOARD_I2C_SCL_GPIO 3
#define BOARD_TOUCH_ADDR 0x2A
