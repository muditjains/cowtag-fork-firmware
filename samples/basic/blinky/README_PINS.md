# Board Pin Instructions

This file is a quick wiring reference for the current firmware in this project.

## Board

- MCU board: `Seeed XIAO nRF54L15`
- Project: `samples/basic/blinky` (customized for BLE + IMU + SD logging)

## Current Firmware Mode

- GNSS parser is not implemented in current firmware (`src/main.c`).
- `uart21` is disabled.
- SD-over-SPI (`spibb0` + `sdhc0`) is enabled in overlay.
- SD logging feature is enabled in `src/main.c`.

Current config comes from:
- `boards/xiao_nrf54l15_nrf54l15_cpuapp.overlay`

## SD Wiring (Active)

SPI mapping used by board config:
- `D8` = `SCK`
- `D9` = `MISO`
- `D10` = `MOSI`
- `D6` = `CS`

Wire table (XIAO -> SD module):
- `3V3` -> `VCC` (or `5V` only if your exact SD breakout has regulator/level shifting and supports it)
- `GND` -> `GND`
- `D8` -> `SCK`
- `D9` -> `MISO`
- `D10` -> `MOSI`
- `D6` -> `CS`

## GNSS Reference (Currently Inactive)

If you re-enable GNSS later on `uart21`, use:
- `D6` = UART21 TX
- `D7` = UART21 RX

This conflicts with SD `CS` on `D6`, so SD and this GNSS mapping cannot be active at the same time.

## XIAO Digital Pin Map (from board connector DTS)

- `D0`  -> `gpio1.4`
- `D1`  -> `gpio1.5`
- `D2`  -> `gpio1.6`
- `D3`  -> `gpio1.7`
- `D4`  -> `gpio1.10`
- `D5`  -> `gpio1.11`
- `D6`  -> `gpio2.8`
- `D7`  -> `gpio2.7`
- `D8`  -> `gpio2.1`
- `D9`  -> `gpio2.4`
- `D10` -> `gpio2.2`

## Notes

- Keep all grounds common.
- SD and GNSS both want `D6`, so treat them as mutually exclusive unless pin mapping is changed.
