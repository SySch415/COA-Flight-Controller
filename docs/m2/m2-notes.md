# M2 notes – Breadboard NOR logging + barometer

In progress.

## Bring-up

### W25Q128JV (step 3a, 2026-12-13)

NUCLEO-F722ZE, SPI3 mode 0 at 6.75 MHz (54 MHz / 8). Adafruit 5643 VIN from Nucleo 3V3; breakout 3V3 pin unconnected.

| Read | Value | Meaning |
|---|---|---|
| JEDEC ID | EF 40 18 | W25Q128JV-IQ/JQ |
| SR1 | 0x00 | not busy, BP2–0 = 0 |
| SR2 | 0x02 | QE = 1, CMP = 0 |
| SR3 | 0x60 | drive 25 %, WPS = 0 |

QE = 1 is factory-fixed on IQ parts: /WP and /HOLD act as IO2/IO3, so write-protect and hold are disabled and their breakout wiring does not matter.

## Carry forward

- **PCB:** W25Q128JV output drive is 25 % (SR3 DRV1:DRV0 = 11, IQ factory default, DS §7.1.6). Fine at 6.75 MHz on the breadboard. If SPI3 runs faster on the PCB, check MISO edges on a scope; raise drive with a volatile SR3 write at boot only if needed.
