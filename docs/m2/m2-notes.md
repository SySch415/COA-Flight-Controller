# M2 notes – Breadboard NOR logging + barometer

In progress.

## Plan

| Step | Work | Status |
| ---- | ---- | ------ |
| 1 | Log format, `common/src/log.rs` | Done |
| 2 | BMP581 driver, `common/src/bmp581.rs` | Done (PR #6) |
| 3a | NOR bring-up: JEDEC ID, status registers | Done |
| 3b | NOR driver + erase/program/verify test (`nor-test`) | Done (PR #7) |
| 4a | Baro bring-up on SPI4: init + one read at boot | Done (SPI mode 3 required) |
| 4b | Baro task on P2 executor, DRDY + timestamp, rate measurement | In progress |
| 5 | Logger task, baro/IMU channels, erase/start/stop/dump commands | |
| 6 | Rust dump tool in `tools/` | |
| 7 | Test runs: 10-min log, power cut, flash full, M1 timing under load | |

## Bring-up

### W25Q128JV (step 3a, 2026-12-13)

NUCLEO-F722ZE, SPI3 mode 0 at 6.75 MHz (54 MHz / 8). Adafruit 5643 VIN from Nucleo 3V3; breakout 3V3 pin unconnected.

| Read     | Value    | Meaning             |
| -------- | -------- | ------------------- |
| JEDEC ID | EF 40 18 | W25Q128JV-IQ/JQ     |
| SR1      | 0x00     | not busy, BP2–0 = 0 |
| SR2      | 0x02     | QE = 1, CMP = 0     |
| SR3      | 0x60     | drive 25 %, WPS = 0 |

QE = 1 is factory-fixed on IQ parts: /WP and /HOLD act as IO2/IO3, so write-protect and hold are disabled and their breakout wiring does not matter.

### W25Q128JV (step 3b, 2026-12-14)

`cargo run --release --features nor-test`, sector 0x123000, one run. Times include the poll interval.

| Step         | Result  | Poll  | Typ / max (from DS: pg 65) |
| ------------ | ------- | ----- | -------------------------- |
| Sector erase | 62.4 ms | 1 ms  | 45 / 400 ms                |
| Page program | 732 µs  | 20 µs | 0.4 / 3 ms                 |
| Blank check  | PASS    |       |                            |
| Verify       | PASS    |       |                            |

## Carry forward

- **PCB:** W25Q128JV output drive is 25 % (SR3 DRV1:DRV0 = 11, IQ factory default, DS). Fine at 6.75 MHz on the breadboard. If SPI3 runs faster on the PCB, check MISO edges on a scope; raise drive with a volatile SR3 write at boot only if needed.
- **PCB:** F722RE has no SPI4. Baro moves from SPI4 (breadboard) to SPI2, with the stream UART off USART3. See bus allocation in `docs/measurement-requirements-and-components.md`. Only `board.rs` changes.
