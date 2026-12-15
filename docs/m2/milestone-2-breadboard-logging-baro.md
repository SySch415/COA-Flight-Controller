# Milestone 2 – Breadboard: NOR Logging + Barometer

Status: Locked (2026-11-07)
Phase: Breadboard + SITL
Prerequisite: Milestone 1 closed

## Goal

Log every IMU sample and baro sample to NOR flash in the binary record format, dump the log to a PC, and prove that logging has zero effect on the Milestone 1 timing numbers.

There is no SD card, landing detection, GNSS, radio, or estimation yet.

## Hardware (in addition to Milestone 1)

| Item      | Part                               | Approx. cost | Notes        |
| --------- | ---------------------------------- | ------------ | ------------ |
| NOR flash | Adafruit 5643 (W25Q128JVSQ, 16 MB) | ~$5          | SPI only     |
| Barometer | Adafruit 6407 (BMP581)             | ~$17         | Use SPI mode |

Bus plan:

- SPI1: IMU only (unchanged from M1)
- SPI3: NOR flash (DMA1 streams 0/2 RX, 5/7 TX)
- SPI4: baro (DMA2 stream 0 RX, stream 1 TX)
- USART3 RX (PD9): commands

SPI2 is not usable: its DMA is fixed to DMA1 streams 3/4, and USART3 TX (the M1 stream) can only use streams 3 or 4.

## Log format (lives in `common/`)

- **File header:** format version, firmware version, sample rates, sensor config, calibration values.
- **Records:** fixed size, each with a type byte, sequence number, MCU timestamp (µs), payload, and CRC.
  - IMU record ≈ 24 B: type (1) + seq (4) + timestamp (4) + 6 × i16 raw (12) + pad (1) + CRC-16 (2)
  - Baro record ≈ 16 B: raw pressure + temperature
  - Event record: arm, start, stop, errors, flash-full
- Records are packed into 256 B flash pages. A record never crosses a page boundary; the unused tail stays 0xFF. Type 0xFF is invalid.
- The host dump tool is written in Rust and uses the same `common` crate. Firmware and tool then share one format definition, so they can't drift apart. Python stays for plotting only.

### Storage budget

IMU 945 Hz (measured, M1) × 24 B ≈ 22.7 KB/s, plus baro 50 Hz × 16 B ≈ 0.8 KB/s, gives ≈ 23.5 KB/s.
16 MiB / 23.5 KB/s ≈ **11.9 minutes** at full rate. That covers the 10-minute test, but not long pad holds. Pad-rate logging gets solved in a later milestone.

## NOR flash rules (from requirements L-1, L-9)

- **Pre-erase before logging starts.** An explicit `erase` command runs in an idle/PAD state. The logger never issues an erase command.
- **Program sequentially only.** Page-program into already-erased flash.
- **Find the end of the log** at boot by scanning for the first erased (0xFF) page. No separate index that can get out of sync. A partly programmed page is skipped, never reprogrammed.
- **After any reset** logging stays stopped until an explicit `start`.
- **Flash full:** stop logging, write an event record if there's room, and set a flag. Never wrap around.
- **Bus use:** send the page-program command, then release the bus while the chip is busy. Poll its status in separate short transactions, so the bus is never held for the full program time.

Check the W25Q128 datasheet for page-program time (typ. well under 1 ms, max a few ms) and erase times (seconds to minutes for large regions).

## Task layout

| Priority | Executor           | Work                                                                                                                   |
| -------- | ------------------ | ---------------------------------------------------------------------------------------------------------------------- |
| Highest  | Interrupt executor | IMU data path, **unchanged from M1**                                                                                   |
| Medium   | Interrupt executor | Baro at 50 Hz (data-ready interrupt), P2 executor → push to channel                                                    |
| Lowest   | Main executor      | Logger: drain channels → build records → fill page buffer → program NOR. Command handler: erase / start / stop / dump. |

The channels between tasks must be sized so that a worst-case page-program stall never overflows them. Measure this; don't assume it.

## Barometer

- BMP581 config: normal mode, 50 Hz output rate, data-ready interrupt, MCU timestamp per sample; oversampling and IIR filter chosen to balance noise against lag. Write down the choice and the reason.
- **Write Rust driver** on the `embedded-hal(-async)` interfaces. Keep it hardware-independent so it can be unit-tested on the host with a mock SPI (e.g. `embedded-hal-mock`).

## Success criteria

| #   | Criterion             | Pass condition                                                                                                        |
| --- | --------------------- | --------------------------------------------------------------------------------------------------------------------- |
| 1   | M1 regression         | M1 criteria 1–5 still pass with baro and logging running                                                              |
| 2   | Complete log          | 10-minute full-rate run dumped log has zero IMU and baro sequence gaps                                                |
| 3   | Integrity             | 100% of records pass CRC on dump                                                                                      |
| 4   | Queue headroom        | Report logger channel high-water mark; it must never overflow, with 50% headroom                                      |
| 5   | No in-flight erase    | SPI decode of a logging run shows zero erase commands                                                                 |
| 6   | Power-cut recovery    | Cut power mid-log; ≤ 1 page lost; a record is accepted only if CRC passes, `seq` = previous + 1, and `t_us` increases |
| 7   | Flash full            | Fill the flash completely → logging stops cleanly, flag is set, no wraparound                                         |
| 8   | Baro rate             | Measured rate within M-7 (20–100 Hz); zero baro seq/timestamp gaps                                                    |
| 9   | Baro characterization | 60 s static capture → noise in Pa and m, compared against requirement M-7                                             |
| 10  | Driver tests          | BMP581 driver unit tests pass on the host                                                                             |
| 11  | Dump tooling          | Rust dump tool → CSV → Python plots of IMU, baro, and timing                                                          |

## Out of scope (later milestones)

- microSD copy after landing
- Flight state machine and landing detection
- Pad-rate logging / ring buffer before launch
- GNSS, radio, estimation, control, servos

## Known risks

- **Bus sharing and priority inversion:** if the baro (medium priority) shares a bus with the flash (lowest priority), the baro can get stuck waiting for a flash transaction. Use separate buses if possible. Otherwise keep every flash transaction short and bounded, and measure the worst-case wait.
- **Format changes:** the log format will change. The version field in the header and a dump tool that rejects unknown versions prevent silent misparsing.
- **Breadboard wiring:** two more SPI devices means more wires. Re-check SPI decode for corrupt frames after adding each device.
- **Scope creep:** the SD copy is tempting once the logger works. Leave it for M3.

## Deliverables

- [x] Log format spec + implementation in `common/`, with host unit tests
- [x] BMP581 Rust driver with host unit tests
- [ ] Logger + erase/start/stop/dump commands in firmware
- [ ] Rust dump tool in `tools/`
- [ ] 10-minute log + gap/CRC report
- [ ] Power-cut and flash-full test results
- [ ] Updated M1 timing captures under full load
- [ ] Notes file: measured numbers, what broke, format decisions
