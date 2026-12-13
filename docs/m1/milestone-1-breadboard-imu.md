# Milestone 1 – Breadboard: IMU Data Path

Status: Locked (2026-11-07)
Phase: Breadboard + SITL

## Goal

Read the IMU on its data-ready interrupt at a fixed rate, timestamp every sample, stream it to a PC, and **prove the timing is deterministic** while lower-priority work is running.

There is no control, servos, baro, or flash logging yet. This milestone builds the foundation that everything else sits on.

## Hardware

| Item           | Part                   | Approx. cost | Notes                                                                                    |
| -------------- | ---------------------- | ------------ | ---------------------------------------------------------------------------------------- |
| MCU dev board  | ST NUCLEO-F722ZE       | ~$20         | Onboard ST-LINK; same core as the F722RET6                                               |
| IMU breakout   | ST STEVAL-MKI251A (×2) | ~$16 each    | LSM6DSV320X on a DIL24 adapter; decoupling caps included; all pins exposed. Buy a spare. |
| Logic analyzer | (have)                 | —            |                                                                                          |

## Logic analyzer setup

| Channel | Signal           | Used for                        |
| ------- | ---------------- | ------------------------------- |
| CH0     | IMU INT1         | Sample rate, latency reference  |
| CH1     | GPIO: read start | Jitter                          |
| CH2     | GPIO: read end   | Latency, ISR duration           |
| CH3     | SPI SCK          | Bus decode                      |
| CH4     | SPI MOSI         | Bus decode                      |
| CH5     | SPI MISO         | Bus decode                      |
| CH6     | SPI CS           | Bus decode, transaction framing |

- Timing measurements (criteria 1, 3, 4): use ≥ 24 MS/s. Wake latency is ~2 µs; at ≤ 1 MS/s INT1 and the read markers land in the same sample and look simultaneous.
- SPI decode: sample at 4× the SPI clock. Cheap 24 MS/s analyzers decode reliably up to ~6 MHz SPI, so decode at a lower SPI clock if needed and measure timing at the full clock.
- Long runs: use short analyzer captures (10–60 s) for timing. Use firmware sequence numbers for the 10-minute dropped-sample test (criterion 2).

## Software stack

- Embassy (`embassy-stm32`, `embassy-executor`, `embassy-time`, `embassy-sync`)
- `lsm6dsv320x-rs` (ST's Rust driver)
- `defmt` + `probe-rs` for debug output
- Host-side script (Python) to parse and plot the stream

## Repo structure (set up now; it pays off in SITL)

```
tvc-fc/
├── firmware/        # Embassy app, board-specific code
├── common/          # no_std crate: message/log formats, units, math
│                    #   (later: estimator + controller, runnable on host for SITL)
└── tools/           # host scripts: parse, plot, analyze
```

Rule: anything that does not touch hardware goes in `common/` and gets unit tests that run on the PC.

## Task layout

| Priority | Executor           | Work                                                                                                       |
| -------- | ------------------ | ---------------------------------------------------------------------------------------------------------- |
| Highest  | Interrupt executor | IMU INT1 → SPI read → timestamp → push to channel. Toggle GPIOs at read start and end.                     |
| Lowest   | Main executor      | Pull samples from the channel → stream to PC. Also runs a **dummy CPU-load task** to stress the scheduler. |

## IMU configuration

- Gyro: ±2000 dps
- Accel (low-g): ±16 g
- ODR: 960 Hz nominal (both). The real rate is set by the IMU's internal oscillator: ODR = 960 × (1 + 0.0013 × FREQ_FINE), FREQ_FINE = register 0x4F (signed, per chip). Breadboard unit: FREQ_FINE = −12 → 945.0 Hz. Firmware and GNC use measured Δt, never 1/960.
- Data-ready on INT1
- SPI: 6.75 MHz. The burst read must end before the 65 µs DRDY pulse falls; a read across that edge corrupts the later bytes
- The IMU gets its own SPI bus (SPI1). Later sensors and flash share a second bus.

## Success criteria

| #   | Criterion               | Pass condition                                                                                                                        |
| --- | ----------------------- | ------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | Sample rate             | Within ±0.2% of 960 × (1 + 0.0013 × FREQ_FINE), averaged over ≥ 1000 periods on the logic analyzer; FREQ_FINE read and logged at boot |
| 2   | No dropped samples      | Zero sequence-number gaps and zero timestamp gaps > 1.5 periods over a 10-minute run (a missed INT1 edge never increments `seq`)      |
| 3   | Jitter                  | Read-start GPIO period jitter < 20 µs peak-to-peak with the dummy load running                                                        |
| 4   | Latency                 | INT1 edge → sample in RAM < 200 µs                                                                                                    |
| 5   | Load isolation          | Criteria 2–4 still pass with the low-priority task at ~100% CPU                                                                       |
| 6   | Timestamps              | Every sample carries an MCU timestamp (µs) and a sequence number                                                                      |
| 7   | Static characterization | 60 s stationary capture → report gyro bias and noise per axis, compared against requirement M-2 (< 0.05 dps after calibration)        |
| 8   | Host tooling            | Script parses the stream and plots raw gyro/accel plus a timing histogram                                                             |

## Out of scope (later milestones)

- NOR flash logging and SD copy
- Barometer, GNSS, radio
- Attitude estimation and control
- Servos / gimbal

## Known risks

- **Breadboard SPI signal integrity:** long jumper wires cause corrupt reads at high clock speeds. Keep wires short and verify with the IMU's WHO_AM_I register and data sanity checks. The analyzer's SPI decode will show corrupt frames directly.
- **Unpowered logic analyzer:** with probes attached and no USB power it loads the bus and IMU config fails. Power it first; unclip before unplugging.
- **PCB:** tie IMU SDx/SCx to GND (DS14623 Table 2); the MKI251A leaves them floating.
- **Async learning curve:** expect the first week to go to Embassy setup, `'static` tasks, and sharing peripherals between tasks.
- **Scope creep:** do not add the baro or flash "while you're in there." Close this milestone first.

## Deliverables

- [ ] Repo with `firmware/`, `common/`, `tools/`
- [x] Logic analyzer captures for criteria 1, 3, 4, 5
- [x] 10-minute run log showing zero gaps
- [x] Static characterization results (bias and noise table)
- [x] Short notes file: what worked, what broke, measured numbers ([m1-notes.md](m1-notes.md))
