# Milestone 3 – Breadboard: Control Path

Status: Draft (2026-12-30)
Phase: Breadboard + bench rig
Prerequisite: Milestone 2 closed
Roadmap: [roadmap.md](../roadmap.md). Contributes the attitude pipeline, reused as the ESKF nominal state for the landing.

## Goal

Close the loop from IMU sample to servo command on the breadboard: clean IMU data, an attitude estimate, a servo output with a defined safe state, and a gimbal on a bench rig. Measure the latency and rate of the whole path against M-8 and M-9, and log every step so the M2 tooling can check it.

There is no SD card, radio, pyro, launch/apogee detection, or controller tuning on real dynamics yet.

## Hardware (in addition to Milestone 2)

| Item               | Part                                       | Notes                                                                 |
| ------------------ | ------------------------------------------ | --------------------------------------------------------------------- |
| Servos (2 + spare) | Blue Bird BMS-A12H (HV digital)            | See servo specs below; check H (horizontal) mount fits the gimbal     |
| Gimbal             | 3D printed, 2 axes                         | ±5° travel assumed (open question in the requirements doc)            |
| Servo supply       | Bench supply or BEC, own rail              | Sized for stall current; common ground with the Nucleo, never its 5 V |
| Gimbal angle       | Potentiometer per axis, or feedback servos | M-13: measured on the bench; read with the ADC                        |

BMS-A12H, from servodatabase only (no official datasheet found; confirm on the bench): 333 Hz frame (3 ms), 1100–1900 µs, ~3.7 kg·cm and 0.12 s/60° at 6 V, ~4.6 kg·cm and 0.09 s/60° at 8.4 V. Voltage range not listed (range width 4.8 V suggests ~3.6–8.4 V): read it from the label or seller before sizing the servo rail; 6 V is safe meanwhile. Deadband unknown: measure on the rig. Behavior with no signal is not documented: power it with no pulses and push the horn (holds or limp), then check whether the first pulse makes it jump.

Servo PWM pins follow the PCB: SERVO1 = PB10 (pin 28), SERVO2 = PB11 (pin 29), both on **TIM2** (checked in `stm32-metapac` 21.0.0, STM32F722RE, and the DS pinout):

| Pin  | Timer channel  | Other functions on the pin              |
| ---- | -------------- | --------------------------------------- |
| PB10 | TIM2_CH3 (AF1) | SPI2_SCK, USART3_TX, I2C2_SCL           |
| PB11 | TIM2_CH4 (AF1) | USART3_RX, I2C2_SDA                     |

One timer: both axes share the counter, so with compare preload on, both new commands take effect at the same update event. TIM2 is 32-bit on APB1 (108 MHz timer clock): 1 MHz tick, period 3003 for 333 Hz, 1 µs pulse resolution. The embassy time driver is `time-driver-any` and picks TIM12 today (M2 notes); in step 3 pin it to `time-driver-tim12` so an embassy update can never take TIM2. The breadboard uses the same pins on the Nucleo: PB10 = CN10-32, PB11 = CN10-34 (UM1974).

## Steps

| Step | Work                                                                                                                                |
| ---- | ----------------------------------------------------------------------------------------------------------------------------------- |
| 1    | IMU bit slip (M2 carry-forward): `SpikeDetector` + `LONG_READS`/`SPIKES` counters in the IMU task (done); root cause deferred to M4 |
| 2    | Attitude estimator in `common/`: strapdown quaternion integration + pad alignment (see Estimator), host-tested on M2 CSVs          |
| 3    | Servo PWM output: safe state at power-up, on fault, after watchdog reset; IWDG enabled                                              |
| 4    | Control task: estimator + controller stub + servo command on the IMU path; latency and CPU time measured                            |
| 5    | State machine skeleton: Idle → Pad (gyro bias, gravity alignment) → Armed → Boost (bench command) → Safe; servos move only in Boost |
| 6    | Log format v2: attitude, servo command, and state records; `coa-dump` and `plot_log.py` updated                                     |
| 7    | Gimbal bench rig: commanded vs measured angle, step response, deadband                                                              |
| 8    | Test runs                                                                                                                           |

## Estimator

Strapdown, no Kalman filter: during the burn nothing measures attitude (accel reads thrust + drag, not gravity; no mag; GNSS on the next PCB revision gives position and velocity, not attitude, and is too slow and late for the burn), so a filter would only run its prediction step. The landing needs a full ESKF on descent (roadmap, Estimation by phase); this strapdown is its nominal propagation.

| Phase        | Input                       | Work                                                                       |
| ------------ | --------------------------- | -------------------------------------------------------------------------- |
| Pad (still)  | gyro + accel, averaged      | `align`: gyro bias (3 axes) and tilt from gravity (2 axes); heading unused |
| Armed onward | gyro only, bias subtracted  | `propagate(gyro, dt)`: quaternion update per IMU sample (945 Hz)           |

- State: quaternion + gyro bias, laid out like an error-state filter, so a measurement update can be added later without touching `propagate`.
- Accel gate: accel feeds the estimator only in Pad; the state machine enforces it, not the estimator.
- No magnetometer in the fusion. If the PCB gets one, log it raw first and judge from flight data.
- Error budget is set by IMU-to-body alignment (M-6), scale factor, and clean samples, not by the filter (one 18 dps bit-slip spike adds ~0.02°): 0.05 dps bias gives ~0.15° over a 3 s boost, but ~1° over the ~20 s G8ST burn (roadmap, open question 6).
- Vertical channel (baro + accel, linear KF) is M5; it can be written early in `common/` and host-tested on M2 CSVs, but is not an M3 criterion.

## Task layout

| Priority | Executor           | Work                                                                                       |
| -------- | ------------------ | ------------------------------------------------------------------------------------------ |
| Highest  | Interrupt executor | IMU read → estimator update → controller → servo compare registers. No waits, no flash I/O |
| Medium   | Interrupt executor | Baro, state machine                                                                        |
| Lowest   | Main executor      | Logger, commands, status stream                                                            |

The estimator runs on every IMU sample (945 Hz). The servo update rate is set by the servo frame (≥ 333 Hz); the controller output is written to the timer compare registers, which take effect at the next PWM period. Writing a compare register never blocks.

## Safe state

| When                                             | Servo output                                  | State |
| ------------------------------------------------ | --------------------------------------------- | ----- |
| Power-up, before init                            | Pins low (no pulses)                          | —     |
| After init, Idle/Pad/Armed                       | Neutral pulse (gimbal centered)               | Idle  |
| Fault (IMU timeout, estimator NaN, task overrun) | Neutral pulse, controller off                 | Safe  |
| Watchdog reset                                   | Same as power-up; reset cause logged in START | Idle  |

"No pulses" vs "neutral" at power-up: lock this after the BMS-A12H no-signal bench check (above).

## Success criteria

| #   | Criterion        | Pass condition                                                                                                            |
| --- | ---------------- | ------------------------------------------------------------------------------------------------------------------------- |
| 1   | IMU integrity    | Spike detector and counters in the IMU task; root cause and the 0-spike run move to M4 (PCB)                              |
| 2   | Estimator, host  | Unit tests on synthetic rotations exact to f32 precision; on M2 static CSVs, drift after bias cal within M-2 (< 0.05 dps) |
| 3   | Estimator, bench | Board fixed to a rectangular box, turned onto each face and back: at every rest, gyro-integrated attitude matches the accelerometer gravity direction within ±2°; back on the start face, closure error within ±2° |
| 4   | CPU budget       | Estimator + controller time on target measured; IMU path still passes all M1 limits with it running                       |
| 5   | Latency          | INT1 → compare-register write (marker pin) < 100 µs max over a 60 s capture; INT1 → next PWM rising edge ≤ 1 servo frame + 100 µs (≤ 3.1 ms at 333 Hz), measured per axis |
| 6   | Loop rate        | Control update rate within M-8 (100–500 Hz) and steady over a 10-min run                                                  |
| 7   | Safe state       | Analyzer shows the defined output at power-up, after an injected fault, and after an IWDG reset                           |
| 8   | State machine    | Every transition by command logged as an event; servos never leave neutral outside Boost; any reset returns to Idle       |
| 9   | Gimbal (M-13)    | Commanded vs measured angle: step response, deadband, and full-travel time recorded per axis                              |
| 10  | Logging          | Log v2 records every estimator output and servo command; M2 criteria 2–5 still pass                                       |
| 11  | Tooling          | `coa-dump` checks v2 and rejects v1 cleanly; plots of attitude, servo command, and gimbal angle                           |

## Out of scope (later milestones)

- PCB bring-up, SD dump, SX1262 radio, pyro channel and arming (M4)
- Launch, burnout, and apogee detection; recovery deployment; first flights (M5)
- Controller gains on real vehicle dynamics (need mass properties and system ID from flight data)
- Baro in the estimator (vertical channel, M5)

## Known risks

- **Bit slip deferred:** 1 spike per ~220k samples on the breadboard. Reads start on time (`t_us` in `full2`) and the shift lands on varying bytes, which points to breadboard signal integrity rather than the M1 DRDY timing. Not chased on the breadboard; checked on the PCB in M4.

- **Servo current on the breadboard:** stall and step currents can brown out the logic. Separate supply, common ground at one point, and watch the NOR for torn pages (M2).
- **IMU path budget:** the estimator adds f32 math to the highest-priority task. Measure the time before adding the controller; the read must still end inside the DRDY pulse.
- **Servo deadband and slew:** cheap servos hide small commands and lag large ones. Measure on the rig before designing the controller around them.
- **Format v2:** M2 dump images stay readable only through the version check; keep v1 test images for the tool.

## Deliverables

- [x] Bit-slip detector and counters (root cause deferred to M4)
- [ ] Attitude estimator in `common/`, with host tests on synthetic and M2 data
- [ ] Servo PWM driver with documented safe state and IWDG
- [ ] Control task and state machine skeleton on target
- [ ] Log format v2 + updated `coa-dump` and `plot_log.py`
- [ ] Gimbal bench rig with angle feedback and step-response data
- [ ] Notes file: measured numbers, what broke, design decisions

## Before the PCB order (not M3, but blocks M4)

- NOR stress test with and without decoupling (M2 carry-forward)
- PCB pin map: servo PWM on PB10 + PB11 (TIM2_CH3/CH4, pins 28/29); PC9 freed (SDMMC1_D1); keep SPI2_SCK and I2C2 off PB10/PB11; servo rail sized for the BMS-A12H voltage (confirm range; 6 V safe), pyro MOSFETs with continuity sense and hardware arm switch, INT1 on an input-capture pin, SDMMC1 clear of the NOR
- Log capacity vs the flight profile (~11.5 min at full rate)
- Stream, commands, and dump over USB OTG (CDC-ACM) on the PCB, M4: 8 MHz HSE crystal gives the 48 MHz from the existing PLL (`HseMode::Oscillator` instead of `Bypass`); OTG IRQ below the IMU priorities and M1 timing re-measured with USB active; check the VBUS/battery power path; keep UART TX/RX test pads (USART1/6) as a bring-up fallback
