# TVC Flight Controller – Measurement Requirements & Component Decisions

Status: Draft v0.1 (2026-11-07). These are starting targets and should be refined once airframe mass, burn time, and servo specs are known.

## 1. Purpose of measurement

The flight controller needs to know three things:

1. Which way the rocket is pointing (attitude)
2. How fast it is rotating (angular rate)
3. What flight phase it is in (pad, boost, coast, apogee, descent, landed)

Every requirement below should trace back to one of these.

## 2. Measurement requirements

| ID   | Requirement                     | Target                                            | Rationale                                                                 |
| ---- | ------------------------------- | ------------------------------------------------- | ------------------------------------------------------------------------- |
| M-1  | Gyro range                      | ≥ ±1000 dps (±2000 preferred)                     | A saturated gyro corrupts the attitude estimate during off-nominal events |
| M-2  | Gyro bias after pad calibration | < 0.05 dps                                        | 0.1 dps over ~5 s of flight ≈ 0.5° of attitude error                      |
| M-3  | Gyro internal sample rate       | ≥ 1 kHz with the sensor's low-pass filter enabled | Prevents aliasing; the control loop runs slower                           |
| M-4  | Accel range (flight)            | ±16 g                                             | G-motor thrust is typically 3–8 g                                         |
| M-5  | Accel range (shock)             | ≥ ±100 g (optional)                               | Ejection and landing logging                                              |
| M-6  | IMU-to-body alignment           | Known to < 0.5°                                   | Misalignment adds directly to attitude error                              |
| M-7  | Barometer rate                  | 20–100 Hz                                         | Apogee detection                                                          |
| M-8  | Control loop rate               | 100–500 Hz                                        | Rocket dynamics are a few Hz; servo bandwidth ~10–20 Hz                   |
| M-9  | Sensor-to-actuator latency      | < 5–10 ms, bounded jitter                         | Latency erodes phase margin                                               |
| M-10 | Sample timing                   | Data-ready interrupt + timestamp on every sample  | Needed for deterministic control and post-flight analysis                 |
| M-11 | Logging                         | Raw sensor data at full control rate              | Required for system ID before LQR                                         |
| M-12 | Battery voltage/current         | Measured continuously                             | Detects servo-induced brownouts                                           |
| M-13 | Gimbal position                 | Measured at least on the bench and in HITL        | Separates actuator problems from controller problems                      |

### Key constraints to remember

- **The accelerometer does not measure tilt during boost.** It measures thrust plus drag, not gravity. Attitude in powered flight comes from gyro integration alone. Align to gravity on the pad only.
- **Calibrate gyro bias on the pad**, immediately before launch, not on the bench.
- **Characterize vibration** (motor and servo) before tuning filters or the controller.

## 3. Component decisions

| Component         | Part                            | Decision                                    | Reason                                                                                                                   |
| ----------------- | ------------------------------- | ------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------ |
| IMU               | ST LSM6DSV320X                  | **Keep**                                    | ±4000 dps gyro, ±16 g + ±320 g accel, FIFO, temp sensor, official Rust driver                                            |
| Vibration accel   | ST IIS3DWB                      | **Bench/test only**                         | Redundant with the IMU for flight; useful for measuring the vibration spectrum                                           |
| Barometer         | Bosch BMP280                    | **Replace (PCB rev)** with BMP390 or BMP581 | Lower noise for similar cost                                                                                             |
| GNSS              | Quectel LG290P                  | **Replace** with a u-blox M10-class module  | 4 g dynamic limit, RTK needs a base station, ~300 mW, expensive; GNSS is only for recovery                               |
| Flight log        | MXIC MX35LF (SPI NAND)          | **Replace** with SPI NOR (e.g. W25Q128/256) | NAND needs bad-block management / FTL, with no mature Rust solution                                                      |
| Removable storage | GCT microSD socket              | **Optional**, post-flight convenience only  | Write stalls and shock risk make it a poor primary flight log                                                            |
| Radio             | NiceRF LoRa1121F33 2W (2.4 GHz) | **Replace** with 915 MHz SX1262 (~100 mW)   | 2 W is above the Part 15 1 W limit (a ham license would be needed), draws large current bursts, and range is unnecessary |
| Main MCU          | STM32F722RET6                   | **Keep (primary)**                          | Enough compute for EKF + LQR; Embassy support; keep GNC math in f32                                                      |
| Main MCU alt      | STM32H743                       | **Hold**                                    | Only if RAM or peripherals run out; cache/DMA complexity                                                                 |
| Co-processor      | ESP32-P4                        | **Drop for now**                            | No Wi-Fi/BLE; partial Rust support; a second firmware image isn't justified                                              |

### Bus allocation (draft, 2026-12-14)

F722RE (LQFP64): SPI1–3 only (SPI4/5 pins are on ports E/F/H), I2C1–3, USART1/2/3/6, UART4/5.

| Bus              | Device(s)                                 | Reason                                                                   |
| ---------------- | ----------------------------------------- | ------------------------------------------------------------------------ |
| SPI1             | IMU only                                  | ~30 µs DRDY margin (M1)                                                  |
| SPI2             | Baro only                                 | Medium priority; needs DMA1 S3/S4, so the stream UART must not be USART3 |
| SPI3             | NOR + radio (SX1262), shared              | Both lowest priority: no priority inversion                              |
| I2C1             | Magnetometer (optional, pad heading only) | Slow, small transfers                                                    |
| USART1 or USART6 | Stream / telemetry                        | DMA2, frees DMA1 S3/S4 for SPI2                                          |
| Other USART      | GNSS                                      | DMA ring buffer                                                          |

- No spare SPI. Next device: baro to I2C, or NOR to QUADSPI (pins on RE unverified).
- microSD in SDMMC 4-bit mode collides with the NOR pins (SDMMC1 = PC8–12, PD2); use SPI mode on SPI3.
- EXTI budget: IMU line 12, radio DIO1 + BUSY, baro INT. Lines 5–9 and 10–15 share a vector each.
- Fallback: F722VE (LQFP100) adds SPI4 on port E (PE11–14 or PE2/4/5/6), same pins as the breadboard baro.

## 4. Flight software platform

Decision (2026-11): **Rust + Embassy**, no RTOS. Zephyr was considered and dropped: its Rust bindings are minimal and drivers/scheduler would stay in C.

Preemption comes from multiple Embassy executors at different interrupt priorities:

| Priority | Executor               | Work                                                                                        |
| -------- | ---------------------- | ------------------------------------------------------------------------------------------- |
| Highest  | Interrupt executor     | IMU data-ready → estimator → controller → servo command. Short, deterministic, no slow I/O. |
| Medium   | Interrupt executor     | Baro, GNSS parsing, flight state machine                                                    |
| Lowest   | Thread (main) executor | NOR logging, telemetry, post-landing SD copy, buzzer/LEDs                                   |

Data flows downward through lock-free channels; the control path never waits on flash. GNC math stays in `f32` (the F722 FPU is single-precision).

## 5. Missing items to add

- [ ] Servo power supply (BEC) sized for stall current, separate from logic power
- [ ] Battery voltage divider + current sense
- [ ] Pyro channels: MOSFETs, continuity sense, physical arming switch
- [ ] Gimbal angle feedback (potentiometer or feedback servos), at least for bench/HITL
- [ ] Buzzer + status LEDs for pad state
- [ ] Servo selection (bandwidth, deadband, torque)

## 6. Open questions

- Airframe mass, burn time, and peak thrust for the chosen G motor
- Target attitude accuracy during boost (drives M-2 and M-6)
- Gimbal travel (±5° assumed)
- Deployment method: motor ejection or FC-commanded pyro
