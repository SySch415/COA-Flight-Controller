# M1 – High-priority IMU task plan

Status: In progress (2026-12-10). Covers Milestone 1 criteria 1, 3, 4, 6; groundwork for 2 and 5.

## Goal
Each INT1 data-ready pulse wakes a high-priority task that reads one sample, timestamps it, and hands it to the low-priority side without ever blocking on it.

## Data path
```
IMU INT1 ──► PF12 (EXTI12) ──wakes──► imu_task  [InterruptExecutor on UART4 IRQ, P1]
                                       │ PF13 high  (read start)
                                       │ t_us = Instant::now()
                                       │ 14-byte burst read 0x20–0x2D: temp, gyro, accel
                                       │ PF14 toggle (read end)
                                       │ try_send(ImuSample) ──► Channel (64 deep)
                                       ▼
                                     consumer  [thread executor, lowest]
                                       └ 1 Hz summary: rate, drops, max read time
```

## Pins (NUCLEO-F722ZE, UM1974 Table 18)
| Signal | MCU | Header | Analyzer |
|---|---|---|---|
| IMU INT1 | PF12 | CN7-20 (D8) | CH0 |
| Read start | PF13 | CN10-2 (D7) | CH1 |
| Read end | PF14 | CN10-8 (D4) | CH2 |

## Pieces
1. `board.rs`: `ExtiInput` on PF12, timing outputs PF13/PF14 (low at boot), EXTI15_10 binding. PF13 is high during the read; PF14 toggles at each read end so every edge is visible at any analyzer sample rate.
2. `InterruptExecutor` on the unused UART4 interrupt at priority P1. EXTI and DMA IRQs stay at P0 (embassy default), so the task's own I/O is never queued behind its executor.
3. `imu.rs`: single 14-byte burst read starting at `0x20` (command `0xA0`), little-endian `i16`s. 15 bytes on the wire (command + 14) ≈ 71 µs at 1.69 MHz SPI; /16 (6.75 MHz, ≈ 18 µs) once breadboard signal integrity is checked.
4. `common`: `ImuSample` gains `temp: i16`; `seq` and `t_us` filled per sample.
5. `main`: remove the polled sample loop; SYSCLK check runs once at boot.

## Decisions
- **Drop detection uses timestamps, not just `seq`.** A missed INT1 edge never increments `seq`. Firmware counts a miss when Δt > 1.5 sample periods; the host checks Δt too. Later: cross-check with the IMU's own timestamp register.
- **`try_send`, never `send().await`.** A full channel drops the sample and increments a counter; the high-priority task never waits on the low-priority side.
- **Temperature is logged every sample.** Gyro bias drifts with temperature (MEMS mechanics, package stress, analog offsets); needed for calibration and drift analysis. Costs 2 bytes / ~9 µs.
- **Timestamp is taken when the task wakes**, not at the INT1 edge. The difference (wake latency) is measured on the analyzer (CH0 rise → next CH2 edge) for criterion 4.

## Verification
- Log: ~960 samples/s, 0 drops, max read time.
- Analyzer: INT1 960 Hz ±1%; CH0 rise → next CH2 edge = wake latency; CH1 period jitter < 20 µs; CH1 rise → CH2 edge = read duration.
- Not in this plan: 100% CPU dummy load (criterion 5), PC streaming (criterion 8).

## Results
Pieces 1–2 (empty task body, no SPI), 2026-12-10:
- INT1 rate 960 Hz (log, 500 ms windows), 0 timeouts.
- INT1 pulled from PF12: rate → 0, timeouts +~100 per 500 ms; recovers on reconnect.
- Wake latency (CH0 rise → next CH2 edge): min 2.00 µs, max 2.25 µs → 0.25 µs jitter. Main loop logging over RTT at 2 Hz during capture.
- Analyzer sample rate must be ≥ 24 MS/s; lower rates hide the µs-scale edges.

Pieces 3–5 (burst read in task, polled loop removed), 2026-12-10:
- Data sane: temp 23.5 °C, gyro bias (2, −2, −6) LSB, |a| ≈ 992 mg → burst offsets correct.
- Read time (task wake → read end, `Instant`): max 83–85 µs. Wire time is 71.1 µs (15 B at 1.6875 MHz); Analyzer breakdown: CS low 80 µs = 5.0 µs CS→first SCK (DMA/SPI setup) + ~70 µs clocking (no gaps between bytes) + 4.9 µs last SCK→CS high (DMA-complete IRQ → executor wake → cleanup). ~10 µs fixed overhead per read, independent of SPI clock.
- INT1 → read end ≈ 87 µs, inside the 200 µs budget (criterion 4).
- 0 timeouts, 0 read errors.
- **ODR is 946 Hz, not 960.** seq/t over 256 s ≈ 946–947 Hz; analyzer agrees. FREQ_FINE (0x4F) = −12 → expected 945.0 Hz: the IMU's internal oscillator, not a firmware or MCU clock fault. Criterion 1 reworded to the FREQ_FINE-corrected rate. Drop detection and GNC must use 1/ODR_expected or measured Δt, never 1/960.
