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

Gap detection + logging jitter, 2026-12-10:
- Gap detection in `imu_task` (Δt > 1.5 × period from FREQ_FINE). 220 s steady state: 0 gaps. INT1 pull: one long gap (7.6 s) plus extra gaps from contact bounce on reconnect.
- `max dt` / `max read` spikes (+30–50 µs) every 3.5 s. Cause: defmt-rtt holds a critical section (all interrupts masked) per log frame; the 500.087 ms log loop re-aligns with an INT1 edge every 7 windows.
- Confirmed on the analyzer (12 MS/s, 10.17 s, 9610 samples; PB0 marked the two `info!` calls, analyzed with `tools/vcd_timing.py`):
  - Logs off: CH1 period 1.058 ms, jitter < 1 µs.
  - Logs on: marker 82–84 µs (two ~40 µs frames). CH1 period 1032.75–1083.25 µs → **50.5 µs p-p, fails criterion 3**. All 3 outliers (wake latency 27.7 µs; reads 112 and 133 µs) are 3.50 s apart and overlap a marker pulse.
  - INT1 itself: 1057.83–1058.00 µs. The IMU is clean; the jitter is ours.
- **Rule:** nothing at thread priority may mask interrupts for more than a few µs. Sample streaming cannot go through defmt/RTT; normal logging is limited to a short integer-only line at ≤ 1 Hz.

UART streaming + status packet, 2026-12-11:
- Samples (type 0x01) and a 1 Hz status packet (type 0x02) on USART3 at 921600 baud. defmt logs at boot only.
- 10-min run (`tools/stream.py --seconds 600`): 567173 samples, 945.263 Hz, 0 seq gaps, 0 t gaps, 0 decode errors; firmware timeouts, read errors, gaps, drops, tx errors all +0. **Criterion 2 passes.**
- One 14.9 ms gap (fw `gaps +1`, no seq gap) in an earlier run. Not reproduced; cause unknown.

Dummy CPU load, 2026-12-12:
- `load_task` (thread mode): busy 200 µs, yield, repeat. CPU never idles.
- 10-min `stream.py` run under load: 0 gaps, fw counters +0.
- Analyzer (10.7 s, 10110 INT1 edges): INT1 945.247 Hz (+0.024% vs 945.024 expected); read-start jitter 2.33 µs p-p; INT1 → read end max 88.79 µs; wake latency 2.25–3.88 µs (idle: 2.00–2.25); 0 outliers.
- **Criteria 1, 3, 4, 5 pass.** Load only proves preemption; it does not mask interrupts.

Accel z bit shift + static characterization, 2026-12-12:
- Symptom: 1–4/s single-sample accel z spikes (≈ 2035 → ≈ 3815 LSB). The last two burst bytes arrive shifted left one bit (F4 07 → E8 0E).
- Cause: the 65 µs DRDY pulse fell during the 85 µs read, always in bytes 11–12, just before accel z. Bits after that edge come out shifted. Accel y rarely shows it: its high byte is 0xFF.
- Fix: SPI 1.6875 → 6.75 MHz (`Speed::Medium`). Read 28–33 µs, ends ≥ 29.8 µs before INT1 falls. **Rule: the burst read must end inside the DRDY pulse.**
- Not the cause: SPI mode, pin slew, `drdy_xl` routing (worse), floating SDx/SCx. A 50 µs read delay also hid it; not understood, not used.
- Analyzer (24 MS/s, 2.08 s, 1969 INT1 edges, load on): 945.257 Hz (+0.025%); jitter 1.75 µs p-p; INT1 → read end max 36.29 µs; wake latency 2.33–3.54 µs; 0 outliers. **Criteria 1, 3, 4, 5 pass.**
- Static, 10 min (`tools/static_char.py`, 10 s cal, 5 s windows), 0 spikes:

  | Axis | Gyro bias (dps) | Gyro std (dps) | Max residual (dps) | Accel std (mg) |
  |---|---|---|---|---|
  | x | 0.101 | 0.072 | 0.0036 | 0.99 |
  | y | −0.203 | 0.074 | 0.0069 | 0.94 |
  | z | −0.375 | 0.066 | 0.0039 | 1.25 |

  **Criterion 7 passes; M-2 (< 0.05 dps) passes.**
