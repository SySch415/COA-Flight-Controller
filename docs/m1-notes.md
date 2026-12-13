# M1 notes – Breadboard IMU data path

Closed 2026-12-13. Details and raw numbers: [m1-imu-task-plan.md](m1-imu-task-plan.md) (Results).

## Final numbers

NUCLEO-F722ZE @ 216 MHz, LSM6DSV320X on SPI1 at 6.75 MHz, dummy load running.

| # | Criterion | Result | Limit |
|---|---|---|---|
| 1 | Sample rate | 945.257 Hz, +0.025% vs 945.024 (FREQ_FINE −12), 1969 periods | ±0.2% |
| 2 | No dropped samples | 10 min, 567175 samples: 0 seq gaps, 0 t gaps | 0 |
| 3 | Jitter | 1.75 µs p-p | < 20 µs |
| 4 | Latency | INT1 → read end max 36.29 µs | < 200 µs |
| 5 | Load isolation | 2–4 pass with CPU never idle | pass |
| 6 | Timestamps | `t_us` + `seq` on every sample | — |
| 7 | Static | gyro max residual 0.0069 dps; std ≈ 0.07 dps (1 LSB); accel std ≈ 1 mg | M-2 < 0.05 dps |
| 8 | Host tooling | `stream.py`, `static_char.py`, `plot.py`, `vcd_timing.py` | — |

## What worked

- `InterruptExecutor` on the unused UART4 IRQ at P1 for `imu_task`; EXTI/DMA at P0. Wake latency 2.3–3.5 µs under load.
- `try_send` into the channel: the IMU task never waits on lower priorities.
- Timestamp gaps (Δt > 1.5 periods) catch missed INT1 edges that `seq` cannot.
- 1 Hz status packet with firmware fault counters; host fails the run on any increase.
- Analyzer timing pins (read start high during read, read end toggles) + `vcd_timing.py`.

## What broke

| Problem | Cause | Fix |
|---|---|---|
| ODR 946 Hz, not 960 | IMU internal oscillator (FREQ_FINE −12) | Expected rate from FREQ_FINE; use measured Δt, never 1/960 |
| 50 µs jitter every 3.5 s | defmt-RTT masks interrupts per log frame | Boot-only defmt; runtime data over UART |
| Accel z spikes (1-bit shift) | 65 µs DRDY pulse fell during an 85 µs read | SPI 1.69 → 6.75 MHz; read ends inside the pulse |
| IMU config fails, registers read 0x3F/0x7F/0xFF | Unpowered analyzer clipped on loads the bus | Power the analyzer first, unclip before unplugging |
| Flaky SWD errors | ST-LINK wedge | USB replug |
| Edges look simultaneous | Analyzer < 24 MS/s | Capture timing at ≥ 24 MS/s |

## Open

- One 14.9 ms gap in an early run; never reproduced.
- A 50 µs read delay also hid the bit shift; not explained.
- Cross-check MCU timestamps against the IMU's timestamp register.

## Carry forward

- **Rule:** the burst read must end before the DRDY pulse falls (now ~30 µs margin). Recheck on every SPI or read-size change.
- **PCB:** tie IMU SDx/SCx to GND (DS14623 Table 2). Runner chip → `STM32F722RE`.
- No interrupt masking > a few µs at thread priority.
