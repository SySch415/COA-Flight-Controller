# M2 notes – Breadboard NOR logging + barometer

Closed 2026-12-30. Details below; step 7 under [Test runs](#test-runs-step-7-2026-12-30).

## Final numbers

NUCLEO-F722ZE @ 216 MHz, LSM6DSV320X on SPI1, W25Q128JV on SPI3, BMP581 on SPI4, all at 6.75 MHz. Logging run: `full2.bin`, 691.7 s, flash full.

| #   | Criterion        | Result                                                                                                        | Limit                    |
| --- | ---------------- | ------------------------------------------------------------------------------------------------------------- | ------------------------ |
| 1   | M1 regression    | 945.245 Hz (+0.023 %), jitter 6.46 µs p-p, INT1 → read end max 36.79 µs, 70.8 s capture. See Open: bit slip | M1 limits                |
| 2   | Complete log     | 653796 IMU / 34678 baro, 0 seq gaps, IMU dt 1054–1062 µs                                                      | 0 gaps, ≥ 10 min         |
| 3   | Integrity        | 0 CRC failures, 0 torn, 0 holes                                                                               | 100 %                    |
| 4   | Queue headroom   | hwm 1/64 IMU, 1/8 baro, 0 drops                                                                               | ≤ 50 %                   |
| 5   | No erase         | 0 erase opcodes in 6389 decoded page programs (addresses contiguous)                                        | 0                        |
| 6   | Power-cut        | `cutAB` s1: 0 gaps, 0 torn; loss ≤ the RAM page by design                                                     | ≤ 1 page                 |
| 7   | Flash full       | `full, page 65536`, blank tail 0, no wraparound                                                               | stops cleanly            |
| 8   | Baro rate        | 50.1 Hz, Δt 19924–19967 µs, 0 gaps                                                                            | 20–100 Hz                |
| 9   | Baro noise       | 0.19 Pa = 1.7 cm per sample; 0.6 cm at 1 s                                                                    | informative              |
| 10  | Driver tests     | BMP581 host tests pass                                                                                        | pass                     |
| 11  | Dump tooling     | `coa-dump` → CSV → `plot_log.py` ([full2_s1.png](full2_s1.png))                                               | —                        |

## What broke

| Problem                                    | Cause                                                       | Fix / status                                             |
| ------------------------------------------ | ----------------------------------------------------------- | -------------------------------------------------------- |
| Torn pages (prefix kept, rest 0xFF)        | Likely NOR supply: breakout has no decoupling               | 100 nF + 10 µF added; clean rerun, rate test still open  |
| Dump lost ~47 % of pages                   | USB link on the PC front port                               | Dump through the hub                                     |
| IMU single-sample spikes (1-bit shift)     | Unknown; likely breadboard signal integrity (see bit slip)  | Detector added in M3; checked on the PCB in M4           |
| Stalls / slow wakes from timer alarms      | embassy-time alarm ISR + `schedule_wake` critical sections   | One deadline per loop, phase-locked logger (4b, 5a)      |

## Open

- IMU bit slip, ~1 per 220k samples (cause unknown, see correction below), and one ~3 ms IMU stall (`full.bin`).
- Torn-page rate with and without the caps (stress test) before the PCB order.
- Details and the rest: [Carry forward](#carry-forward).

## Plan

| Step | Work                                                                                                                                 | Status                     |
| ---- | ------------------------------------------------------------------------------------------------------------------------------------ | -------------------------- |
| 1    | Log format, `common/src/log.rs`                                                                                                      | Done                       |
| 2    | BMP581 driver, `common/src/bmp581.rs`                                                                                                | Done (PR #6)               |
| 3a   | NOR bring-up: JEDEC ID, status registers                                                                                             | Done                       |
| 3b   | NOR driver + erase/program/verify test (`nor-test`)                                                                                  | Done (PR #7)               |
| 4a   | Baro bring-up on SPI4: init + one read at boot                                                                                       | Done (SPI mode 3 required) |
| 4b   | Baro task on P2 executor, DRDY + timestamp, rate measurement                                                                         | Done (PR #8)               |
| 5a   | `BaroSample`, `QueueStats`; IMU (64) and baro (8) channels in `logger.rs`; IMU tap + baro send; drain task counting seq gaps         | Done (timing pass)         |
| 5b1  | End-of-log binary search (`log::Search`, `logger::find_end`)                                                                         | Done                       |
| 5b2  | Header contents (git hash via `build.rs`, IMU/baro config read back); boot state from header + end                                   | Done                       |
| 5b3  | Logger: records → page buffer → NOR page program; NOR polled on IMU arrivals, no `Timer` loop                                        | Done                       |
| 5b4  | Log events: START (arg = reset flags), 1 Hz `Status` record; flash-full event dropped (end page shows it)                            | Done                       |
| 5c1  | Commands on USART3 RX: erase (writes header last) / start; logging stopped after any reset                                           | Done                       |
| 5c2  | Commands: stop / dump                                                                                                                | Done                       |
| 5d   | Runtime counters (drops, high-water marks, seq gaps) in the UART status frame + `tools/stream.py`; hwm per status period (`swap(0)`) | Done                       |
| 6    | Rust dump tool in `tools/`                                                                                                           | Done                       |
| 7    | Test runs: 10-min log, power cut, flash full, M1 timing under load                                                                   | Done                       |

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

### BMP581 (step 4a, 2026-12-14)

SPI4 (PE12/13/14, CS PE11, INT PE4) at 6.75 MHz. Init passes (confirms R/W bit = 1 for read, INT_STATUS = POR after soft reset); 97,315 Pa at boot.

Needs **SPI mode 3**. Embassy async SPI leaves SPE = 0 between transfers, so SCK is undriven; the breakout pull-up holds it high (IDR bit 12 = 1 with the MCU pull-down on). The BMP581 picks mode 0/3 from SCK at CS fall, so with mode 0 configured it chose mode 3 and never drove MISO: `ChipId(0xFF)`.

### BMP581 task (step 4b, 2026-12-15)

`baro_task` on the P2 executor (UART5), spawned only if init passes. Analyzer, 60 s captures, D4 = baro INT, D3 = baro CS, D6 = IMU INT1, D7 = PF13.

| Baro          | Result                                                         |
| ------------- | -------------------------------------------------------------- |
| Rate          | 50.14 Hz (period 19,937–19,947 µs), no gaps (criterion 8 rate) |
| INT pulse     | 128.6 µs                                                       |
| INT → CS fall | median 4.71 µs, p99 17.08 µs, max 23.04 µs (IMU preemption)    |
| CS low (read) | ~6–10 µs                                                       |

IMU regression (slow wake = INT1 → read start > 4 µs):

| Build                                | Slow wakes | Wake latency | Jitter p-p | INT1 → read end max |
| ------------------------------------ | ---------- | ------------ | ---------- | ------------------- |
| M1                                   | —          | 2.3–3.5 µs   | 1.75 µs    | 36.29 µs            |
| Baro off, 61 s                       | 0          | 1.12–3.67 µs | 2.46 µs    | 36.21 µs            |
| Baro on, all baro IRQs at P0, 11.7 s | 11         | 2.25–5.50 µs | 5.21 µs    | 37.79 µs            |
| Baro IRQs at P2, 60.5 s              | 7          | 2.21–5.67 µs | 6.08 µs    | 38.50 µs            |
| + one deadline per loop, 61 s        | 5          | 2.12–5.67 µs | 6.21 µs    | 38.58 µs            |

All M1 criteria still pass (criterion 1). Causes, found by binning slow wakes by time since the last baro INT:

1. **Same-priority IRQs.** Baro EXTI4 and DMA2 S0/S1 defaulted to P0, same as the IMU EXTI; slow wakes clustered 16–20 µs after baro INT (end of read). Fixed: those IRQs at P2.
2. **Stale timer alarms.** Every embassy-time deadline fires its alarm even after the future is dropped, and the time-driver ISR (TIM12) and `schedule_wake` run in a critical section that masks all IRQs. The 2 ms read timeout gave a cluster ~2 ms after baro INT. Reduced: one `with_deadline` per loop shared by the INT wait and the read. Confirmed by changing `INT_TIMEOUT` 60 → 70 ms: the cluster moved from ~175 µs to ~10,180 µs after baro INT, as predicted (deadline minus 3 baro periods).

Residual (accepted for M2): ~5 slow wakes/min, +1–2 µs, from the 60 ms deadline alarm landing within ~2 µs before INT1. Plus ~1–2 per capture outside any cluster, unexplained. The IMU's own 5 ms timeout alarms are phase-locked to INT1 (~254 µs before an edge) and never collide.

### Timer-alarm load (step 5a, 2026-12-17)

What embassy-time alarms cost the IMU wake, before the logger adds its own. `--features timer-load`: a thread-executor task arms 200 µs alarms and toggles PF15 (D5) on each. Free-running: `Timer::after_micros`, drifting against INT1. Phase-locked: `Timer::at`, only between 100 µs after an IMU wake and 100 µs before the next INT1. Baro task running. ~60 s captures, `vcd_timing.py --offset D5 --offset-edge both --max-latency 4.0`.

| Run                          | Slow wakes > 4 µs | Wake latency | Jitter p-p | INT1 → read end max |
| ---------------------------- | ----------------- | ------------ | ---------- | ------------------- |
| 4b final (no load)           | 5 / 61 s          | 2.12–5.67 µs | 6.21 µs    | 38.58 µs            |
| Phase-locked, ~4.7k alarms/s | 12 / 62.3 s       | 2.21–6.54 µs | 6.62 µs    | 38.71 µs            |
| Free-running, ~4.9k alarms/s | 76 / 61.7 s       | 2.12–6.29 µs | 7.04 µs    | 39.25 µs            |

Free-running slow wakes by time since the last PF15 toggle:

| Since toggle | Slow / all wakes | Cause                                                                 |
| ------------ | ---------------- | --------------------------------------------------------------------- |
| 0–10 µs      | 36 / 4,688       | INT1 lands while the task re-arms (`schedule_wake` critical section)  |
| 190–210 µs   | 29 / 3,845       | INT1 lands as the next alarm fires (time-driver ISR critical section) |
| other        | 11 / ~50,000     |                                                                       |

Each alarm has two collision windows: arming and firing. Count scales with alarms that drift against INT1; the max doesn't (~6.5 µs in both runs, one critical section). All M1 limits pass (jitter < 20 µs, INT1 → read end < 200 µs).

Open: phase-locked had 3 of its 12 slow wakes (incl. the 6.54 µs max) among 34 wakes where the last toggle came ~30 µs late (120–130 µs before INT1). Cause unknown; one run.

### Channels + drain task (step 5a, 2026-12-18)

`logger::Queue<T, N>` (channel + `QueueStats`): IMU 64, baro 8. `imu_task` and `baro_task` `try_push`; `logger_task` (thread mode) awaits IMU with a 5 ms timeout and drains baro with `try_receive`. Default build, 60.9 s capture, `--offset D4 --max-latency 4.0`.

| Build               | Slow wakes > 4 µs | Wake latency | Jitter p-p | INT1 → read end max |
| ------------------- | ----------------- | ------------ | ---------- | ------------------- |
| 4b final            | 5 / 61 s          | 2.12–5.67 µs | 6.21 µs    | 38.58 µs            |
| 5a channels + drain | 9 / 60.9 s        | 2.42–5.71 µs | 5.54 µs    | 38.75 µs            |

Baro: 3,055 INT pulses, period 19,940.71–19,950.71 µs, no gaps. All M1 limits pass.

6 of 9 slow wakes at 161–177 µs after baro INT: the known 4b cluster (60 ms baro deadline alarm), not new code. None within 0–40 µs after baro INT, so the baro `try_push` critical sections don't show. No cluster tied to the logger's receive or timeout (phase-locked to INT1). 3 scattered, matching 4b's unexplained background. 9 vs 5 is within run-to-run spread for ~5/min; one capture each.

Drops, high-water marks and seq gaps not yet visible: step 5d.

### Logger counters in the status frame (step 5d, 2026-12-19)

Status frame 9 → 15 × u32: `log_{imu,baro}_{drops,hwm,gaps}`. Drops and gaps cumulative since boot (host diffs them; survives a lost frame); hwm reset each period with `swap(0)` (a max can't be diffed). `stream.py` fails the run on any drop or gap increase and keeps a run max of hwm, printed as `period (run max/depth)`. Depths hard-coded in `stream.py` (`LOG_DEPTH`).

Hardware, default build, `stream.py` ~65 s:

| Counter           | IMU (64) | Baro (8) |
| ----------------- | -------- | -------- |
| Drops             | +0       | +0       |
| Gaps              | +0       | +0       |
| hwm, every period | 1        | 1        |

61,295 samples, 945.299 Hz, dt 1055–1060 µs, max read 33–35 µs; all other counters +0.

hwm 1 is the floor: measured right after a successful send, and the drain empties the queue before the next arrival. 0 would mean no sends that period. Baseline for 5b: the logger never erases (NOR rules), so the stall to size for is a page program: 0.31 ms SPI transfer + 0.73 ms measured (3b) / 3 ms DS max BUSY ≈ 1–4 IMU samples. Criterion 4 allows hwm ≤ 32.

### Logger design (step 5b, 2026-12-19)

- **Program flow / buffering:** superseded in 5b3 (below): bounded `wait_ready` before each program instead of a per-arrival SR1 poll and a hold slot.
- **End of log:** binary search for the first erased data page, ≤ 16 page reads (~5 ms). A torn page counts as used and is skipped. Can't see holes; erase-before-log keeps the log monotonic.
- **Header:** written last by `erase`, as a completion marker; an interrupted erase leaves no valid header. `fw_version` = git short hash (`build.rs`). IMU/baro config read back from the sensors. No calibration values in M2 (raw data logged; spec lists them).
- **Boot state:** valid header + end < pages → ready; end = pages → full; header erased, corrupt, other version, or config ≠ current → needs erase. No append across a config change. A config read-back failure leaves logging unavailable (no header built, boot continues).
- **Boot read-back (2026-12-19):** IMU CTRL1/2/6/8 = `09 09 0C 03`; baro OSR/ODR/DSP_CONFIG/DSP_IIR = `60 BD 03 00` (DSP_CONFIG `03` is the reset value, bits not decoded). First boot on the breadboard chip: needs erase (Blank).
- **Order:** minimal erase/start commands (5c1) before the page writer, so 5b3 can be tested without a bench erase-at-boot (which would break the power-cut test).

### Interrupt priorities (2026-12-20)

Rule: an IRQ's priority matches the task it wakes. Embassy sets every DMA IRQ to P0 by default; NOR and stream TX had kept it.

| Priority | IRQs                                                                       |
| -------- | -------------------------------------------------------------------------- |
| P0       | IMU: EXTI15_10, DMA2 S2/S3                                                 |
| P1       | IMU executor (UART4)                                                       |
| P2       | Baro: EXTI4, DMA2 S0/S1; baro executor (UART5)                             |
| P3       | NOR SPI3 DMA1 S0/S5, stream TX DMA1 S3, cmd RX (USART3, DMA1 S1, step 5c1) |

Capture after the change (61.2 s, `--offset D4`): wake 2.33–6.04 µs, 6 slow wakes (4 in the 160–180 µs baro-deadline cluster, 2 background), INT1 → read end max 36.46 µs. No regression. Background outliers unchanged, so stream TX at P0 is unlikely to be their cause. NOR change gets its real test under page programs (5b3).

## Commands (step 5c1, 2026-12-20)

- **Path:** PC → ST-LINK VCP → USART3 RX (PD9), ring-buffered DMA (DMA1 stream 1, req 4). `cmd_task` deframes and sends a `Command` on a channel; `logger_task` owns `nor`, header and `LogState` and executes. One owner per peripheral, no mutex.
- **Frame:** same as the stream: `COBS(type + body + CRC16) + 0x00`. One type byte per command, no body. CRC so line noise can't trigger an erase.
- **erase:** allowed when not logging and the header is `Some`. Chip erase (tCE 40 s typ / 200 s max, DS), non-blocking: `logger_task` keeps draining; `busy()` checked on IMU arrivals every 100 ms against `Instant::now()` (a blocking wait would fill the IMU queue in ~68 ms), 250 s deadline → `NeedsErase`. Then header → page 0, `wait_ready` (≤ 3 ms), `boot_state` → `Ready { end: 1 }`, else `NeedsErase`. Chip erase, not erase-to-end: `find_end` can't see data beyond a hole (the 3b data at page 4656).
- **start:** allowed only from `Ready`; state → logging from `end`. Writing comes in 5b3.
- **Replies:** in the 1 Hz status frame (log state, end page, last command + result); `stream_task` keeps sole ownership of TX.
- **Host:** `stream.py --send erase|start`. One process owns the port. Confirm prompt for erase on the host only.
- **Steps:** a) `common` command frame + tests; b) USART3 split, RX ring buffer, `cmd_task`; c) `logger_task` takes over `nor`/header/state, erase + start; d) status fields; e) `stream.py --send`; f) hardware check (erase, reboot → `Ready { end: 1 }`, start).
- **Status:** a–f done. Hardware (2026-12-20, `printf` frames): start before erase rejected; erase ~40 s, 0 IMU/baro drops during it; second erase while erasing rejected; start → `Logging`.
- **d) status fields (2026-12-28):** `log_state` u8, `log_page` u32, `cmd_count` u8 (wraps), `last_cmd` u8, `last_result` u8 (none/pending/ok/rejected/error) appended; body 61 → 69 B. `logger_task` publishes to atomics every pass. `stream.py` prints `log: <state>, page N, cmd #n <cmd> -> <result>`. Hardware: erase pending → ok, start ok, repeat start rejected.
- **e) `stream.py --send erase|start` (2026-12-28):** sends once on the first status frame after warm-up; prints `CMD #n <cmd> -> <result> (log <state>)` on change; `NO REPLY` (exit 1) if `cmd_count` doesn't move in 3 s. Erase asks for confirmation (`--yes` skips). Hardware: erase rejected while logging (by design, no stop until 5c2; RESET returns to ready), accepted from ready → pending, 0 gaps/drops.
- **Probe-induced gaps (2026-12-28):** with probe-rs attached, 2 late IMU reads in ~200 s (805 µs; 1.86 ms, one DRDY edge lost) plus one on probe-rs exit (core halt). 5 min without probe, erase + start included: 283,577 samples, 0 gaps, max dt 1060 µs. Timing and acceptance runs are done without a probe attached.
- **Reboot for checks:** `probe-rs run --preverify` (skips flashing if unchanged) or RESET with no probe attached. RESET under `probe-rs attach` leaves the core halted (reset vector catch); USB replug clears it.

## Page writer (step 5b3, 2026-12-28)

- **Flow:** each drained sample → `Record::from_imu` / `from_baro` → `log::Page::push`. Page full → `flush`: `wait_ready` (≤ 5 ms, normally one SR1 read) → `page_program` → clear → next page; `PAGE_CNT` → `Full`; any NOR error → `Unavailable`. `buf` cleared on start. A page fills in ~10.6 ms vs ≤ 3 ms tPP (DS), so the wait only waits on a failing chip. No hold slot: one pass can drain several baro samples, one slot can't cover that.
- **Budget:** 10 IMU (24 B) + 1 baro (16 B) fill a page exactly. ~95 pages/s ≈ 23 KB/s, so 16 MiB holds **~12 min**.
- **Lost on reset:** the RAM page, ≤ 10.6 ms. Accepted.
- **Hardware (2026-12-28, no probe):** 66 s run: page climbs ~94.5/s, `log_imu_hwm` 1, `log_baro_hwm` 1, 0 drops. RESET → boot end 6265 (last status frame 6239, ~0.27 s earlier). A later run filled the chip → `Full`.
- **Single late read:** 1 firmware gap (~800 µs late, no lost edge) in the status window of the start command. Not reproduced on repeated starts; treated as background.
- **Capture while logging (61.8 s, D5 = NOR CS PD2):** wake 2.42–6.00 µs, INT1 → read end max 37.12 µs, 0 INT1 edges without a read; worst case unchanged vs the priority capture. Slow wakes (> 4.0 µs) 6 → 143: 120 of them at 630–660 µs after a NOR CS edge, i.e. the first IMU wake after each page program (2 % of those wakes vs ~0.1 % elsewhere), almost all 4.04–4.12 µs (1–3 analyzer samples over). All 7 wakes > 5 µs are in the known baro-deadline cluster (D4 +160 µs). Cause open: I-cache refill after the flush code path (the I-cache is on, `main.rs`), or rail sag from program current on the breadboard.

## Log events and status records (step 5b4, 2026-12-28)

- **Scope change:** no flash-full event (no page left to hold it; the dump sees end = `PAGE_CNT`) and no NOR error event (can't be written to the failing chip). Sensor errors go in the 1 Hz `Status` record instead of separate events. STOP comes with the stop command (5c2).
- **START:** `Event { seq, t_us, EVENT_START, arg }`, first record of each session, written after `start` sets `Logging`. `seq`/`t_us` from the last IMU sample (0 if none yet). `arg` = RCC_CSR bits 25–31 (BOR, PIN, POR, SFT, IWDG, WWDG, LPWR), read once at boot and cleared with RMVF; embassy never clears them. Needs the `unstable-pac` feature on `embassy-stm32`.
- **Status record:** every 1 s while logging: last IMU `seq` and die temp, `t_us`, IMU timeouts/read errors, baro read errors + INT timeouts, logger queue drops, per-second queue hwm. `flash_errors` stays 0 (a NOR error ends logging). ~0.2 % of the log.
- **hwm ownership:** `stats.hwm` is reset by `swap(0)`, so it can have only one reader. `logger_task` swaps it once per second in every state and publishes `LOG_IMU_HWM` / `LOG_BARO_HWM`; the stream status frame reads those.
- **Header mismatch after reflash:** `fw_version` is part of the header, so every new build boots in `NeedsErase(Mismatch)` and needs an erase before logging. Intended: one log, one build.
- **Hardware (2026-12-28):** RESET → ready; stream hwm updates in every state. Record contents checked in the 5c2 dump below.

## Stop and dump (step 5c2, 2026-12-28)

- **Stop:** from `Logging` only. Logs STOP, programs the partial page (tail stays 0xFF), then `Ready { end }`; `Full` if that was the last page.
- **Dump:** from `Ready`, `Full`, or `NeedsErase` after a header mismatch (`Reason::Mismatch { end }`), so a log from an older build can be dumped after a reflash. `Dumping { next, end }` reads one page per logger pass when the `DUMP` channel has room, then sends `End` and returns to the previous state. `stop` aborts it.
- **Transport:** `DUMP` carries raw `(page, [u8; 256])`, no framing. The stream task sends `PAGE` (0x03) / `DUMP_END` (0x04) frames and drops samples while dumping. Both ends run in thread mode, so the channel uses a no-op lock: no interrupt masking while 260 B items are copied. `frame_len` now counts COBS code bytes past 254 (page frame 266 B).
- **Host:** `stream.py --dump FILE` writes the page image only if pages 0..end all arrived, and waits for the status showing the result.
- **Hardware:** stop at page 3413; dump 3413 pages at 334 pages/s (UART limit ~346), 0 missing, all fw counters +0, hwm 1. Mismatch dump of the previous build's log (20392 pages) also complete.
- **Image check (scratch script):** `run.bin`: header CRC ok, 0 record CRC errors, 0 IMU/baro seq gaps, START on page 1, STOP on the last page, STOP seq − START seq = IMU record count (34029), 945.2 Hz / 50.1 Hz, 36 Status records 1 s apart. `old.bin`: two sessions (RESET then `start`), the second appended right after the last programmed page.

## Dump tool (step 6, 2026-12-29)

`cargo run -p coa-dump -- log.bin [-o dir]` (`tools/dump/`, uses `common::log`). Exit 0 pass, 1 log check failed, 2 tool error.

- **Checks:** sessions split on START. Per session: IMU and baro `seq` +1 and `t_us` increasing; first IMU = START seq + 1, STOP seq = last IMU; no holes; a torn page only as the last page of a session without STOP (crit 6); baro 20–100 Hz (crit 8). Records outside a session fail.
- **CSV:** `header.csv`, `sN_{imu,baro,status,events}.csv`. Raw values, `t_us` unwrapped to u64. Written even on FAIL.
- **Results:** `run.bin` PASS (1 session, stopped). `old.bin` PASS (2 sessions, no STOP). Edited copies of `run.bin`: flipped bit → torn + 9 IMU missing, FAIL; erased page → hole, FAIL; cut mid-log, with or without a torn last page → PASS; truncated file or bad header → exit 2.

## Test runs (step 7, 2026-12-30)

- **Power cut, first try (`cut.bin`):** FAIL. 3 torn pages in the last 3 s before the USB unplug (pages 11726, 11754, 11891), each a page program cut short: first N bytes correct, rest still 0xFF. 2 IMU gaps and 1 baro gap from the records lost on them. Re-dump byte-identical, so the fault is in the flash, not the read path. Cause not found (cable/board touched before the cut).
- **Power cut, clean (`cutAB.bin` s1, crit 6):** PASS. Cable pulled at the PC end, hands off. 121006 IMU / 6420 baro, 0 gaps, 0 torn. Loss not measurable from the UART recording: it ends ~93 ms before the log (data pins break before VBUS, ST-LINK buffering), so the bound is by design: the unwritten RAM page, ≤ 10 IMU records.
- **Disturbance test (`cutAB.bin` s2):** USB cable wiggle at 30–40 s, breadboard tap at 60–70 s, then `stop`. PASS, 0 torn. The `cut.bin` tears did not reproduce.
- **Dump link:** one dump via the PC front port lost ~47 % of pages (COBS/CRC errors); the same image dumped clean through the hub after replugging both ends.
- **Baro noise (crit 9, s1):** 128 s static, 22.4 °C, 97231 Pa (1 Pa ≈ 8.9 cm), config `60 BD 03 00`. Per-sample noise (diff std / √2) 0.19 Pa = 1.7 cm; 1 s mean 0.07 Pa = 0.6 cm. Raw std 1.8 Pa is room drift (−0.047 Pa/s).
- **Full flash, first try (`full.bin`):** FAIL. Started at uptime ~65 min. Torn page 1 (first program after `start`, bytes 0–55 kept, same fingerprint as `cut.bin`), 8 IMU lost. One IMU stall at 680 s: dt 3979 + 253 µs = 4 periods for 2 seq steps, so 2 samples lost to merged DRDY edges (fw `gaps +1`, seq can't see it). Analyzer capture began 6 s after `start`, so page 1 was not on it.
- **NOR decoupling:** the breakout has no SMD caps. Added 100 nF ceramic + 10 µF electrolytic across its 3V3/GND. Likely cause of the torn pages (a prefix kept at a random byte fits the NOR dropping out mid-program; a CS glitch mid-byte would cancel the program → holes, none seen). Not proven: at ~1 tear per 100k pages a clean 65k-page run is ~50 % likely either way.
- **Full flash, rerun (`full2.bin`, crit 1–5, 7, 8):** PASS. 691.7 s, 653796 IMU / 34678 baro, 0 gaps, 0 torn, IMU dt 1054–1062 µs over the whole log. Status: `full, page 65536`, hwm 1/64 and 1/8, all fw counters +0. Stream had 1 COBS error (8 samples, link only; fw `log_*` counters +0).
- **Analyzer (`full2`, 70.8 s from before `start`, crit 1 and 5):** 945.245 Hz, wake 2.12–6.21 µs, jitter 6.46 µs p-p, INT1 → read end max 36.79 µs; 7 slow wakes, 6 in the known 160–170 µs baro-deadline cluster. SPI3: 6389 page programs, all 260 B, addresses +0x100 from page 1, 0 erase opcodes. `full.bin` capture (62.6 s) the same: 5930 programs, 0 erases.
- **`t_us` wrap (`full.bin`, `full2.bin`):** crossed 2³² inside the session (`full.bin` at seq 4059887), `t_bad` 0, CSV unwrapped.
- **Plots (crit 11):** `python3 tools/plot_log.py csv_dir [-s N] [--out png]`: gyro, accel, baro height + Pa, IMU and baro Δt histograms. `full2` s1: [full2_s1.png](full2_s1.png). Baro height −1.7 m over the run = room pressure +17 Pa.
- **IMU bit slip (found in the plot):** 3 single-sample spikes in `full2` (111.0, 412.6, 503.1 s, e.g. az 1.86 g, gz −18 dps). The bytes from mid-burst on match the neighbour sample shifted left 1 bit: the M1 bug (DRDY pulse falls during the read, see m1-notes). Normal reads end ≤ 36.8 µs after INT1, inside the 65 µs pulse, so these reads started ~30–45 µs late; the 60–70 s captures never caught one (max wake 6.2 µs). **Correction (2027-01-01):** wrong. `dt` at all three spikes is 1058 µs, so the reads started on time, and the shift starts at a different byte each time (gz, az, ax). Not the M1 DRDY timing; likely breadboard signal integrity (unconfirmed). ~1 per 220k samples. `read_errors` 0 and log CRCs pass: built from data that was already wrong.

## Carry forward

- **PCB:** W25Q128JV output drive is 25 % (SR3 DRV1:DRV0 = 11, IQ factory default, DS). Fine at 6.75 MHz on the breadboard. If SPI3 runs faster on the PCB, check MISO edges on a scope; raise drive with a volatile SR3 write at boot only if needed.
- **PCB:** F722RE has no SPI4. Baro moves from SPI4 (breadboard) to SPI2, with the stream UART off USART3. See bus allocation in `docs/measurement-requirements-and-components.md`. Only `board.rs` changes.
- **PCB:** BMP581 SPI mode 3 if SCK has a pull-up (see 4a).
- **IMU wake-latency budget:** set a budget (e.g. wake < 10 µs, < 1 slow wake/s over 4 µs) and re-run the IMU regression capture + slow-wake binning at every milestone exit and whenever a task is added.
- **Timeouts and critical sections:** every deadline in a task not phase-locked to the IMU adds a random-phase alarm that masks all IRQs. Collision rate grows with alarms/s, and the masked time grows with timer-queue length. `CriticalSectionRawMutex` channels mask too. Keep deadlines per loop minimal (step 5 logger/commands) and re-measure. Measured in step 5a: free-running 200 µs alarms give ~6× the slow wakes of phase-locked ones at the same rate, same max. Logger: poll NOR status on IMU sample arrival and check deadlines against `Instant::now()`, not a `Timer` poll loop.
- **Low-priority supervisor (revisit):** non-IMU tasks wait without per-wait timeouts; a low-priority task checks their progress (e.g. `WAKE` counters) and flags stalls. Removes their timer alarms entirely; needs a decision on how it fits the every-wait-has-a-timeout rule. Step 5a: it would cut slow-wake count, not the max (only BASEPRI does that), so it's a structure decision, not a timing need.
- **Lost DRDY edges:** `seq` counts reads, so a merged INT1 edge never shows as a seq gap; only the firmware dt `gaps` counter sees it. Input-capture timestamps (below) or an edge counter independent of the read would make it countable.
- **Runtime defmt:** `cmd_task`/`logger_task` log at runtime. Harmless without a probe; decide for flight builds whether to compile out (`DEFMT_LOG`) or replace with status counters.
- **IMU hardware timestamps:** capture INT1 with a timer input-capture channel so sample timestamps don't depend on software wake latency. PCB: route INT1 to an input-capture-capable pin.
- **Commands in flight:** UART is the M2 bench source only. Later the radio deframer and the flight state machine push the same `Command`s (start on arm, stop on landed; erase refused unless IDLE). Radio commands need a sequence number and a key on top of the CRC.
- **Reset in flight:** M2 keeps logging stopped after any reset until `start`. In flight that loses the rest of the flight after a brownout or watchdog reset. Flight policy: if armed/flying before the reset (flag in backup-domain RAM), resume at `find_end` immediately. The mechanism (header + `find_end`) already supports it.
- **Log capacity:** ~12 min at current rates; step 7's 10-min run leaves ~2 min. Size the flight profile (pre-launch idle, decimation, or bigger flash) before the PCB order is final.
- **NOR wake shift:** re-check the first-wake-after-program slow wakes on the PCB capture. The I-cache stays on (flash wait states make it essential). To confirm the cause, one diagnostic capture with it off; if the budget ever needs it, place the IMU wake path in ITCM RAM.
- **SD dump on the PCB:** 1-bit SDMMC1 is its own peripheral, so an SD writer task replaces the stream task as the `DUMP` consumer; the logger doesn't change and the file is the same page image. SDMMC1 CK = PC12 and CMD = PD2 are the breadboard NOR's SPI3 MOSI and CS: the PCB NOR must use other pins. Check the pins against the datasheet AF table.
- **`stream.py` across a board reset:** `fw` deltas go negative (last − first), and the `seq` drop reads as one ~4e9 SEQ GAP plus a T GAP. Fix on its own branch: `seq` backwards ⇒ new segment + `FW REBOOT` event; `int1_edges` backwards ⇒ carry counter deltas, zero baseline; reboots count as a fault.
- **BASEPRI critical sections (if the budget is exceeded):** mask only up to a ceiling so IMU IRQs stay enabled. Real design work; RTIC does this structurally.
- **Torn pages (`cut.bin`, `full.bin`):** the firmware doesn't detect a short page program (`flash_errors` stays 0); only the dump does. Before the PCB order: whole-chip program + verify stress test in `nor_test.rs`, several passes with and without the caps, to measure the rate. Then a read-back verify after each program (~0.3 ms SPI per page), PCB NOR decoupling at the pin, and a power-cut test with a battery disconnect.
- **IMU bit slip:** a shifted read passes every check (CRC, seq). Reads start on time (see correction above), so it is not the M1 DRDY timing. M3 adds a spike detector and counters; the root cause is checked on the PCB (M4 criterion 11). If spikes remain there: per-read context flags (NOR, baro, UART activity) and anomaly events; DRDY latched mode as an experiment (`DRDY_PULSED` = 0, CTRL4).
- **IMU stall (`full.bin`, 680 s):** ~3 ms with the IMU task blocked, once in ~1.4 M samples, cause unknown. Did not repeat in `full2`. Watch fw `gaps` in every run.
- **`page_program` has no timeout:** its SPI transaction (`common/src/w25q.rs`) waits unbounded; only `wait_ready` is bounded.
- **No `FLASH_FULL` event:** the logger stops at the last page without writing `EVENT_FLASH_FULL` (no room), so a full image looks like a power cut at the last page. Flight log: reserve room for the event.
- **Baro reference (M5):** room pressure moved 17 Pa (~1.7 m) in 11.5 min. Keep updating the reference in Pad; freeze it at arm/launch.
- **Baro velocity noise (M5):** differencing at 50 Hz gives √2 × 1.7 cm × 50 Hz ≈ 1.2 m/s. Apogee detection needs a filter; set the noise target with it.
