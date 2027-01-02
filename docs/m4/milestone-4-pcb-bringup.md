# Milestone 4 – PCB Bring-up

Status: Draft (2026-12-30)
Phase: Custom PCB, bench only
Prerequisite: Milestone 3 closed; PCB assembled
Roadmap: [roadmap.md](../roadmap.md). Contributes the flight hardware; GNSS and PPS come on the next revision. Board mass counts against the liftoff mass allocation.

## Goal

Move everything from the breadboard to the custom PCB (STM32F722RET6, LQFP64) and prove it still meets the M1–M3 limits. Add the parts the breadboard does not have: USB-CDC, the SD dump, the SX1262 ground link, battery sensing, and two pyro channels with a hardware arm switch and continuity sense. Every new output gets a defined safe state.

No flights, no launch/apogee detection, no controller tuning.

## Board (from `coa_fc_backplane_test`, `.kicad_pcb` working copy, 2026-12-30)

| Function    | Pins / parts                                                                        | Notes                                                                              |
| ----------- | ----------------------------------------------------------------------------------- | ---------------------------------------------------------------------------------- |
| Power       | 2S LiPo (J1, WJ124 3.81 mm terminal) → AO4407A reverse-polarity → RY8336 buck → 3V3 | USB does not power the board: every bench session needs the pack or a bench supply |
| Clock       | 8 MHz HSE crystal                                                                   | `HseMode::Oscillator`; same PLL as the Nucleo                                      |
| IMU         | LSM6DSV320X on SPI1 (PA4–PA7), INT1 = PB0                                           | PB0 = TIM3_CH3: INT1 can be input-captured (exact sample timestamp)         |
| Baro        | BMP581 on SPI2 (PB12–PB15), INT = PA8 (pin 41)                                      | Breadboard used SPI4                                                               |
| NOR + radio | W25Q128 (CS PA2) and E22-900MM22S/SX1262 (CS PA15) share SPI3 (PC10, PC11, PB5)     | Radio is ground-only, so in flight the NOR has the bus alone                       |
| SD          | microSD on SDMMC1, 1-bit (CK PC12, CMD PD2, D0 PC8)                                 | 4-bit impossible (PC10/PC11 are SPI3); 10k pull-ups on CMD, D0; DAT1/DAT2 open     |
| USB         | Micro-B, PA11/PA12 (OTG FS), USBLC6 ESD, VBUS sense PA9 via 10k/15k                 | VBUS sense only                                                                    |
| Servos      | PB10, PB11 (TIM2_CH3/CH4), powered from +BATT (2S, up to 8.4 V)                     | BMS-A12H voltage limit unconfirmed: check before plugging servos into a full pack  |
| Pyro        | 2 × AO3400A low-side, 10k gate pull-downs; external arm switch +BATT → PYRO_PWR     | ARM_SENSE, PYRO1/2_SENSE, VBAT_SENSE on ADC dividers (44.2k/22k)                   |
| Status LED  | WS2812B on PA0 (TIM5_CH1)                                                           |                                                                                    |
| Debug       | SWD pads, BOOT0 and NRST buttons; UART test pads on PC6/PC7 (USART6) planned        | UART pads are the fallback if USB does not come up                                 |

## Steps

| Step | Work                                                                                                                                                |
| ---- | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| 0    | Assembly: top side on the hotplate (stencil, Sn63/SAC305), bottom side with hot air/iron and SnBi low-temp paste, through-hole last                 |
| 1    | Power without firmware: resistance 3V3–GND and BATT–GND, then bench supply at 7.4 V with ~100 mA limit; buck output, idle current; servos unplugged |
| 2    | SWD, HSE oscillator, 216 MHz, 48 MHz checked on MCO, status LED                                                                                     |
| 3    | Board module: `nucleo` / `pcb` selected by a cargo feature (pin map, SPI instances, HSE mode); both build in CI                                     |
| 4    | Port M1–M3: IMU (WHO_AM_I doubles as the LGA solder check), baro, NOR, servos; INT1 input capture; re-run M1/M2 criteria and NOR stress test        |
| 5    | USB-CDC: stream, commands, dump; OTG IRQ below the IMU priorities; `stream.py` and `coa-dump` over `/dev/ttyACM*`                                   |
| 6    | Battery sensing: VBAT logged in the status record (M-12)                                                                                            |
| 7    | SD dump: NOR → SD in Idle and Landed only; refused in every other state                                                                             |
| 8    | SX1262 on shared SPI3: bus arbitration, BUSY wait with timeout; status and commands on the ground; radio off from Boost until Landed                |
| 9    | Pyro: ARM_SENSE, continuity, then firing into a dummy load while logging, then an e-match in a safe setup                                           |
| 10   | Test runs                                                                                                                                           |

## Safe state (additions to M3)

| When                  | Pyro                                          | SD                          | Radio                              |
| --------------------- | --------------------------------------------- | --------------------------- | ---------------------------------- |
| Power-up, before init | Gates held off by 10k pull-downs (hardware)   | Not driven                  | In reset until init                |
| Arm switch open       | Cannot fire: PYRO_PWR has no supply           | —                           | —                                  |
| Fault                 | Fire outputs low, firing disabled until reset | Dump aborted; NOR unchanged | Keeps sending status (ground only) |
| Watchdog reset        | Same as power-up; reset cause in START        | Same as power-up            | Same as power-up                   |
| Boost until Landed    | Only the recovery logic may fire (M5)         | Refused                     | Off (no TX)                        |

Pyro firing in M4 is by bench command only, in a dedicated test state, with the arm switch closed by hand.

## Success criteria

| #   | Criterion      | Pass condition                                                                                                                          |
| --- | -------------- | --------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | Power          | 3V3 within spec at idle and with servos stepping; idle current recorded; reverse polarity tested on the bench supply                    |
| 2   | Clocks         | 216 MHz SYSCLK and 48 MHz USB clock confirmed on MCO with the analyzer                                                                  |
| 3   | Port           | All M1 limits and M2 criteria 2–5 pass on the PCB; M3 latency and safe-state criteria re-run                                            |
| 4   | NOR            | Stress test (full-flash write + power cuts) with 0 torn pages outside the cut page                                                      |
| 5   | USB            | 16 MB dump byte-identical to the image, time recorded; M1 timing unchanged with USB active                                              |
| 6   | SD             | SD copy byte-identical to the USB dump; dump refused outside Idle and Landed                                                            |
| 7   | Radio          | Commands and status on the ground at a recorded range and packet loss; NOR logging shows no gaps while the radio TXes                   |
| 8   | Battery (M-12) | VBAT logged; reading within ±50 mV of a multimeter across 6.4–8.4 V                                                                     |
| 9   | Pyro, safety   | No firing with the arm switch open (tested); gates off at power-up, on fault, and after IWDG (analyzer)                                 |
| 10  | Pyro, function | Continuity reads open vs closed; fire pulse length measured; no MCU reset and no torn page while firing into a dummy load from the pack |
| 11  | IMU integrity  | 30-min logging run with 0 spikes (`SPIKES` counter and host search of the log agree); if spikes remain, add per-read context flags and anomaly events to find the cause |
| 12  | Tooling        | `coa-dump` and `plot_log.py` work on USB and SD dumps; VBAT and pyro events plotted                                                     |

## Out of scope (later milestones)

- Launch, burnout, apogee detection; recovery deployment logic; first flights (M5)
- Baro reference zeroed in Pad and the vertical-channel KF (M5)
- GNSS and magnetometer (not populated)

## Known risks

- **Shared SPI3:** NOR and radio on one bus. On the ground, logging must never wait behind a radio transfer; in flight the radio is off.
- **Pyro on the main pack:** an e-match draws several amps from the same 2S pack that feeds the buck. Sag can reset the MCU or tear a NOR page.
- **Continuity needs the arm switch:** PYRO_PWR only exists when armed, so continuity is read after arming. Confirm against the schematic.
- **Screw terminals in flight:** battery (J1), arm switch (J3), and e-matches (J4) are screw terminals. A wire working loose under boost or ejection shock drops the board or a pyro channel. Use ferrules, check torque, and confirm the current ratings against servo stall plus the e-match pulse.
- **Servos on raw 2S:** a full pack is 8.4 V; the BMS-A12H limit is still unconfirmed.
- **LGA parts:** IMU and baro joints cannot be inspected; bring-up reads are the only check. Keep spares.
- **USB interrupts:** a new interrupt source next to the IMU path (same lesson as defmt-RTT in M1).
- **SD DAT1/DAT2 open:** check the SD spec for pull-ups on unused data lines.

## Deliverables

- [ ] Assembled board(s) with an assembly and bring-up log
- [ ] Board module with `nucleo` and `pcb` features, both built in CI
- [ ] USB-CDC transport for stream, commands, and dump
- [ ] SD dump in Idle and Landed
- [ ] SX1262 ground link on shared SPI3
- [ ] VBAT logging and pyro driver with documented safe state
- [ ] Notes file: measured numbers, what broke, design decisions
