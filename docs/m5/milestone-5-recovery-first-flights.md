# Milestone 5 – Recovery and First Flights (Finned Carrier)

Status: Draft (2026-12-30)
Phase: Ground tests, then flights on a finned carrier
Prerequisite: Milestone 4 closed
Roadmap: [roadmap.md](../roadmap.md). Contributes real flight logs, the vertical KF, and motor ignition from the FC. Log everything the landing ESKF will need.

## Goal

Fly the COA board in a simple finned carrier rocket with TVC off, and prove everything except the controller: onboard motor ignition, phase detection, apogee deployment, the full flight log, and the ground link. The airframe is passively stable, so each flight adds no control risk.

In parallel, collect what the TVC flight needs: mass properties of the TVC airframe and a software-in-the-loop simulation of the controller. The TVC stand and the first finless flight are M6.

## Vehicle and setup

| Item            | Decision                                                                                                       |
| --------------- | -------------------------------------------------------------------------------------------------------------- |
| Carrier         | Finned, passively stable (1–2 calibres static margin per OpenRocket); carries the COA avionics bay             |
| Motors          | Low/mid power; check the class and local rules once for each motor type flown                                  |
| TVC             | Off: servos unplugged, or held at neutral by the safe state; estimator runs and logs only                      |
| Pyro channels   | PYRO1 = motor ignition (e-match), PYRO2 = chute charge (proposed assignment)                                   |
| Recovery backup | COTS altimeter with its own battery, switch, and charge; deploys at apogee + 1–2 s, later than COA             |
| Arm switch      | Screw switch or pull pin in the bay on J3, reachable through the airframe; closed from pad to landing          |
| Ground link     | SX1262 to the GCS: commands and status on the ground only; RX in Armed (disarm); no TX from Boost until Landed |

## States

Idle → Pad → Armed → Ignition → Boost → Coast → Descent → Landed, plus Safe and Misfire.

| State    | Entry                                                 | Pyro                                  |
| -------- | ----------------------------------------------------- | ------------------------------------- |
| Pad      | Command; gyro bias, gravity alignment, baro reference | Both off                              |
| Armed    | Command + ARM_SENSE closed + continuity + VBAT OK     | Both off                              |
| Ignition | Authenticated, held fire command from the GCS         | PYRO1 fixed-length pulse              |
| Boost    | Launch detected (accel threshold + duration)          | Both off                              |
| Coast    | Burnout                                               | Both off                              |
| Descent  | Apogee (KF velocity ≤ 0 and baro falling), or timer   | PYRO2 fixed-length pulse              |
| Landed   | Baro and gyro still for N s                           | Both off; disarm reminder on the GCS  |
| Misfire  | Ignition fired, no launch within N s                  | Both off; firing disabled until reset |

## Ignition barriers (one arm switch for both channels)

| Barrier                                                                                    | Kind                 |
| ------------------------------------------------------------------------------------------ | -------------------- |
| J3 open while handling; igniter installed only with J3 open                                | Procedure            |
| 10k gate pull-downs: off at power-up, reset, and IWDG                                      | Hardware             |
| PYRO1 pin is an output only inside Ignition; one module owns it                            | Firmware             |
| Ignition preconditions: Armed, ARM_SENSE closed, continuity, VBAT                          | Firmware             |
| Fire command authenticated (shared key) and held: FC fires only while valid packets arrive | Firmware             |
| Link lost or timeout before ignition → disarm                                              | Firmware             |
| Misfire → firing disabled, status to the GCS; wait before approaching                      | Firmware + procedure |

## Steps

| Step | Work                                                                                                                                                                            |
| ---- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1    | Vertical channel in `common/`: baro reference zeroed in Pad, linear KF (height, velocity, accel bias), accel rotated to vertical with the M3 attitude                           |
| 2    | Phase detection and the state machine above, in `common/`                                                                                                                       |
| 3    | Pyro logic: ignition barriers, PYRO2 at apogee, timer backup, misfire handling; every pyro action logged as an event                                                            |
| 4    | Log budget: pre-launch ring buffer so a long pad wait cannot fill the NOR; FLASH_FULL event (M2 carry-forward)                                                                  |
| 5    | Host replay tests: synthetic and OpenRocket profiles through KF, phase detection, and pyro logic, with faults (ejection pressure spike, early burnout, baro dropout, link loss) |
| 6    | HITL: replayed sensor data into the real tasks on target; pyro outputs into LEDs/dummy loads                                                                                    |
| 7    | GCS: status (state, ARM_SENSE, continuity, VBAT), arm/disarm, authenticated held fire, pre-flight checklist                                                                     |
| 8    | Ground ignition test: COA lights an igniter on a dummy load and then a motor on a test stand (if available): vibration, brownout at t0                                          |
| 9    | Flights on the carrier: COA ignites and deploys; backup altimeter as safety net                                                                                                 |
| 10   | In parallel: TVC airframe mass properties (CG, MOI by bifilar pendulum), thrust curves, 6-DOF SITL running the `common/` controller code                                        |

## Success criteria

| #   | Criterion       | Pass condition                                                                                                            |
| --- | --------------- | ------------------------------------------------------------------------------------------------------------------------- |
| 1   | Vertical KF     | Host replays: apogee time within ±0.5 s of the reference; no trigger on ejection or pressure spikes                       |
| 2   | Phase detection | Every transition as expected in replay and HITL, including all fault cases                                                |
| 3   | Pyro safety     | No PYRO2 fire without launch + burnout in any replay; no PYRO1 fire without the full ignition sequence; link loss disarms |
| 4   | Misfire         | Ignition without launch ends in Misfire with firing disabled (HITL and ground test)                                       |
| 5   | Brownout        | Ignition and chute pulses from the pack cause no reset and no torn page                                                   |
| 6   | Log             | Each flight logged from T−N s to Landed: 0 gaps, 0 torn pages                                                             |
| 7   | Flight          | COA ignites and deploys (backup did not have to); detected apogee vs measured apogee recorded                             |
| 8   | Estimator       | Attitude logged through boost and coast; compared against the flight (plausibility, drift after landing)                  |
| 9   | Vibration       | Spectrum during boost from flight or stand data; used for M6 filter design                                                |
| 10  | M6 inputs       | Mass properties, thrust curves, and a SITL run of the controller documented                                               |

## Out of scope (M6)

- TVC test stand (vehicle on a 2-axis pivot at the CG under thrust)
- Controller gains and first finless TVC flight
- Tilt-limit abort and roll coupling under thrust

## Known risks

- **One arm switch for both channels:** in Armed, only firmware separates the motor igniter from firing. The barriers above are the mitigation; keep the PYRO1 module small and reviewed.
- **Radio as launch control:** an unauthenticated or latched fire command would ignite on any matching packet. Fire must be authenticated and held.
- **Single COA chute channel:** the COTS altimeter is the only redundancy; keep its delay later than COA's so COA's deployment is the one tested.
- **Ejection pressure spike:** the baro sees a pulse at deployment; the KF and Landed detection must not react to it.
- **Screw terminals:** battery, arm switch, and e-matches on screw terminals; ferrules and a pull test before every flight.
- **Pad wait:** sensor bias drifts and the log fills while waiting; re-run Pad alignment if the wait is long.

## Deliverables

- [ ] Vertical KF, phase detection, and pyro logic in `common/`, host-tested with replays and faults
- [ ] HITL setup and results
- [ ] GCS with authenticated held fire and pre-flight checklist
- [ ] Carrier vehicle with COA bay and backup altimeter
- [ ] Flight logs and post-flight analysis per flight
- [ ] M6 inputs: mass properties, thrust curves, SITL results
- [ ] Notes file: measured numbers, what broke, design decisions
