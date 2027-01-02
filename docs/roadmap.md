# COA Roadmap: TVC Flight to Propulsive Landing

Status: Draft (2027-01-02)

## Purpose

Keeps each milestone tied to the end goal. Every milestone doc links here and states what it contributes to the landing. A deferral or scope cut is checked against this page before it is accepted.

## End goal

A thrust-vector-controlled rocket that:

1. flies a TVC-stabilized ascent,
2. recovers safely (parachute) while the landing is being developed,
3. eventually lands propulsively with a suicide burn.

## Landing concept

| Item           | Choice                                                   | Status    |
| -------------- | -------------------------------------------------------- | --------- |
| Approach       | Suicide burn: descent motor lit on the way down, v ≈ 0 at touchdown | Decided   |
| Motors         | Dual: one ascent motor, one descent motor                | Decided   |
| Ascent motor   | AeroTech G8ST: 130 Ns, 7.9 N avg, 8.4 N peak, 19.8 s, 157 g (ThrustCurve) | Candidate |
| Descent motor  | Impulse matched to the descent momentum, short burn      | Open      |
| Throttling     | Thrust modulation or termination (own concept)           | Later     |

- **Why the G8ST for ascent:** a flat thrust curve keeps the gimbal torque per degree constant, so one set of controller gains covers the whole burn. The long burn gives ~20 s of controlled flight. The G12ST (30.9 N peak, 11.3 N avg) varies ~3× and would need gain scheduling. G11: no data found yet.
- **Why not the G8ST for descent:** a solid cannot be shut off, so the burn must remove exactly the momentum at ignition: I ≈ m (v₀ + g t_burn). Example, 0.6 kg falling at 12 m/s, 1.5 s burn: ~16 Ns. The G8ST has 130 Ns; after stopping, the rocket climbs again.
- **Throttling** would make the impulse match adjustable and relax the ignition timing. It is its own research topic with static tests, after plain suicide-burn attempts.

## Constraints flowed down from the landing

| Constraint              | Value                                                        | Affects                          |
| ----------------------- | ------------------------------------------------------------ | -------------------------------- |
| Liftoff mass            | ≤ 537 g at TWR 1.5, ≤ 403 g at TWR 2 (G8ST, 7.9 N)           | Everything on board              |
| Mass left after the G8ST | ~380 g at TWR 1.5, for descent motor, avionics, battery, servos, gimbal, airframe, recovery | Part choices, board size |
| Control authority       | 7.9 N × sin 5° × lever arm; ≈ 0.21 N·m at 0.3 m              | Gimbal travel, CG, airframe length |
| Attitude hold time      | ~20 s ascent plus descent, not 3 s                           | Estimator, gyro bias (M-2)       |
| Altitude and vertical speed at descent ignition | Sets touchdown speed directly (1 m or 1 m/s error ≈ touchdown error) | Vertical estimator, baro, GNSS |
| Descent ignition delay  | Igniter to full thrust, scatter unknown                      | Ignition timing, motor choice    |
| Sensor time alignment   | GNSS fixes arrive late; need PPS or a timestamp              | PCB (PPS pin), GNSS driver       |
| CPU                     | Full ESKF plus control at IMU rate on the F722               | Estimator rates, MCU choice      |

Mass is an allocation, not an estimate: weigh every part as it arrives and keep a running total against it.

## Estimation by phase

| Phase             | Question                       | Sensors                  | Estimator                                            | Milestone |
| ----------------- | ------------------------------ | ------------------------ | ---------------------------------------------------- | --------- |
| Pad               | Start attitude, gyro bias      | Gyro, accel (still)      | `align` (averaging, gravity)                         | M3        |
| Ascent (burn)     | Attitude                       | Gyro only (accel reads thrust) | Strapdown `propagate`; a KF would have no attitude measurement | M3 |
| Apogee, recovery  | Altitude, vertical speed       | Baro, accel              | Vertical linear KF                                   | M5        |
| Descent, landing  | Attitude, altitude, vertical speed, drift | Gyro, accel, baro, GNSS | ESKF: strapdown as the nominal state, error-state filter on top | Landing |

The strapdown code from M3 is reused as the ESKF nominal propagation, and `align` as its initialization. Nothing in M3 is thrown away.

## Milestones and their contribution

| Milestone | Scope                                   | Contributes to the landing                                  | Must not block                              |
| --------- | --------------------------------------- | ----------------------------------------------------------- | ------------------------------------------- |
| M1 ✓      | IMU timing on the breadboard            | Deterministic sampling and timestamps (M-10)                | —                                           |
| M2 ✓      | NOR logging, baro                       | Raw logs at full rate: filters are developed offline on flight data | —                                   |
| M3        | Control path: estimator, servo PWM, state machine | Attitude pipeline; reused as the ESKF nominal state | Adding measurement updates later            |
| M4        | PCB bring-up, USB, SD, radio, pyro      | Flight hardware; GNSS and PPS on the next revision          | Board mass within the allocation            |
| M5        | Finned carrier flights, recovery        | Real flight logs; vertical KF; motor ignition from the FC   | Logging of everything the ESKF will need    |
| M6        | TVC stand, first finless TVC flight     | Controller on real dynamics; TVC setpoint decided           | —                                           |
| Later (proposed) | Descent motor static tests       | Thrust curve and ignition delay scatter measured            | —                                           |
| Later (proposed) | Landing simulation and HITL      | Ignition altitude logic, touchdown error budget             | —                                           |
| Later (proposed) | Landing attempts                 | —                                                           | —                                           |

## Open questions

| #  | Question                                                                 | Decide by                  |
| -- | ------------------------------------------------------------------------ | -------------------------- |
| 1  | G11 motor data (ThrustCurve); confirm G8ST as the ascent motor           | Before the airframe design |
| 2  | Descent motor: impulse, burn time, ignition delay                        | Landing simulation         |
| 3  | Liftoff mass: running total against the allocation                       | As parts arrive            |
| 4  | Certification: G8ST has 83 g propellant; check against the 62.5 g model rocket limit (NFPA 1125, unverified) | Before buying motors |
| 5  | TVC setpoint: vertical, or hold the pad attitude                         | M6                         |
| 6  | M-2 rationale assumes ~5 s of flight; at ~20 s, 0.05 dps gives ~1°. Tighten, or accept with the ESKF | Landing simulation |
| 7  | ESKF CPU cost on the F722 (covariance at a lower rate than propagation?) | Before the landing estimator |
| 8  | GNSS module, update rate, dynamic-model g limit, PPS wiring              | PCB revision freeze        |
| 9  | Throttling or thrust termination concept                                 | After first landing attempts |
