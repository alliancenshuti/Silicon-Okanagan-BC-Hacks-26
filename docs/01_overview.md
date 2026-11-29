# Overview

## The problem

FSAE Electric endurance is 22 laps (about 21.8 km) on one 5.04 kWh pack, under three hard limits:
- the pack must keep at least 2% state of charge at the finish;
- the terminal voltage must never drop below 392 V (2.80 V/cell), or the BMS opens the contactor and the car stops;
- DC power must stay at or below 75 kW.
7y
Driven flat-out, the car needs more energy than the pack holds, and late in the race the voltage sags below the cutoff under load. Lifting off the throttle a short distance before braking zones saves energy for little time, because the car has to brake there anyway.

## The approach

1. **Bellman dynamic programming (`solver/`).** The race is 220 decisions: one per merged braking zone per lap. At each decision the controller chooses a lift duration (and, in the model, a power clip) based on the energy left. The solver minimises total race time subject to the energy reserve and a voltage limit at each segment's peak power.
2. **Bellman v3 (the recommended strategy).** It adds four rules to the v2 solver:
   - treat the battery as a 95-point budget (plan to finish near 5%);
   - lift only when needed, using many short pulses (at most 2 s, at most 85 m) rather than a few long ones;
   - re-read the remaining budget at every zone and resize the pulse;
   - a live guard that cuts power when the predicted voltage nears 400-405 V. It learns the pack's resistance from telemetry.
3. **Validation in two independent simulators.**
   - The official judge (`judge/test.py`) replays the datasets.
   - Our point-mass simulator (`simulations/`) races every strategy on the real track in one consistent physics, on a normal and a 25% weaker battery.
4. **Hardware (`hardware/`).** The v3 policy is compressed into a 216 KB flash table. An ESP32 runs the identical controller in C and drives a steering-wheel LED bar and buzzer. Parity with Python is checked step by step.

## Data flow

```
data/*.csv ──► solver/bellman_solver_v3.py ──► solver/policies/policy_{m6,v3}.npz
                     (tables + battery fit + Bellman DP)          │
                                                                 ├──► solver/controller.py (Python, step())
                                                                 │        ├──► judge/test.py            (official score)
                                                                 │        └──► simulations/point_mass.py (race physics)
                                                                 └──► tools/esp32_export.py ──► hardware/esp32_lift_cue/policy.h
                                                                                                  └──► cue_engine.h on the ESP32
main.py runs all of it and writes results/ (tables, figures, judge plots, parity logs).
```

## Strategies compared

| # | Strategy | File |
|---|---|---|
| 1 | Flat-out (dataset 1 style) | `simulations/strategies/ds1_flat_out.py` |
| 2 | Static lift-and-coast (dataset 2 style) | `ds2_static_lift.py` |
| 3 | Hard push + recover (dataset 3 style) | `ds3_hard_push_recover.py` |
| 4 | Static plan on a weak, noisy pack (dataset 4 style) | `ds4_high_ir_noisy.py` |
| 5 | Time-optimal fixed (dataset 5 style) | `ds5_time_optimal.py` |
| 6 | Model 6: Bellman time-minimum, 2% reserve, no guard | `m6_bellman_time_min.py` |
| 8 | Bellman v3: budget, short pulses, predictive guard | `v3_bellman_budget_guard.py` |

(Model 7, battery-optimised, was dropped after earlier rounds: too slow to score.)
