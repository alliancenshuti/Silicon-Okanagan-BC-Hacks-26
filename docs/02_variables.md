# Variables reference

Every quantity the project reads, computes or outputs, with its unit and where it lives.
Units: s, m, km/h, m/s, V, A, kW, kWh, Wh, % (state of charge), Ω.

## 1. Telemetry columns (the five dataset CSVs in `data/`)

Sampled at 10 Hz (0.1 s). One row per sample, 13,750 rows per file (22 laps, 1374.9 s).

| Column | Unit | Type | Meaning | Used by |
|---|---|---|---|---|
| `time_s` | s | float | Elapsed run time | judge, solver tables |
| `lap` | count | int | Lap number, 1 to 22 (increments at the start/finish line) | everywhere |
| `stint_phase` | - | string | Label of the driving phase, e.g. `full_attack`, `aggressive_push`, `lift_coast_recovery` | documentation only |
| `lap_time_s` | s | float | Timer since the start of the current lap | analysis |
| `lap_distance_m` | m | float | Distance from the start/finish line, 0 to ~994 | position on track |
| `total_distance_m` | m | float | Cumulative distance; differs between datasets because their timing is identical (see 03_datasets.md) | normalised time |
| `speed_kmh` | km/h | float | Longitudinal speed | judge reference speed, solver |
| `motor_rpm` | rpm | float | Motor speed; 207.25 rpm per m/s fixes the gearing | simulator calibration |
| `throttle_pct` | % | float | Pedal position, 0 to 100. Torque ≈ 1.5 Nm per % | judge (a lift only acts when > 5%), simulator calibration |
| `brake_pct` | % | float | Brake pedal, 0 to 100 | judge (braking overrides cues; cues during braking count as false positives) |
| `lift_and_coast_active` | 0/1 | int | The dataset driver's own lift flag | judge plots, analysis |
| `motor_torque_nm` | Nm | float | Delivered torque (150 Nm limit) | calibration |
| `dc_power_kw` | kW | float | DC bus power, positive = traction, negative = regen | judge energy (positive part only), solver tables |
| `bus_voltage_v` | V | float | Pack terminal voltage | battery fit |
| `bus_current_a` | A | float | Pack current | battery fit; the judge feeds it to strategies as telemetry |
| `soc_pct` | % | float | State of charge reported by the dataset | solver energy↔SoC map |
| `cum_energy_kwh` | kWh | float | Integrated net energy (traction minus regen) | solver, judge (positive increments only) |
| `pos_x_m`, `pos_z_m` | m | float | 2-D track coordinates | maps |
| `g_lat`, `g_long` | G | float | Lateral / longitudinal acceleration | not used (synthetic) |

## 2. Track columns (`data/track.csv`, one row per metre, 994 rows)

| Column | Unit | Meaning | Used by |
|---|---|---|---|
| `lap_distance_m` | m | 0 to 993 | index |
| `sector` | 1-3 | Timing sector (1: 0-265 m, 2: 266-538 m, 3: 539-993 m) | track context |
| `pos_x_m`, `pos_z_m`, `elevation_y_m` | m | Geometry (elevation 1.5 to 4.8 m) | maps |
| `grade_pct` | % | Slope; positive = uphill | simulator grade force, judge coasting |
| `heading_rad` | rad | Direction of travel | not used |
| `curvature_inv_m` | 1/m | Signed curvature | not used directly |
| `corner_radius_m` | m | 1 / abs(curvature), capped | track context |
| `ref_speed_kmh` | km/h | Reference lap speed (60.4 s lap) | simulator target speed |
| `ref_brake_pct` | % | Reference brake pressure | not used |
| `braking_zone` | 0/1 | Inside one of the 15 braking zones | dataset-style strategies, solver zones |
| `dist_to_next_brake_m` | m | Distance to the start of the next braking zone | strategies, judge cue windows |

Braking zones start at 28, 96, 132, 235, 270, 348, 425, 484, 559, 677, 698, 772, 849, 858 and 925 m. The solver merges zones less than 25 m apart and drops very short ones, leaving 10 decision zones per lap that start at 28, 96, 235, 270, 425, 559, 677, 772, 849 and 925 m.

## 3. Bellman solver parameters (`solver/bellman_solver_v3.py`, dict `P`)

| Name | Default (v3) | Unit | Meaning |
|---|---|---|---|
| `n_laps` | 22 | laps | Race length |
| `v_cut` | 392.0 | V | Hard BMS cutoff (2.80 V/cell) |
| `soc_reserve` | 4.6 (v3), 2.0 (Model 6) | % | Planning reserve: the policy plans to finish at this SoC |
| `soc_gate` | 2.0 | % | Rule minimum used to judge feasibility |
| `p_max_kw` | 75.0 | kW | DC bus ceiling |
| `v_margin` | 8.0 (v3), 3.0 (Model 6) | V | Planning margin above `v_cut` (v3 plans to 400 V) |
| `v_guard_lo`, `v_guard_hi` | 400, 405 | V | Live guard band: cut power below `lo`, release above `hi` |
| `max_pulse_m` | 85 (v3), ∞ (Model 6) | m | Longest allowed lift distance before a brake point |
| `durations` | 0 to 2.0 s, step 0.25 (v3); 0 to 4.0 s (Model 6) | s | Lift-duration options per zone |
| `caps_kw` | ∞, 50, 46, 42, 38, 34, 30, 26 | kW | DC power clip levels (peak shaving) |
| `mass`, `rho`, `CdA`, `Crr`, `g` | 300, 1.2, 1.1, 0.018, 9.81 | SI | Coasting physics in the solver |
| `eta_drive` | 0.9 | - | Drive efficiency for power-clip time cost |
| `max_lift_frac` | 0.8 | - | A lift may use at most 80% of the throttle time between two zones |
| `zone_merge_gap_m`, `zone_min_len_m` | 25, 3 | m | Braking-zone merging rules |
| `e_bin_wh` | 0.25 | Wh | Energy grid resolution of the dynamic program |
| `e_inflate` | 0.03 | - | Conservative energy rounding (3%) |
| `k_time`, `k_energy`, `k_dtime` | 1.0 | - | Calibration multipliers on lift time, lift energy and clip time |
| `cal_laps` | 1-14 | laps | Flat-out laps used to build the tables (before the dataset's 392 V clamp) |

Model outputs inside the solver: `Z` (zones per lap), `K = 22 × Z` decisions, `E2` (Wh usable above the reserve), `dtK[k, a]` and `deK[k, a]` (time and energy of action `a` at decision `k`), `pk[z, c]` (peak power with clip `c`), `ocv_coef` and `r_pack` (battery fit: 427 mΩ), `pol[k, i]` (best action at decision `k` with `i` energy bins left).

## 4. Controller and ESP32 constants (`solver/controller.py`, `hardware/esp32_lift_cue/cue_engine.h`)

| Name | Value | Meaning |
|---|---|---|
| `JUDGE_PACK_KWH` / `CE_JUDGE_PACK_KWH` | 5.04 kWh | The judge's pack energy: its SoC = 100 − energy / 5.04 kWh |
| `E_h` | 5.04 × (1 − reserve) kWh | Judge-side budget the planner's `E2` is mapped onto |
| `R_INIT_OHM` | 0.50 Ω | Starting resistance estimate for the guard |
| `R_MARGIN` | 1.10 | Guard predicts sag with 10% more resistance than estimated |
| `P_PEAK_INIT_KW` | 50 kW | Starting estimate of the driver's full-power burst |
| resistance learner | α = 0.01, starts after 200 samples, clipped 0.25-1.2 Ω | Slope of V against I, exponentially weighted |
| `decided[k]` | per decision | Lift duration chosen once when a zone is first approached (prevents flicker inside a pulse) |

ESP32 wiring constants are in `hardware/esp32_lift_cue/config.h` (pins, LED count, brightness, baud, timeout).

## 5. Point-mass simulator parameters (`simulations/vehicle.py`)

| Name | Value | Source |
|---|---|---|
| `mass_kg` | 230 (effective) | fitted to dataset 1 energy per lap |
| `CdA`, `Crr`, `rho` | 0.90, 0.015, 1.225 | fitted / judge |
| `torque_per_pct` | 1.5 Nm/% | telemetry |
| `torque_max_nm` | 150 Nm | EMRAX 208 |
| `wheel_force_per_nm` | 21.70 N/Nm | 207.25 rpm per m/s |
| `eta_drive` | 0.92 | telemetry (torque × ω / P_dc) |
| `aux_kw` | 0.15 kW | judge coasting draw |
| `p_dc_max_kw`, `p_driver_kw` | 75, 50 kW | rule ceiling; driver's natural peak (fitted) |
| `speed_scale` | 0.965 | driver reaches 96.5% of the reference speed (fitted lap time) |
| `brake_decel_ms2` | 13.7 m/s² | driver can follow the reference braking curve |
| `capacity_kwh`, `r_nom_ohm`, `v_cutoff`, `soc_reserve_pct` | 5.04, 0.50, 392, 2.0 | brief and judge |
| OCV table | 0%: 392 V, 5%: 448, 15%: 476, 50%: 508, 85%: 556, 100%: 588 | judge |

## 6. Strategy contract

Input `telemetry` (dict, same keys in judge and simulator): `time_s`, `lap`, `lap_distance_m`, `total_distance_m`, `speed_kmh`, `throttle_pct`, `brake_pct`, `bus_voltage_v`, `bus_current_a`, `soc_pct`, `cum_energy_kwh`, `g_lat`, `g_long`, `total_laps`.
Input `track` (dict): `sector`, `grade_pct`, `curvature_inv_m`, `corner_radius_m`, `ref_speed_kmh`, `braking_zone`, `dist_to_next_brake_m`.
Output: `{"lift_cue": 0 or 1}` plus, for the simulator only, an optional `throttle_cap_pct`.
