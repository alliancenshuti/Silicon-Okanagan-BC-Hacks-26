# How the datasets are used

The challenge supplies one track file and five 22-lap telemetry runs. Each plays a different role, and they are not interchangeable.

| File | Brief name | Driving | Role in this project |
|---|---|---|---|
| `track.csv` | Track geometry | - | Position, grade, reference speed and braking zones for every metre of the 993.85 m lap. Drives the point-mass simulator, the strategy track context and the judge's cue windows. |
| `BC_Hacks_unmanaged_energy.csv` | DS1 flat-out baseline | 66% throttle, no lifts | **Source of the solver's transition tables** (laps 1-14, before the 392 V clamp). Fits the battery model and calibrates the point-mass simulator (62.5 s laps, 237 Wh/lap). Judge scenario 1. |
| `BC_Hacks_Lift_and_cost.csv` | DS2 lift-and-coast benchmark | 58% throttle, lifts ~26% of the time | Fixed-schedule reference. Its energy (2.87 kWh) sizes the static lift-and-coast comparison. Judge scenario 2. |
| `BC_Hacks_hard_push_and_recover_drive.csv` | DS3 aggressive early stint | 78% push laps 1-7, then 48% recovery | Tests re-budgeting after unexpected early consumption. Judge scenario 3 (weight 1.2). |
| `BC_Hacks_noisy_data.csv` | DS4 high IR and noise | DS2 plan, +25% resistance, sensor noise | Robustness case. Its +25% resistance is the "weak battery" stress test used everywhere. Judge scenario 4 (weight 1.2). |
| `BC_Hacks_time_optimized.csv` | DS5 time-optimal 5% SoC | 63.8% throttle, ~11% lift | Time-oriented reference; reaches 392 V on its final lap. Judge scenario 5 (weight 1.1). |

## Pipeline

1. **Transition tables (solver).** `solver/bellman_solver_v3.py: build_model` reads the flat-out file, splits each lap at the solver's 10 merged braking zones, and records the time and energy of every segment. For each candidate lift duration it measures, in the recorded power trace, how much energy the lift would remove and how much time a coast of that length costs (drag and rolling resistance, `coast()`). It does the same for each power-clip level.
2. **Battery model (solver).** Voltage, current and SoC samples below 35% SoC and above the cutoff are fitted to V = OCV(SoC) − R·I (quadratic OCV, R = 427 mΩ, about 4 V rms). The file's own SoC against cumulative-energy curve converts the energy budget to SoC.
3. **Dynamic programming.** `solve()` runs the Bellman recursion over 220 decisions × about 18,000 energy bins. The output is the policy table `pol[k, i]`.
4. **Judging (`judge/test.py`).** Each dataset is replayed at 10 Hz. The unaltered run (no cues) is the baseline, and a strategy's cues modify it. When a cue is active and throttle is above 5%, the car coasts on drag, rolling resistance and grade; afterwards it catches up to the recorded speed.
5. **Point-mass simulator (`simulations/`).** Uses only `track.csv` plus parameters fitted to the flat-out file. Each dataset's driving style is reproduced as a strategy, so all strategies race in one consistent physics.

## Quirks found in the data (and how they are handled)

- **The telemetry is synthetic.** In every file the lap timing is identical (60.9, 63.0 or 63.3 s per lap, by lap number), and speed follows the reference speed whatever the driver does. Strategy differences only appear in `total_distance_m`; the brief's "normalised time" is 1374.9 × 21,822 / total distance. This is why the project builds its own physics (solver coasting model, point-mass simulator) rather than reading time savings from the data.
- **Regenerative braking appears in every file** (about 0.52 kWh per race), although the brief says the car has none. `cum_energy_kwh` is net of regen. The judge only counts positive energy, so Datasets 1 and 5 fail its gates even though they finish in the raw data.
- **Dataset 1 is physically impossible after lap 15.** Its voltage pins at 392.0 V from 905.7 s while the car keeps lapping at under 2 kW. The solver therefore only uses laps 1-14 (`cal_laps`).
- **The first two rows of `track.csv` carry a spurious 0.8-1 m corner radius**, which the analysis ignores. The start and finish points are 2.45 m apart (open loop); laps are 993.85 m.
