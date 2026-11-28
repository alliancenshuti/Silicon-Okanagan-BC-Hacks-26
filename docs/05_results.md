# Results

Regenerate with `python main.py`. The table below was produced on 2026-11-28; `results/comparison_table.md` always has the latest.

| Rank | Strategy | Judge /85 | Gates | Race time (s) | Δ fastest | Energy (kWh) | Saved vs flat-out (kWh) | Final SoC | Min V | Weak battery | Time /100 | Efficiency /100 | FSAE /375 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | Bellman v3 (budget + guard) | 62.62 | 5/5 | 1391.0 | +0.0 | 4.48 | 0.61 | 11.1% | 405.4 | finishes | 100.0 | 96.4 | 371.4 |
| 2 | Time-optimal fixed | 53.04 | 4/5 | 1405.6 | +14.6 | 4.35 | 0.75 | 13.7% | 413.9 | finishes | 97.0 | 96.8 | 363.4 |
| 3 | Model 6 (Bellman time-min) | 52.24 | 4/5 | 1391.3 | +0.3 | 4.53 | 0.56 | 10.1% | 399.4 | DNF lap 22 | 99.9 | 96.2 | 371.0 |
| 4 | Flat-out | 48.22 | 3/5 | DNF lap 20 | - | 4.64 | - | 8.0% | 391.6 | DNF lap 19 | 6.9 | 0.0 | 19.0 |
| 5 | Static lift-and-coast | 36.34 | 5/5 | 1585.2 | +194.2 | 3.13 | 1.97 | 38.0% | 444.3 | finishes | 64.1 | 100.0 | 276.3 |
| 6 | High IR + noisy | 36.34 | 5/5 | 1585.2 | +194.2 | 3.13 | 1.97 | 38.0% | 428.2 | finishes | 64.1 | 100.0 | 276.3 |
| 7 | Hard push + recover | 31.46 | 5/5 | 1925.9 | +534.9 | 3.12 | 1.97 | 38.0% | 461.7 | finishes | 18.6 | 97.0 | 148.3 |

## Findings

1. **Bellman v3 is the best strategy on every measure that matters.** It has the best judge score and is the only fast strategy that passes all five judge scenarios. It is the fastest finisher in the point-mass race, with the best FSAE total, and it still finishes on a 25% weaker battery. On that weak pack the guard learns R ≈ 0.635 Ω (true value 0.625 Ω).
2. **Model 6 is as fast but fragile.** Without a live guard, the judge's Dataset 5 drops it to 389.1 V, and on the weak battery it shuts down on lap 22.
3. **Fixed plans leave energy unused.** The time-optimal fixed plan is 14.6 s slower than v3 and finishes with 13.7% charge that it could not spend.
4. **Lift-heavy fixed plans are safe but slow.** Static lift-and-coast saves 1.97 kWh but costs 194 s.
5. **The judge scores dataset styles by their cues alone.** It replays each dataset's own throttle, so the flat-out style scores the same as no cues (48.22), and the lift-heavy styles lose pace points in every scenario.
6. **The open improvement is the cue pattern.** v3 earns only about 0.5 of the judge's 15 driver-cue points because it sends one pulse per braking zone inside long merged approach windows. Restricting it to one pulse per window would recover most of the 8 stability points.

## Figures (`results/figures/`)

`pm_soc_time.png`, `pm_soc_lap.png`, `pm_voltage_time.png`, `pm_voltage_lap.png` (time and lap axes), `pm_voltage_lap_weak.png` (weak battery), `judge_scores.png`, `time_vs_battery.png`, `time_efficiency_scores.png`. The judge's own Original-vs-Modified plots for every strategy and scenario are in `results/judge/<strategy>/`.
