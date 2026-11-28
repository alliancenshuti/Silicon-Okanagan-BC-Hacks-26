# Strategy comparison

| Rank | Strategy | Judge /85 | Gates | Race time (s) | Δ fastest | Energy (kWh) | Saved vs flat-out (kWh) | Final SoC | Min V | Weak battery | Time score /100 | Efficiency /100 | FSAE /375 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 8. Bellman v3 (budget + guard) | 62.62 | 5/5 | 1391.0 | +0.0 | 4.48 | 0.61 | 11.1% | 405.4 | finishes | 100.0 | 96.4 | 371.4 |
| 2 | 5. Time-optimal fixed | 53.04 | 4/5 | 1405.6 | +14.6 | 4.35 | 0.75 | 13.7% | 413.9 | finishes | 97.0 | 96.8 | 363.4 |
| 3 | 6. Model 6 (Bellman time-min) | 52.24 | 4/5 | 1391.3 | +0.3 | 4.53 | 0.56 | 10.1% | 399.4 | DNF lap 22 | 99.9 | 96.2 | 371.0 |
| 4 | 1. Flat-out | 48.22 | 3/5 | DNF lap 20 | - | 4.64 | - | 8.0% | 391.6 | DNF lap 19 | 6.9 | 0.0 | 19.0 |
| 5 | 2. Static lift-and-coast | 36.34 | 5/5 | 1585.2 | +194.2 | 3.13 | 1.97 | 38.0% | 444.3 | finishes | 64.1 | 100.0 | 276.3 |
| 6 | 4. High IR + noisy | 36.34 | 5/5 | 1585.2 | +194.2 | 3.13 | 1.97 | 38.0% | 428.2 | finishes | 64.1 | 100.0 | 276.3 |
| 7 | 3. Hard push + recover | 31.46 | 5/5 | 1925.9 | +534.9 | 3.12 | 1.97 | 38.0% | 461.7 | finishes | 18.6 | 97.0 | 148.3 |

Judge /85: weighted test.py auto score over the 5 public datasets (+15 HMI judged separately). Race time, energy, SoC and voltage: point-mass simulator, nominal battery. Weak battery: +25% pack resistance with sensor noise. Saved vs flat-out: 22 laps at the flat-out style's energy per lap, minus this strategy's energy. Time score: FSAE endurance points (Tmax = 1.45 x fastest finisher) scaled to 100. Efficiency: FSAE efficiency formula with these runs as the field. A DNF scores one point per completed lap.
