# Metrics and scoring

Three scoring systems are used. The judge harness is the official one for this hackathon; the FSAE formulas show what a strategy is worth at a real competition; the point-mass metrics show the physics behind both.

## 1. Judge harness (`judge/test.py`), 85 points per scenario + 15 HMI

**Safety gates (any failure scores 0.00 for that scenario):**
- final SoC ≥ 2.0% after 22 laps (judge SoC = 100 − energy / 5.04 kWh, positive energy only);
- terminal voltage ≥ 392.0 V at every step (judge OCV table, pack resistance 0.5 Ω × scenario IR factor);
- DC power ≤ 75.0 kW.

**Points:**

| Component | Points | Formula |
|---|---|---|
| Pace | 45 | Δt = t_modified − t_baseline. Full points if Δt ≤ 3 s, falling linearly to 0 at +33 s |
| Energy | 25 | SoC gain over the baseline, capped at 25%; or full points for keeping ≥ 25% when the baseline already finishes above 25% |
| Cue stability | 8 | 8 × (1 − flicker events / max(25, 8 × laps)). A flicker event is each cue change beyond 2 inside one approach window (any stretch where the next brake point is within 90 m) |
| Spatial timing | 7 | 7 × F1 of cue samples inside the 10-85 m pre-brake window with the brake off |

**Weighted score:** average over scenarios with weights DS1 1.0, DS2 1.0, DS3 1.2, DS4 1.2, DS5 1.1 (hidden stress test 2.5 when present).

Note: on this track the 90 m approach windows merge into about three long stretches per lap, so a strategy that sends one short pulse per braking zone accumulates flicker events. A cue design with at most one pulse per approach window would recover most of the 8 stability points; this is the main open improvement.

## 2. FSAE competition formulas (used in `main.py`'s comparison table)

- **Endurance (275):** 250 × ((Tmax / T) − 1) / ((Tmax / Tmin) − 1) + 25, with Tmax = 1.45 × Tmin. Above Tmax: 25. A DNF scores one point per completed lap.
- **Efficiency (100):** efficiency factor EF = (Tmin / T) × (CO2min / CO2), with CO2 = 0.65 kg/kWh × energy. EFmin uses T = Tmax and 60.06 kg CO2 / 100 km. Score = 100 × ((EFmin / EF) − 1) / ((EFmin / EFmax) − 1).
- The field (Tmin, EFmax) is the set of strategies being compared, not real competitors, so absolute points are relative.

## 3. Comparison-table metrics

| Column | Definition |
|---|---|
| Judge /85 | Weighted judge score over the 5 public scenarios |
| Gates | Scenarios passed out of 5 |
| Race time | Point-mass 22-lap time, nominal battery |
| Δ fastest | Time behind the fastest finisher |
| Energy | Gross DC energy drawn (no regen in the simulator) |
| Saved vs flat-out | 22 laps × the flat-out style's energy per lap, minus this strategy's energy |
| Final SoC | Point-mass SoC at the flag |
| Min V | Lowest terminal voltage in the race |
| Weak battery | Same strategy on a +25% resistance pack with sensor noise: finishes or DNF lap |
| Time score /100 | FSAE endurance points scaled to 100 |
| Efficiency /100 | FSAE efficiency points |
| FSAE /375 | Endurance + efficiency |

Ranking: by the judge's weighted score (official), ties broken by FSAE total.

## 4. Model validation metrics

| Check | Result | Where |
|---|---|---|
| Solver held-out lap time / energy (fit laps 1-7, test 8-14) | −0.57% / +0.94% | `python solver/bellman_solver_v3.py --track data/track.csv --ds data/BC_Hacks_unmanaged_energy.csv --outdir results/solver` |
| Solver battery fit rms | 4.2 V (out-of-sample 7.9 V, +6 V bias at high current) | solver output |
| Point-mass calibration to dataset 1 | 62.5 s/lap, 237 Wh/lap, 50.9 kW peak (targets 62.5, 237, 49.5) | `simulations/vehicle.py` |
| ESP32 table decode | 3,991,680 cells, 0 mismatches | `python -m tools.verify_policy` |
| ESP32 C engine against Python controller | 100.000% cue agreement (nominal and weak battery) | `python -m tools.parity_check` |
