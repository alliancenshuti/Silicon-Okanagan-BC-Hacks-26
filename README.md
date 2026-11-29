# FSAE Electric Endurance Energy Strategy

A lift-and-coast controller for the 22-lap FSAE Electric endurance event. It tells the driver **when to lift** and **how hard to limit power** so the car finishes the race as fast as possible without running out of battery or dropping below the voltage cutoff.

**Recommended strategy: Bellman v3.**
- Judge score: **62.62 / 85**, all five scenarios passed.
- Point-mass race: **fastest finisher (1391 s)**, finishing at 11.1% SoC with a lowest voltage of 405 V.
- Weak battery: still finishes on a +25% resistance pack.

---

## How it works in one minute

1. **Offline, on a laptop:** we learn from logged laps how much time and energy each possible action costs. A dynamic program then works backward from the finish line and finds the best action for every lap, braking zone and battery level. The result is a lookup table.
2. **On the car, on an ESP32:** the unit reads the battery energy, looks up the table, and lights an LED telling the driver what to do.

```mermaid
flowchart TB
    subgraph OFF["Offline, on a laptop"]
        direction LR
        A["Logged data<br/>track + 22 laps"] --> B["Model tables<br/>time and energy per action"]
        B --> C["Bellman DP<br/>backward pass"]
        C --> D["Policy table<br/>best action per lap, zone, energy"]
    end
    subgraph CAR["On the car, ESP32"]
        direction LR
        E["Telemetry<br/>10 Hz"] --> F["Energy bin<br/>Wh to index"]
        F --> G["Table lookup<br/>reads policy.h"]
        G --> H["LED cue<br/>lift, guard, ok"]
    end
    D -- "export and verify" --> G
```

**What the driver sees:** amber blink = lift now. Red = voltage guard active. Green bar = energy budget.

---

## What the controller decides

At each braking zone it chooses one action:

| Choice | Options |
|---|---|
| Lift duration before the brake point | 0 to 2.0 s in 0.25 s steps (9 options) |
| DC power cap | no cap, 50, 46, 42, 38, 34, 30, 26 kW (8 options) |

That is 72 actions per decision. A 22-lap race has K = 22 × (braking zones per lap) decisions.

**It optimizes the whole sequence, not one lap at a time.** The DP picks the sequence of lift and power-cap decisions across all 22 laps that **minimizes total predicted race time**, subject to the energy budget and the voltage limit. Fixed strategies (the same lift in every zone, or the same pattern every lap) cannot adapt. Because the policy is stored for every energy level, it stays optimal from wherever the car actually is, not just from the planned start.

---

## Why a deterministic DP

### 1. It is provable
The model is deterministic and the race is a finite number of decisions, so this is a theorem, not a heuristic. By Bellman's principle of optimality, the value function equals the **minimum remaining race time over all feasible action sequences**, and the stored policy achieves it from every energy state (proof by induction on the stage index). Relative to the model, the policy is exactly optimal with zero regret.

- Energy is rounded up and inflated by 3%, so every plan the DP accepts is energy-feasible in the continuous model.
- Voltage limits are built into the recursion as per-stage constraints.

### 2. It is easy to debug (compared with an ML policy)
We did not train or benchmark an ML policy (reinforcement learning or a neural network) in this repo, so this compares properties, not measured results.

| | Bellman DP (this repo) | Typical ML policy |
|---|---|---|
| Optimality | Exactly optimal for the stated model, with a proof | No guarantee. Depends on training |
| Reproducibility | Same inputs always give the same policy | Depends on seeds, data and training run |
| Debugging | Trace any decision to a table cell: its time, its energy and the voltage mask that allowed or blocked it | Statistical. Hard to say why a cue was chosen |
| Failure analysis | A bad lap points to a wrong model term, which can be fixed and re-solved | May need more data, a new reward or retraining |
| Constraints | Energy and voltage limits are part of the recursion | Usually learned through penalties, so violations are possible |
| Data needed | The logged laps used for calibration | Many episodes or a large dataset |
| Hardware check | Every table cell verified, C engine compared with Python | Needs statistical testing of the exported model |

The honest trade-off: the DP is only as good as its model. An ML policy trained on noisy or managed-lap data might handle model mismatch better. Determinism lets us find and fix model errors directly, and the stress tests measure the remaining risk.

### 3. It runs on the car with almost no computation
All the heavy work happens offline. On the ESP32, each decision is:

1. Convert measured energy to a bin index.
2. Read one table entry.

- No optimization, matrix math or model inference during the race.
- Constant cost per decision, so it keeps up with 10 Hz telemetry.
- The policy is a constant table in flash (`policy.h`).
- Deterministic: the same telemetry always gives the same cue, so a logged race can be replayed on a PC and compared with Python.
- `main.py` verifies every table cell and checks the C engine against Python decision for decision.

No laptop, GPU or network is needed on the car, only a lookup table and an LED bar.

---

## Results (`docs/05_results.md`)

| Rank | Strategy | Judge /85 | Gates | Race time (s) | Energy (kWh) | Final SoC | Weak battery | FSAE /375 |
|---|---|---|---|---|---|---|---|---|
| 1 | Bellman v3 (budget + guard) | 62.62 | 5/5 | 1391.0 | 4.48 | 11.1% | finishes | 371.4 |
| 2 | Time-optimal fixed | 53.04 | 4/5 | 1405.6 | 4.35 | 13.7% | finishes | 363.4 |
| 3 | Model 6 (Bellman time-min) | 52.24 | 4/5 | 1391.3 | 4.53 | 10.1% | DNF lap 22 | 371.0 |
| 4 | Flat-out | 48.22 | 3/5 | DNF lap 20 | 4.64 | 8.0% | DNF lap 19 | 19.0 |
| 5 | Static lift-and-coast | 36.34 | 5/5 | 1585.2 | 3.13 | 38.0% | finishes | 276.3 |
| 6 | High IR + noisy | 36.34 | 5/5 | 1585.2 | 3.13 | 38.0% | finishes | 276.3 |
| 7 | Hard push + recover | 31.46 | 5/5 | 1925.9 | 3.12 | 38.0% | finishes | 148.3 |

---

## Quick start

```bash
pip install -r requirements.txt
python main.py                    # about 1.5 min with 2 cores: everything below
python main.py --skip-judge       # reuse judge results, rerun simulations and graphs (seconds)
python main.py --rebuild-policies # re-solve the Bellman policies first
```

`main.py` does six things:
1. Solves or loads the Bellman policies (`solver/`).
2. Runs `judge/test.py` on all seven strategies plus the no-cue baseline, over the five public scenarios.
3. Races all seven strategies in the point-mass simulator, on a nominal pack and on a +25% resistance pack with sensor noise.
4. Writes `results/comparison_table.md` and `.csv` (judge points, race time, energy, SoC, voltage margin, weak-battery survival, FSAE formulas).
5. Draws figures in `results/figures/` (SoC and voltage, weak-battery voltage, judge scores, time against battery left). Judge plots go to `results/judge/`.
6. Exports the chosen policy to `hardware/esp32_lift_cue/policy.h`, verifies every table cell, and checks the C engine against Python.

---

## Putting it on the car

See `hardware/README.md`. In short:
1. Flash `hardware/esp32_lift_cue` (Arduino IDE, "ESP32 Dev Module", Adafruit NeoPixel library).
2. Stream `$T,lap,lap_distance_m,speed_kmh,cum_energy_kwh,bus_voltage_v,bus_current_a,throttle_pct` at 10 Hz.
3. Read the LED bar: amber blink = lift now, red = voltage guard active, green = energy budget.

---

## Repository layout

```
├── main.py                  one command: judge + simulations + graphs + table + ESP32 policy
├── requirements.txt
├── data/                    track.csv and the five 22-lap telemetry datasets
├── docs/                    technical documentation (01 overview ... 05 results)
├── solver/                  Bellman DP solver, presets, policy export, real-time controller
│   └── policies/              exported policy tables
├── simulations/             point-mass simulator + 7 strategies + no-cue baseline
├── judge/test.py            official judging harness (unchanged)
├── tools/                   ESP32 export, policy verification, C/Python parity check, serial streamer
├── hardware/                ESP32 unit (BOM, wiring, LED language, protocol, flashing)
│   ├── esp32_lift_cue/        flash-ready sketch and generated policy.h
│   └── host_test/             the same C engine built for a PC
└── results/                 generated by main.py
```

---

## What is and is not claimed

- **Claimed:** the policy is optimal for the discretized, tabulated model.
- **Not claimed:** optimality on the real car, feasibility under arbitrary noise, or bandit-style regret rates. The model comes from averaged unmanaged laps, so model error is the main risk. Robustness is checked empirically with the weak-battery pack, sensor noise, stress tests and Monte Carlo runs.
- **Future work:** a regret bound against the true vehicle can be derived as a function of the per-stage time and energy model error and the energy shadow price (the slope of the value function in energy), with both estimated from held-out laps.

## References

- R. Bellman, "On the Theory of Dynamic Programming," *Proc. Natl. Acad. Sci. USA*, 38(8), 1952.
- R. Bellman, *Dynamic Programming*, Princeton University Press, 1957. Source of the principle of optimality.
- D. P. Bertsekas, *Dynamic Programming and Optimal Control, Vol. I*, Athena Scientific, Sec. 1.3 (The Dynamic Programming Algorithm), which states the algorithm with proof.