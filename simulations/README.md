# Simulations: point-mass endurance simulator and strategy library

| File | Purpose |
|---|---|
| `vehicle.py` | Vehicle, motor and battery parameters; OCV table; terminal-voltage solver |
| `point_mass.py` | `Track` (track.csv lookup) and `simulate(track, step_fn, ...)` |
| `strategies/*.py` | One module per strategy, each exposing `step(telemetry, track)` and `DESCRIPTION` |

## Model

10 Hz time stepping over 22 laps of the real track (993.85 m per lap).

**Driver.** The target speed is 0.965 × the reference speed `ref_speed_kmh` one step ahead.
- Above the target: brake (up to 1.4 g) down to it.
- Lift cue active and not braking: coast (zero drive force).
- Otherwise: drive force = clip(m·Δv/dt + resistance, 0, F_max), where F_max is the smaller of:
  - the torque limit: 1.5 Nm × throttle cap %, capped at 150 Nm, times 21.70 N/Nm;
  - the power limit: min(75, 50) kW minus the auxiliary load, times 0.92 drive efficiency, divided by speed.

**Resistance.** 0.5·ρ·CdA·v² + Crr·m·g + m·g·grade.

**Battery.**
- P_dc = F·v / 0.92 + 0.15 kW.
- Terminal voltage solves V = OCV(SoC) − R·I with I = P / V, using the judge's OCV table and R = 0.5 Ω × IR factor.
- SoC = 100 − energy / 5.04 kWh, as in the judge. There is no regen.

**BMS.** The first step below 392 V ends the race (DNF). A finish below 2% SoC is also a failure.

**Telemetry to the strategy.** The same keys as `judge/test.py`. Measured voltage is OCV − |I_previous|·R, plus optional Gaussian noise; the weak-battery runs use 3.5 V and 4 A rms. `throttle_pct` is the driver's demand (100 when accelerating).

## Calibration

The flat-out style is fitted to Dataset 1 with a grid search over effective mass, CdA, Crr, speed scale and driver peak power:

| | Simulator | Dataset 1 |
|---|---|---|
| Lap time | 62.5 s | 62.5 s |
| Energy per lap (gross) | 237 Wh | 237 Wh |
| Peak DC power | 50.9 kW | 49.5 kW |

The fitted effective mass (230 kg) is below the real car's mass. It absorbs what the synthetic data does not model, so treat it as a fit parameter, not a weighbridge value.

## Strategies

| Module | Throttle cap | Lift rule |
|---|---|---|
| `ds1_flat_out` | 66% | never |
| `ds2_static_lift` | 58% | last 35 m before every braking zone |
| `ds3_hard_push_recover` | 78% laps 1-7, then 48% | none, then last 60 m |
| `ds4_high_ir_noisy` | 58% | last 35 m; scenario +25% IR, sensor noise |
| `ds5_time_optimal` | 63.8% | last 15 m |
| `m6_bellman_time_min` | 66% | Bellman policy, 2% reserve, no guard |
| `v3_bellman_budget_guard` | 66% | Bellman v3 policy + predictive guard |
| `no_cue_baseline` | - | never (the judge's unaltered run) |

## Usage

```python
from simulations.point_mass import Track, simulate
from simulations import strategies as S
trk = Track("data/track.csv")
r = simulate(trk, S.load("v3_bellman_budget_guard").step, ir_scale=1.25, v_noise=3.5)
print(r["time_s"], r["final_soc"], r["min_v"], r["dnf"]); r["trace"].head()
```

`S.load()` returns a fresh module, because controllers keep per-race state.
