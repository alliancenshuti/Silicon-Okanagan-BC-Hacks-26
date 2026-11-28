# Solver: Bellman dynamic-programming lift-and-coast controller

| File | Purpose |
|---|---|
| `bellman_solver_v2.py` | The original v2 solver, kept unchanged for reference (spec: `docs/solver_spec_v2_original.md`) |
| `bellman_solver_v3.py` | v3: the same physics and recursion, plus the 5% budget, the short-pulse limit, peak-shaving power clips and guard parameters |
| `config.py` | Paths and the two presets: `M6_PRESET` and `V3_PRESET` |
| `solve.py` | `solve_preset(name)`: build the model and solve one preset without side effects |
| `export_policy.py` | Solve both presets and write `policies/policy_{m6,v3}.npz` |
| `controller.py` | `BellmanCue`: the real-time controller that turns a policy into a lift cue (same contract as `judge/test.py`) |
| `policies/` | Exported policy tables |

## Formulation

State s_k = (k, E_k): decision index k (zone z of lap n, K = 22 × Z = 220) and usable energy E_k above the planning reserve, on a 0.25 Wh grid.

Action a = (d, c): lift duration d ∈ D (seconds before the brake point) and DC power clip c ∈ C (kW, ∞ = none).

Transitions, from the flat-out telemetry (laps 1-14):
- E_{k+1} = E_k − ΔE_k(a). The segment energy minus the propulsion energy the lift removes and the energy the clip removes, plus the regen forgone at a lower brake-entry speed. Rounded up by 3%.
- Δt_k(a) = segment time + coasting time loss. A coast of d seconds from speed v covers less distance than the recorded trace (drag + rolling resistance); the deficit divided by the mean speed is the time lost. A clip's time cost comes from the speed deficit its missing power causes.

Recursion: J_k(E) = min over a of [ Δt_k(a) + J_{k+1}(E − ΔE_k(a)) ], with J_K(E) = 0 if E ≥ 0, else ∞.

Voltage mask: an action is allowed only if V = OCV(SoC) − R·I at the segment's peak power (after the clip) stays at or above 392 V + `v_margin`. The check is made at both ends of the segment.

Output: `pol[k, i]`, the best action at decision k with i energy bins left. Because the policy is indexed by remaining energy, it re-budgets automatically: a car that has used more than planned is in a lower bin and gets longer lifts.

## Presets

| | Model 6 | Bellman v3 |
|---|---|---|
| Planning reserve | 2.0% | 4.6% (finishes about 5%: a 95-point budget) |
| Voltage plan | 395 V | 400 V |
| Lift options | 0-4.0 s, anywhere in the segment | 0-2.0 s, at most 85 m before the brake point |
| Live guard | none | predictive, 400-405 V band (in `controller.py`) |

## v2 → v3 changes

1. `soc_reserve` 2% → 4.6%, with a separate `soc_gate` of 2% for feasibility.
2. `durations` capped at 2.0 s, plus `max_pulse_m` = 85 m (the judge's cue window).
3. Power clips changed from a proportional derate of the whole segment to peak shaving: only power above the clip is removed, which costs less time.
4. `v_margin` 10 → 8 V (plan to 400 V) and the guard band `v_guard_lo/hi` added.

## Controller (`controller.py`)

At each 10 Hz step, `BellmanCue.step()`:
1. finds the next merged brake point and the decision index k;
2. on the first visit to k, converts the energy used so far to planner units (E = E2 − used × E2 / E_h, with E_h = 5.04 kWh × (1 − reserve)) and looks up the lift duration. The value is fixed for that zone, so there is no flicker inside a pulse;
3. cues a lift when 0 < distance to brake ≤ min(duration × speed, max pulse);
4. v3 only, the guard:
   - learns pack resistance online as the slope of V against I;
   - estimates resting voltage OCV ≈ V + I·R;
   - predicts the voltage at the driver's recent peak power with 10% extra resistance;
   - holds a lift whenever throttle is above 5% and the prediction is below 400 V, releasing at 405 V.

## Usage

```bash
python -m solver.export_policy        # re-solve both presets (about 10 s)
python solver/bellman_solver_v3.py --track data/track.csv --ds data/BC_Hacks_unmanaged_energy.csv --outdir results/solver
```

The second command prints the solver's own report: static, repeating-pattern and DP comparisons, robustness, a voltage hold-out test and model validation.

## Limitations

- The voltage check is at segment peak power, not continuous. The live guard covers the gap.
- Time and energy effects of lifts come from the coasting model, which the synthetic telemetry cannot confirm.
- The state is (k, E) only: speed, temperature and cell balance are not tracked.
