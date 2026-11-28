"""Paths and the two solver presets used across the project."""
import os
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DATA = os.path.join(ROOT, "data")
TRACK_CSV = os.path.join(DATA, "track.csv")
BASELINE_CSV = os.path.join(DATA, "BC_Hacks_unmanaged_energy.csv")   # flat-out run: source of the transition tables
POLICY_DIR = os.path.join(ROOT, "solver", "policies")

# Model 6: unrestricted time-minimum. 2% reserve, plans to 395 V (3 V margin), lifts up to 4 s anywhere.
M6_PRESET = dict(soc_reserve=2.0, v_margin=3.0,
                 durations=[round(x, 2) for x in np.arange(0.0, 4.01, 0.25)], max_pulse_m=1e9)

# Bellman v3: battery as a 95-point budget (plans to ~5% SoC), short pulses only (<= 2 s, <= 85 m before
# the brake point), plans to 400 V and is paired with a live 400-405 V telemetry guard.
V3_PRESET = dict(soc_reserve=4.6, v_margin=8.0,
                 durations=[round(x, 2) for x in np.arange(0.0, 2.01, 0.25)], max_pulse_m=85.0,
                 v_guard_lo=400.0, v_guard_hi=405.0)

PRESETS = {"m6": M6_PRESET, "v3": V3_PRESET}
