"""Model 6: Bellman time-minimum policy (2% reserve, 395 V plan, lifts up to 4 s), no live guard."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # repo root (test.py loads this file by path)
from solver.controller import BellmanCue
from solver.config import POLICY_DIR
DESCRIPTION = "Bellman time-min (2% reserve, 395 V, lifts <= 4 s)"
_c = BellmanCue(os.path.join(POLICY_DIR, "policy_m6.npz"))
def step(telemetry, track):
    out = _c.step(telemetry, track); out["throttle_cap_pct"] = 66.0; return out
