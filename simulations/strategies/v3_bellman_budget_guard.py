"""Bellman v3: 5% SoC budget, short pulses (<= 2 s, <= 85 m), live 400-405 V voltage guard."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))  # repo root (test.py loads this file by path)
from solver.controller import BellmanCue
from solver.config import POLICY_DIR
DESCRIPTION = "Bellman v3 (5% budget, short pulses, 400-405 V guard)"
_c = BellmanCue(os.path.join(POLICY_DIR, "policy_v3.npz"))
def step(telemetry, track):
    out = _c.step(telemetry, track); out["throttle_cap_pct"] = 66.0; return out
