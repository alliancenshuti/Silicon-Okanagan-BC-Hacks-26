"""Strategy library. Every module exposes step(telemetry, track) (judge contract) and DESCRIPTION.

Dataset styles reproduce how each supplied dataset was driven (throttle cap + fixed lift rule).
Model 6 and Bellman v3 run the exported Bellman policies through solver.controller.BellmanCue.
"""
import importlib

NAMES = ["ds1_flat_out", "ds2_static_lift", "ds3_hard_push_recover", "ds4_high_ir_noisy",
         "ds5_time_optimal", "m6_bellman_time_min", "v3_bellman_budget_guard"]


def load(name):
    """Fresh module instance (controllers keep per-race state)."""
    mod = importlib.import_module(f"simulations.strategies.{name}")
    return importlib.reload(mod)
