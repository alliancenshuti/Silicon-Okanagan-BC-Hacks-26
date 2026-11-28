"""Solve each preset and save the policy table that the controller (Python) and the ESP32 (C) run.

Usage: python -m solver.export_policy            # writes solver/policies/policy_m6.npz and policy_v3.npz
"""
import os, numpy as np
from .solve import solve_preset
from .config import POLICY_DIR, PRESETS


def export(name, out_dir=POLICY_DIR):
    M, sol, P = solve_preset(name)
    os.makedirs(out_dir, exist_ok=True)
    path = os.path.join(out_dir, f"policy_{name}.npz")
    guard = (P.get("v_guard_lo", 0.0), P.get("v_guard_hi", 0.0)) if name == "v3" else (0.0, 0.0)
    np.savez_compressed(path, pol=sol["pol"], nb=sol["nb"], e_bin=P["e_bin_wh"], D=M["D"], nJ=M["nJ"],
                        bpts=M["bpts"], Z=M["Z"], E2=M["E2"], L=M["L"], reserve=P["soc_reserve"],
                        max_pulse_m=P["max_pulse_m"], guard_lo=guard[0], guard_hi=guard[1], caps=M["caps"])
    print(f"[export] {name}: {path}  zones/lap={M['Z']}  decisions={sol['K']}  energy bins={sol['nb']}  "
          f"usable={M['E2']:.0f} Wh  lifts={list(M['D'])}")
    return path


if __name__ == "__main__":
    for n in PRESETS:
        export(n)
