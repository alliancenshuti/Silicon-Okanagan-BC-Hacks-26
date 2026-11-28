"""Prove the ESP32 C engine makes the same decisions as the Python controller.

1. Run the point-mass simulator with the Python BellmanCue (v3) and log every telemetry packet + its cue.
2. Replay that log through hardware/host_test/host_replay (the exact cue_engine.h compiled with gcc).
3. Compare cue by cue.
"""
import os, subprocess, numpy as np, pandas as pd
from solver.config import ROOT
from simulations.point_mass import Track, simulate
from simulations import strategies as S

HT = os.path.join(ROOT, "hardware", "host_test")


def run(ir_scale=1.0, out_dir=os.path.join(ROOT, "results", "parity")):
    os.makedirs(out_dir, exist_ok=True)
    mod = S.load("v3_bellman_budget_guard"); log = []
    def logged(tel, trk):
        o = mod.step(tel, trk)
        log.append((tel["lap"], tel["lap_distance_m"], tel["speed_kmh"], tel["cum_energy_kwh"], tel["bus_voltage_v"],
                    tel["bus_current_a"], tel["throttle_pct"], o["lift_cue"]))
        return o
    simulate(Track(os.path.join(ROOT, "data", "track.csv")), logged, ir_scale=ir_scale)
    df = pd.DataFrame(log, columns=["lap", "lap_distance_m", "speed_kmh", "cum_energy_kwh", "bus_voltage_v",
                                    "bus_current_a", "throttle_pct", "cue_py"])
    tel_csv = os.path.join(out_dir, f"telemetry_ir{ir_scale}.csv")
    df.drop(columns="cue_py").to_csv(tel_csv, index=False, float_format="%.6f")
    subprocess.run(["make", "-s", "-C", HT], check=True)
    out = subprocess.run([os.path.join(HT, "host_replay"), tel_csv], check=True, capture_output=True, text=True).stdout
    c = pd.read_csv(pd.io.common.StringIO(out))
    match = float((c["cue"].values == df["cue_py"].values).mean())
    print(f"[parity] ir x{ir_scale}: {len(df)} steps, C engine vs Python cue agreement {100*match:.3f}% "
          f"({int((c['cue'].values != df['cue_py'].values).sum())} differing steps)")
    return match


if __name__ == "__main__":
    run(1.0); run(1.25)
