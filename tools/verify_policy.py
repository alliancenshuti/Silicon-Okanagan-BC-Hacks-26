"""Check that the run-length encoded ESP32 table decodes to exactly the solver policy (every decision, every bin)."""
import os, re, numpy as np
from solver.config import ROOT, POLICY_DIR


def read_header(path):
    txt = open(path).read()
    arr = lambda n: np.array([float(x) for x in re.search(rf"{n}\[\d+\] = \{{(.*?)\}};", txt, re.S).group(1).replace("f", "").split(",")])
    name = re.search(r'POLICY_NAME "(\w+)"', txt).group(1)
    return name, arr("POLICY_OFFS").astype(int), arr("POLICY_RUN_START").astype(int), arr("POLICY_RUN_DUR").astype(int)


def verify(header=os.path.join(ROOT, "hardware", "esp32_lift_cue", "policy.h")):
    name, offs, starts, didx = read_header(header)
    p = np.load(os.path.join(POLICY_DIR, f"policy_{name}.npz")); dur = p["pol"] % int(p["nJ"])
    bad = 0
    for k in range(dur.shape[0]):
        st, dd = starts[offs[k]:offs[k + 1]], didx[offs[k]:offs[k + 1]]
        dec = dd[np.searchsorted(st, np.arange(dur.shape[1]), side="right") - 1]
        bad += int((dec != dur[k]).sum())
    print(f"[verify] {name}: {dur.size} cells checked, {bad} mismatches")
    return bad == 0


if __name__ == "__main__":
    raise SystemExit(0 if verify() else 1)
