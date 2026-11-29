"""Build the transition model and solve a preset, without leaking parameter changes between presets."""
import copy
from . import bellman_solver_v3 as B
from .config import TRACK_CSV, BASELINE_CSV, PRESETS


def solve_preset(name_or_dict, r_scale=1.0):
    preset = PRESETS[name_or_dict] if isinstance(name_or_dict, str) else name_or_dict
    saved = copy.deepcopy(B.P)
    B.P.update(preset)
    try:
        M = B.build_model(TRACK_CSV, BASELINE_CSV)
        sol = B.solve(M, r_scale=r_scale, cap_idx=[0])
        params = copy.deepcopy(B.P)
    finally:
        B.P.clear(); B.P.update(saved)
    return M, sol, params
