"""Point-mass endurance simulator: 22 laps of the real FS UK track at 10 Hz.

Any strategy with the judge contract step(telemetry, track) -> {"lift_cue": 0|1} runs here unchanged.
A strategy may also return "throttle_cap_pct" to model a driver style (the judge ignores this key).

Each step:
  1. build the telemetry packet (same keys as judge/test.py) and the track context at the car's position;
  2. ask the strategy for a cue;
  3. driver model: brake to the reference speed if above it; coast if cued; otherwise accelerate towards
     the reference speed, limited by the throttle cap (torque) and the 75 kW DC ceiling;
  4. battery: P_dc -> current and terminal voltage through OCV(SoC) - R*I; SoC falls with energy / 5.04 kWh;
  5. the BMS opens the contactor the first time the terminal voltage drops below 392 V (DNF).
"""
import math
import numpy as np
import pandas as pd
from .vehicle import VEH, PACK, ocv, terminal

DT = 0.1
LAPS = 22


class Track:
    def __init__(self, csv_path):
        t = pd.read_csv(csv_path)
        self.df = t
        self.L = 993.85
        self.n = len(t)
        self.vref = t["ref_speed_kmh"].values / 3.6
        self.grade = t["grade_pct"].values / 100.0
        self.cols = ["sector", "grade_pct", "curvature_inv_m", "corner_radius_m", "ref_speed_kmh",
                     "braking_zone", "dist_to_next_brake_m"]
        self.rows = t[self.cols].to_dict("records")

    def idx(self, lap_dist):
        return int(min(max(round(lap_dist), 0), self.n - 1))

    def ctx(self, lap_dist):
        r = dict(self.rows[self.idx(lap_dist)])
        r["sector"] = int(r["sector"]); r["braking_zone"] = int(r["braking_zone"])
        return r


def simulate(track, step_fn, ir_scale=1.0, v_noise=0.0, i_noise=0.0, throttle_cap_pct=66.0, seed=0,
             stop_at_cutoff=True, record=True):
    rng = np.random.default_rng(seed)
    m, g = VEH["mass_kg"], VEH["g"]; R = PACK["r_nom_ohm"] * ir_scale
    s = 0.0; v = track.vref[0]; t = 0.0; soc = 100.0; e_kwh = 0.0; i_prev = 0.0; p_prev = 0.0
    vmin = 1e9; pmax = 0.0; dnf = None; total = LAPS * track.L
    rec = {k: [] for k in ("t", "lap", "lap_dist", "speed", "soc", "V", "P", "E", "cue", "brake", "thr")} if record else None
    while s < total and t < 3000:
        lap = int(s // track.L) + 1; ld = s - (lap - 1) * track.L
        ctx = track.ctx(ld); j = track.idx(ld)
        v_meas = ocv(soc) - abs(i_prev) * R + (v_noise * rng.standard_normal() if v_noise else 0.0)
        tel = {"time_s": round(t, 2), "lap": lap, "lap_distance_m": ld, "total_distance_m": s, "speed_kmh": v * 3.6,
               "throttle_pct": 0.0, "brake_pct": 0.0, "bus_voltage_v": v_meas,
               "bus_current_a": i_prev + (i_noise * rng.standard_normal() if i_noise else 0.0),
               "soc_pct": soc, "cum_energy_kwh": e_kwh, "g_lat": 0.0, "g_long": 0.0, "total_laps": LAPS,
               "dc_power_kw": p_prev}
        # driver's natural throttle demand this step (so a guard can see it)
        v_tgt = VEH["speed_scale"] * track.vref[(j + max(1, int(v * DT))) % track.n]
        tel["throttle_pct"] = 100.0 if v_tgt > v + 0.05 else (20.0 if v_tgt > v - 0.05 else 0.0)
        out = step_fn(tel, ctx) or {}
        cue = 1 if int(out.get("lift_cue", 0)) > 0 else 0
        cap = float(out.get("throttle_cap_pct", throttle_cap_pct))
        f_res = 0.5 * VEH["rho"] * VEH["CdA"] * v * v + VEH["Crr"] * m * g + m * g * track.grade[j]
        braking = v > v_tgt + 0.3
        if braking:
            v_new = max(v_tgt, v - VEH["brake_decel_ms2"] * DT); f_drive = 0.0; brake = 1
        else:
            brake = 0
            if cue:
                f_drive = 0.0
            else:
                t_cap = min(VEH["torque_max_nm"], VEH["torque_per_pct"] * cap)
                f_cap = min(t_cap * VEH["wheel_force_per_nm"],
                            (min(VEH["p_dc_max_kw"], VEH["p_driver_kw"]) - VEH["aux_kw"]) * 1000 * VEH["eta_drive"] / max(v, 1.0))
                f_req = m * (v_tgt - v) / DT + f_res
                f_drive = float(np.clip(f_req, 0.0, f_cap))
            v_new = max(1.0, v + (f_drive - f_res) / m * DT)
        v_avg = 0.5 * (v + v_new)
        p_kw = f_drive * v_avg / VEH["eta_drive"] / 1000.0 + VEH["aux_kw"]
        V, I = terminal(ocv(soc), p_kw, R)
        vmin = min(vmin, V); pmax = max(pmax, p_kw)
        if V < PACK["v_cutoff"] and dnf is None:
            dnf = dict(t=t, lap=lap, soc=soc, v=V)
            if stop_at_cutoff:
                break
        e_kwh += p_kw * DT / 3600.0; soc = 100.0 - e_kwh / PACK["capacity_kwh"] * 100.0
        s += v_avg * DT; t += DT; v = v_new; i_prev = I; p_prev = p_kw
        if record:
            for k, val in (("t", t), ("lap", lap), ("lap_dist", ld), ("speed", v * 3.6), ("soc", soc), ("V", V),
                           ("P", p_kw), ("E", e_kwh), ("cue", cue), ("brake", brake), ("thr", 0 if (cue or brake) else cap)):
                rec[k].append(val)
    if dnf is None and soc < PACK["soc_reserve_pct"]:
        dnf = dict(t=t, lap=LAPS, soc=soc, v=vmin, reserve=True)
    laps_done = min(LAPS, int(s // track.L))
    return dict(time_s=t, energy_kwh=e_kwh, final_soc=soc, min_v=vmin, max_p_kw=pmax, dnf=dnf, laps=laps_done,
                finished=(dnf is None and s >= total), trace=pd.DataFrame(rec) if record else None)
