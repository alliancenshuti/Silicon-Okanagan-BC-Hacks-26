"""
Bellman DP lift-and-coast controller v2 (real data).  FSAE Electric endurance, 22 laps.

State (k, E): k = decision index (zone z of lap n), E = usable energy above the 2% SoC reserve [Wh]
Action        : lift duration d in D, applied during the d seconds before the brake point of zone z
Recursion     : J_k(E) = min_d [ dt_k(d) + J_{k+1}(E - dE_k(d)) ],  J_K(E) = 0 if E>=0 else inf
Voltage       : derived  V = OCV(soc) - R*I  at the segment's peak power; states with V<392 are masked

Usage: python bellman_solver_v2.py --track track.csv --ds BC_Hacks_unmanaged_energy.csv
"""
import argparse, json, time
import numpy as np
import pandas as pd

P = dict(
    n_laps=22, v_cut=392.0, soc_reserve=2.0, p_max_kw=75.0,
    mass=300.0, rho=1.2, CdA=1.1, Crr=0.018, g=9.81,
    durations=[round(x,2) for x in np.arange(0.0, 4.01, 0.25)],
    caps_kw=[0.0, 0.036, 0.07, 0.10, 0.127, 0.15],     # proportional throttle derate per segment (ds5 uses ~0.036)
    eta_drive=0.9, max_lift_frac=0.8, k_dtime=1.0,
    zone_merge_gap_m=25, zone_min_len_m=3,
    e_bin_wh=0.25, k_time=1.0, k_energy=1.0, v_margin=10.0, e_inflate=0.03,   # volts of safety margin on the 392 V cutoff
    cal_laps=range(1, 15),                # laps before the 392 V clamp in the unmanaged file
)


# ------------------------------- physics -------------------------------------
def coast(v0, d, p, n=60):
    v, s, h = v0, 0.0, d / n
    for _ in range(n):
        a = (0.5 * p["rho"] * p["CdA"] * v * v + p["Crr"] * p["mass"] * p["g"]) / p["mass"]
        s += v * h
        v = max(v - a * h, 1.0)
    return v, s


def pack_voltage(ocv, p_kw, r):
    """V = OCV - R*I with I = P/V  ->  V^2 - OCV*V + R*P = 0."""
    disc = ocv ** 2 - 4.0 * r * p_kw * 1000.0
    return np.where(disc < 0, 0.0, 0.5 * (ocv + np.sqrt(np.maximum(disc, 0.0))))   # no real solution -> infeasible


# ------------------------------- data ----------------------------------------
def build_model(track_csv, ds_csv, p=P, cal_laps=None):
    tr = pd.read_csv(track_csv); ds = pd.read_csv(ds_csv)
    L = tr["lap_distance_m"].max() + 1.0
    bz = (tr["braking_zone"].values > 0).astype(int)
    st = np.where(np.diff(np.r_[0, bz]) == 1)[0]
    en = np.where(np.diff(np.r_[bz, 0]) == -1)[0]
    zones = [[a, b] for a, b in zip(st, en)]
    merged = []
    for a, b in zones:                                          # merge close zones
        if merged and a - merged[-1][1] <= p["zone_merge_gap_m"]:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    merged = [z for z in merged if z[1] - z[0] + 1 >= p["zone_min_len_m"]]
    bpts = np.array([z[0] for z in merged], float)              # brake start positions
    Z = len(bpts)

    laps = {}
    for lap, g in ds.groupby("lap"):
        key = (lap - 1) * L + g["lap_distance_m"].values
        laps[lap] = dict(key=key, t=g["time_s"].values, v=g["speed_kmh"].values / 3.6,
                         pw=g["dc_power_kw"].values, e=g["cum_energy_kwh"].values * 1000.0)
    # global arrays for interpolation across laps
    G = {k: np.concatenate([laps[l][k] for l in sorted(laps)]) for k in ("key", "t", "v", "pw", "e")}
    order = np.argsort(G["key"], kind="stable")
    G = {k: v[order] for k, v in G.items()}
    cum_pos = np.concatenate([[0.0], np.cumsum(np.maximum(G["pw"], 0) * 0.1 / 3.6)])[:-1]   # Wh gross draw

    def at(arr, key):
        return np.interp(key, G["key"], arr)

    D = np.array(p["durations"])
    cl = list(cal_laps if cal_laps is not None else p["cal_laps"])
    # per-zone tables
    t_seg = np.zeros(Z); e_seg = np.zeros(Z); p_peak = np.zeros(Z)
    dEs = np.zeros((Z, len(D))); v_s = np.zeros((Z, len(D))); s_b = np.zeros((Z, len(D))); v_end_b = np.zeros(Z)
    segs_z = [[] for _ in range(Z)]
    t_free = np.zeros(Z)
    for z in range(Z):
        ts, es, pks, vb, tfs = [], [], [], [], []
        dE = np.zeros((len(cl), len(D))); vs = np.zeros_like(dE); sb = np.zeros_like(dE)
        used = 0
        for n in cl:
            kb = (n - 1) * L + bpts[z]
            if z == 0 and n == 1:
                continue                       # lap-1 first segment is handled separately
            ka = (n - 1) * L + bpts[z - 1] if z > 0 else (n - 2) * L + bpts[-1]
            if ka < 0 or kb > G["key"].max():
                continue
            kend = ((n - 1) * L + merged[z - 1][1] + 1) if z > 0 else ((n - 2) * L + merged[-1][1] + 1)
            tfs.append(at(G["t"], kb) - at(G["t"], kend))
            segs_z[z].append((ka, kb)); ts.append(at(G["t"], kb) - at(G["t"], ka)); es.append(at(G["e"], kb) - at(G["e"], ka))
            m = (G["key"] >= ka) & (G["key"] < kb); pks.append(G["pw"][m].max() if m.any() else 0.0)
            tb = at(G["t"], kb); vb.append(at(G["v"], kb))
            for j, d in enumerate(D):
                ta = tb - d
                kk = np.interp(ta, G["t"], G["key"])
                dE[used, j] = at(cum_pos, kb) - at(cum_pos, kk)
                vs[used, j] = at(G["v"], kk); sb[used, j] = kb - kk
            used += 1
        if z == 0:
            pass
        t_free[z] = np.mean(tfs)
        t_seg[z] = np.mean(ts); e_seg[z] = np.mean(es); p_peak[z] = np.max(pks)
        dEs[z] = dE[:used].mean(0); v_s[z] = vs[:used].mean(0); s_b[z] = sb[:used].mean(0)
        v_end_b[z] = np.mean(vb)

    # first segment of the race starts from the first sample, not from the previous zone
    first = dict(t=at(G["t"], (1 - 1) * L + bpts[0]) - G["t"][0],
                 e=at(G["e"], bpts[0]) - G["e"][0])
    # tail after the last decision of lap 22 (finish line)
    kb = (p["n_laps"] - 1) * L + bpts[-1]; kend = G["key"].max()
    mt = G["key"] >= kb
    tail = dict(t=G["t"][-1] - at(G["t"], kb), e=G["e"][-1] - at(G["e"], kb), pk=float(G["pw"][mt].max()))

    kreg = np.zeros(Z)
    for z, (za, zb) in enumerate(merged):
        ks = []
        for n in cl:
            ka_, kb_ = (n - 1) * L + za, (n - 1) * L + zb + 1
            m_ = (G["key"] >= ka_) & (G["key"] < kb_)
            if m_.sum() < 3: continue
            v0_, v1_ = np.interp(ka_, G["key"], G["v"]), np.interp(kb_, G["key"], G["v"])
            ks.append(-np.minimum(G["pw"][m_], 0).sum() * 0.1 / 3.6 / max(v0_ ** 2 - v1_ ** 2, 1.0))
        kreg[z] = np.mean(ks)
    # action tables: a = ci*nJ + j   (ci = cruise power cap index, j = lift duration index)
    caps = np.array(p["caps_kw"], float); C = len(caps); nJ = len(D); A = C * nJ
    dt = np.zeros((Z, A)); de = np.zeros((Z, A)); pk = np.zeros((Z, C))
    for z in range(Z):
        for ci, cap in enumerate(caps):
            pk[z, ci] = p_peak[z] * (1.0 - cap)
            ex_t, ex_e, dv_end = [], [], []
            for (ka, kb) in segs_z[z]:
                m = (G["key"] >= ka) & (G["key"] < kb)
                P_, v_ = G["pw"][m], np.maximum(G["v"][m], 5.0)
                pex = np.maximum(P_, 0.0) * cap
                dv, et = 0.0, 0.0
                for i in range(len(P_)):
                    dv = max(dv - p["eta_drive"] * pex[i] * 1000.0 / (p["mass"] * v_[i]) * 0.1, -0.5 * v_[i])
                    et += 0.1 * (v_[i] / (v_[i] + dv) - 1.0)
                ex_t.append(et); ex_e.append(pex.sum() * 0.1 / 3.6); dv_end.append(dv)
            cap_t, cap_e, cap_dv = np.mean(ex_t), np.mean(ex_e), np.mean(dv_end)
            for j, d in enumerate(D):
                if d > 0:
                    v_e, s_c = coast(max(v_s[z, j], 3.0), d, p)
                    deficit = max(s_b[z, j] - s_c, 0.0)
                    lift_t = p["k_time"] * deficit / (0.5 * (v_s[z, j] + v_e))
                    # energy that the lift removes, given the cap already limits power
                    sv = []
                    for (ka, kb) in segs_z[z]:
                        tb = np.interp(kb, G["key"], G["t"])
                        mm = (G["key"] < kb) & (G["t"] >= tb - d) & (G["key"] >= ka)
                        pw_ = np.maximum(G["pw"][mm], 0.0)
                        sv.append(pw_.sum() * (1.0 - cap) * 0.1 / 3.6)
                    lift_e = p["k_energy"] * np.mean(sv)
                else:
                    v_e, lift_t, lift_e = v_end_b[z], 0.0, 0.0
                v_fin = max(v_e + cap_dv, 1.0)
                regen_loss = kreg[z] * max(v_end_b[z] ** 2 - v_fin ** 2, 0.0) if (d > 0 or cap_dv < 0) else 0.0   # regen forgone at lower brake-entry speed
                if d > p["max_lift_frac"] * t_free[z]:         # lift must fit between the previous braking zone and this one
                    dt[z, ci * nJ + j] = 1e6; de[z, ci * nJ + j] = 1e6
                    continue
                dt[z, ci * nJ + j] = t_seg[z] + p["k_dtime"] * cap_t + lift_t
                de[z, ci * nJ + j] = max(e_seg[z] - cap_e - lift_e + regen_loss, 0.0)

    # per-decision tables (k = lap*Z + zone); decision 0 starts from the race start, not the previous zone
    K = Z * p["n_laps"]
    dtK = np.tile(dt, (p["n_laps"], 1)); deK = np.tile(de, (p["n_laps"], 1))
    dtK[0] = first["t"] + (dt[0] - t_seg[0]); deK[0] = np.maximum(first["e"] + (de[0] - e_seg[0]), 0.0)

    # SoC <-> cumulative energy (monotone), OCV/R fit on unclamped samples
    ce = np.maximum.accumulate(ds["cum_energy_kwh"].values * 1000.0)
    sc = np.minimum.accumulate(ds["soc_pct"].values)
    u = np.concatenate([[True], np.diff(ce) > 1e-9]); ce_u, sc_u = ce[u], sc[u]
    E2 = float(np.interp(p["soc_reserve"], sc_u[::-1], ce_u[::-1]))        # Wh consumed at 2% SoC
    ok = (ds["bus_voltage_v"] > p["v_cut"] + 0.5).values
    ok = ok & (ds["soc_pct"].values < 35.0)             # the constraint only binds at low SoC
    X = np.c_[np.vander(ds["soc_pct"].values[ok], 3), ds["bus_current_a"].values[ok]]
    coef = np.linalg.lstsq(X, ds["bus_voltage_v"].values[ok], rcond=None)[0]
    rmse = float(np.sqrt(np.mean((X @ coef - ds["bus_voltage_v"].values[ok]) ** 2)))
    return dict(Z=Z, D=D, zones=merged, bpts=bpts, L=L, t_seg=t_seg, e_seg=e_seg, p_peak=p_peak,
                dt=dt, de=de, t_free=t_free, kreg=kreg, pk=pk, caps=caps, nJ=nJ, A=A, dtK=dtK, deK=deK, first=first, tail=tail, ce_u=ce_u, sc_u=sc_u, E2=E2,
                ocv_coef=coef[:3], r_pack=float(-coef[3]), v_rmse=rmse, laps=laps, G=G)


def soc_of_E(M, E_rem):
    """SoC [%] when E_rem Wh remain above the reserve."""
    return np.interp(M["E2"] - E_rem, M["ce_u"], M["sc_u"])


def ocv_of(M, soc):
    """Fit valid for SoC < 35%; above that the cutoff never binds, so clamp (conservative)."""
    return np.polyval(M["ocv_coef"], np.minimum(soc, 35.0))


def vmask(M, soc, p_kw, r_scale=1.0):
    ocv = ocv_of(M, soc)
    return pack_voltage(ocv, np.minimum(p_kw, P["p_max_kw"]), M["r_pack"] * r_scale) >= P["v_cut"] + P["v_margin"]


# ------------------------------- Bellman solver --------------------------------
def solve(M, r_scale=1.0, e_margin_wh=0.0, e_inflate=None, use_voltage=True, cap_idx=None, p=P):
    e_inflate = p["e_inflate"] if e_inflate is None else e_inflate
    Z, A, nJ = M["Z"], M["A"], M["nJ"]
    K = Z * p["n_laps"]
    nb = int(M["E2"] / p["e_bin_wh"]) + 1
    E_axis = np.arange(nb) * p["e_bin_wh"]
    soc_axis = soc_of_E(M, E_axis)
    de_bins = np.ceil(M["deK"] * (1.0 + e_inflate) / p["e_bin_wh"] - 1e-9).astype(int)   # (K, A) conservative rounding
    C = len(M["caps"])
    masks = np.stack([[vmask(M, soc_axis, M["pk"][z, c], r_scale) if use_voltage else np.ones(nb, bool)
                       for c in range(C)] for z in range(Z)])   # (Z, C, nb)
    allowed = [a for a in range(A) if cap_idx is None or (a // nJ) in cap_idx]
    tail_bins = max(int(np.ceil((M["tail"]["e"] + e_margin_wh) / p["e_bin_wh"])), 0)
    ok_tail = np.arange(nb) >= tail_bins
    if use_voltage:
        ok_tail &= vmask(M, soc_axis[np.maximum(np.arange(nb) - tail_bins, 0)], M["tail"]["pk"], r_scale)
    J = np.where(ok_tail, M["tail"]["t"], np.inf)
    pol = np.zeros((K, nb), np.uint16)
    idx = np.arange(nb)
    for k in range(K - 1, -1, -1):
        z = k % Z
        best = np.full(nb, np.inf); arg = np.zeros(nb, np.uint16)
        for a_ in allowed:
            nxt = idx - de_bins[k, a_]
            okk = nxt >= 0
            cand = np.full(nb, np.inf); cand[okk] = M["dtK"][k, a_] + J[nxt[okk]]
            cand[okk & ~masks[z, a_ // nJ][np.maximum(nxt, 0)]] = np.inf      # voltage at the end-of-segment energy
            cand[okk & ~masks[z, a_ // nJ]] = np.inf                           # and at the start
            b = cand < best; best[b] = cand[b]; arg[b] = a_
        # fallback for states with no feasible action (e.g. noise pushed the car below the plan):
        # derate -> the valid action that uses the least energy (and lowest power cap)
        valid = [a_ for a_ in allowed if M["dtK"][k, a_] < 1e5]
        a_safe = min(valid, key=lambda a_: (M["deK"][k, a_], M["pk"][z, a_ // nJ]))
        arg[~np.isfinite(best)] = a_safe
        J = best; pol[k] = arg
    return dict(J0=J, pol=pol, nb=nb, K=K, E_axis=E_axis, soc_axis=soc_axis, de_bins=de_bins)


def solve_energy_only(M, p=P):
    return solve(M, use_voltage=False, e_inflate=0.0, p=p)


# ------------------------------- simulation ------------------------------------
def rollout(M, sol, mode="dp", pattern=None, acts=None, static_d=1.0, noise=0.0, e_pre_frac=0.0, r_true=1.0, seed=0, p=P):
    """Forward simulation. e_pre_frac burns that fraction of the usable energy before lap 1 (aggressive start).
    Voltage is evaluated with r_true*R (truth may differ from the planning model)."""
    rng = np.random.default_rng(seed)
    D, Z, K, nJ = M["D"], M["Z"], sol["K"], M["nJ"]
    E = M["E2"] * (1 - e_pre_frac)
    t = 0.0; vmin = 1e9; lifts = []; capsel = []; per_lap = []
    j_static = int(np.argmin(np.abs(D - static_d)))   # cap index 0 -> action index = lift index
    for k in range(K):
        z = k % Z
        i = int(np.clip(np.floor(E / p["e_bin_wh"]), 0, sol["nb"] - 1))
        j = 0 if mode == "flat" else (j_static if mode == "static" else (int(pattern[z]) if mode == "pattern" else (int(acts[k]) if mode == "seq" else int(sol["pol"][k, i]))))
        if mode == "static":
            while j > 0 and M["dtK"][k, j] > 1e5: j -= 1      # clip lift to what fits in the segment
        e_used = M["deK"][k, j] * (1 + noise * rng.standard_normal())
        t += M["dtK"][k, j]; E -= e_used
        # voltage sag at this segment's peak power, evaluated at the end-of-segment (lower) energy
        soc = float(soc_of_E(M, max(E, 0.0)))
        v = float(pack_voltage(ocv_of(M, soc), min(M["pk"][z, j // nJ], p["p_max_kw"]), M["r_pack"] * r_true))
        vmin = min(vmin, v)
        lifts.append(D[j % nJ]); capsel.append(j // nJ)
        if z == Z - 1:
            per_lap.append((E, t))
    E -= M["tail"]["e"]; t += M["tail"]["t"]
    soc_t = float(soc_of_E(M, max(E, 0.0)))
    vmin = min(vmin, float(pack_voltage(ocv_of(M, soc_t), min(M["tail"]["pk"], p["p_max_kw"]), M["r_pack"] * r_true)))
    soc_end = float(soc_of_E(M, max(E, 0.0))) if E > 0 else float(np.interp(M["E2"] - E, M["ce_u"], M["sc_u"]))
    lifts = np.array(lifts); capsel = np.array(capsel)
    return dict(time=t, soc_end=soc_end, E_left_wh=E, vmin=vmin,
                feasible=bool(E >= 0 and vmin >= p["v_cut"] - 1e-6),
                n_lifts=int((lifts > 0).sum()), lift_s=float(lifts.sum()), n_cap=int((capsel > 0).sum()), lifts=lifts, caps=capsel, per_lap=per_lap)


def best_periodic_pattern(M, sol, lift_only=False, p=P):
    """Fairest 'static' benchmark: a lift pattern d_z (per zone) repeated identically every lap.
    For each per-lap energy budget, pick the min-time pattern by a one-lap DP; keep the best feasible one."""
    Z, D = M["Z"], M["D"]
    best = None
    lap_e0 = M["de"][:, 0].sum(); A = M["A"]
    for budget in np.arange(lap_e0, lap_e0 * 0.4, -2.0):
        nb = int(budget) + 1
        J = np.full(nb, np.inf); J[0] = 0.0; choice = []
        Jn = [J]
        for z in range(Z):
            Jz = np.full(nb, np.inf); ch = np.zeros(nb, int)
            for j in range(M["nJ"] if lift_only else A):
                c = int(round(M["de"][z, j]))
                if c >= nb: continue
                cand = np.full(nb, np.inf); cand[c:] = Jn[-1][:nb - c] + M["dt"][z, j]
                b = cand < Jz; Jz[b] = cand[b]; ch[b] = j
            choice.append(ch); Jn.append(Jz)
        e_end = int(np.argmin(Jn[-1]))
        if not np.isfinite(Jn[-1][e_end]): continue
        pat = np.zeros(Z, int); e = e_end
        for z in range(Z - 1, -1, -1):
            j = choice[z][e]; pat[z] = j; e -= int(round(M["de"][z, j]))
        r = rollout(M, sol, "pattern", pattern=pat)
        if r["feasible"] and (best is None or r["time"] < best["time"]):
            best = r; best["pattern"] = pat
    return best


def fmt(name, r):
    flag = "OK " if r["feasible"] else "FAIL"
    return (f"{name:<40} {r['time']:8.1f}s  SoC_end {r['soc_end']:5.2f}%  Vmin {r['vmin']:6.1f}V  "
            f"lifts {r['n_lifts']:3d} lift-s {r['lift_s']:6.1f} caps {r['n_cap']:3d}  {flag}")


# ------------------------------- validation ------------------------------------
def validation(track, ds_csv):
    """Fit baseline on laps 1-7, predict laps 8-14 lap time and energy (held-out)."""
    A = build_model(track, ds_csv, cal_laps=range(1, 8))
    B = build_model(track, ds_csv, cal_laps=range(8, 15))
    t_err = (A["t_seg"].sum() - B["t_seg"].sum()) / B["t_seg"].sum() * 100
    e_err = (A["e_seg"].sum() - B["e_seg"].sum()) / B["e_seg"].sum() * 100
    seg_t = np.mean(np.abs(A["t_seg"] - B["t_seg"]) / B["t_seg"]) * 100
    seg_e = np.mean(np.abs(A["e_seg"] - B["e_seg"]) / np.maximum(np.abs(B["e_seg"]), 5)) * 100
    return dict(lap_time_err_pct=float(t_err), lap_energy_err_pct=float(e_err),
                seg_time_mape=float(seg_t), seg_energy_mape=float(seg_e))


def voltage_holdout(ds_csv):
    """Out-of-sample check of the V = OCV(soc) - R*I model: fit on laps 11-13, test on laps 14-15 (unclamped samples)."""
    d = pd.read_csv(ds_csv)
    ok = (d["bus_voltage_v"] > P["v_cut"] + 0.5) & (d["soc_pct"] < 35)
    tr_, te_ = d[ok & d["lap"].between(11, 13)], d[ok & d["lap"].between(14, 15)]
    f = lambda x: np.c_[np.vander(x["soc_pct"].values, 3), x["bus_current_a"].values]
    c = np.linalg.lstsq(f(tr_), tr_["bus_voltage_v"].values, rcond=None)[0]
    res = f(te_) @ c - te_["bus_voltage_v"].values
    hi = te_["bus_current_a"].values > 100
    return dict(rmse=float(np.sqrt(np.mean(res ** 2))), bias=float(res.mean()),
                max_over=float(res.max()), hi_current_bias=float(res[hi].mean()) if hi.any() else None, n=int(len(te_)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--track", default="/mnt/user-data/uploads/track.csv")
    ap.add_argument("--ds", default="/mnt/user-data/uploads/BC_Hacks_unmanaged_energy.csv")
    ap.add_argument("--outdir", default="/mnt/user-data/outputs")
    ap.add_argument("--k_time", type=float, default=1.0)
    ap.add_argument("--k_dtime", type=float, default=1.0)
    ap.add_argument("--k_energy", type=float, default=1.0)
    a = ap.parse_args()

    P["k_time"] = a.k_time; P["k_dtime"] = a.k_dtime; P["k_energy"] = a.k_energy
    M = build_model(a.track, a.ds)
    print(f"Zones/lap after merge: {M['Z']}  {[tuple(map(int, z)) for z in M['zones']]}")
    print(f"Baseline lap: {M['t_seg'].sum():.1f}s, net energy/lap {M['e_seg'].sum():.0f} Wh")
    print(f"Usable energy to 2% SoC: {M['E2']:.0f} Wh | needed flat-out ~ {M['e_seg'].sum()*22:.0f} Wh "
          f"({100*(M['e_seg'].sum()*22/M['E2']-1):.0f}% over budget)")
    print(f"Pack fit: R = {M['r_pack']*1000:.0f} mOhm, OCV/V rmse {M['v_rmse']:.1f} V\n")

    t0 = time.time(); sol = solve(M); t_solve = time.time() - t0
    sol_e = solve_energy_only(M)
    sol_l = solve(M, cap_idx=[0])                      # lift-only DP, for comparison
    print(f"DP solved in {t_solve:.2f}s : K={sol['K']} decisions x {sol['nb']} energy bins x {len(M['D'])} actions\n")

    res = {}
    res["flat"] = rollout(M, sol, "flat")
    best = None
    for d in M["D"][1:]:
        r = rollout(M, sol, "static", static_d=d)
        if r["feasible"] and (best is None or r["time"] < best["time"]): best = r; best["d"] = d
    res["static"] = best
    res["dp"] = rollout(M, sol, "dp")
    res["dp_lift_only"] = rollout(M, sol_l, "dp")
    res["periodic_lift_only"] = best_periodic_pattern(M, sol, lift_only=True)
    res["periodic"] = best_periodic_pattern(M, sol)
    res["dp_energy_only"] = rollout(M, sol_e, "dp")
    print("=== NOMINAL ==="); print(fmt("Flat-out (no lift)", res["flat"]))
    if best: print(fmt(f"Uniform lift, every zone d={best['d']}s", best))
    if res["periodic"]: print(fmt("Best repeating pattern (lift+cap)", res["periodic"]))
    if res["periodic_lift_only"]: print(fmt("Best repeating pattern (lift only)", res["periodic_lift_only"]))
    print(fmt("Bellman DP (lift only)", res["dp_lift_only"]))
    print(fmt("Bellman DP (lift + power cap)", res["dp"])); print(fmt("DP energy-only (lower bound)", res["dp_energy_only"]))

    print("\n=== ADAPTIVITY / ROBUSTNESS ===")
    stress = {}
    stress["aggr_start_3pct"] = rollout(M, sol, "dp", e_pre_frac=0.03)
    stress["aggr_start_3pct_static"] = rollout(M, sol, "static", static_d=best["d"], e_pre_frac=0.03)
    if res["periodic"]:
        pp = res["periodic"]["pattern"]
        stress["aggr_start_3pct_pattern"] = rollout(M, sol, "pattern", pattern=pp, e_pre_frac=0.03)
        stress["noise5_pattern"] = rollout(M, sol, "pattern", pattern=pp, noise=0.05, seed=1)
    stress["noise5"] = rollout(M, sol, "dp", noise=0.05, seed=1)
    stress["noise5_static"] = rollout(M, sol, "static", static_d=best["d"], noise=0.05, seed=1)
    stress["R_x1.5_nominal_plan"] = rollout(M, sol, "dp", r_true=1.5)
    sol_r = solve(M, r_scale=1.5)
    stress["R_x1.5_robust_plan"] = rollout(M, sol_r, "dp", r_true=1.5)
    for k, v in stress.items(): print(fmt(k, v))
    mc = [rollout(M, sol, "dp", noise=0.05, seed=s)["time"] for s in range(50)]
    mf = [rollout(M, sol, "dp", noise=0.05, seed=s)["feasible"] for s in range(50)]
    print(f"Monte-Carlo (50 seeds, 5% energy noise): mean {np.mean(mc):.1f}s std {np.std(mc):.2f}s "
          f"feasible {100*np.mean(mf):.0f}%")

    vh = voltage_holdout(a.ds)
    print(f"\n=== VOLTAGE MODEL, OUT-OF-SAMPLE (fit laps 11-13, test 14-15, n={vh['n']}) ===")
    print(f"rmse {vh['rmse']:.1f} V | bias {vh['bias']:+.1f} V | worst over-prediction {vh['max_over']:.1f} V | high-current bias {vh['hi_current_bias']:+.1f} V")
    print("\n=== VOLTAGE-MARGIN TRADE-OFF (DP lift+cap, nominal) ===")
    for mg in (0.0, 5.0, 10.0, 15.0):
        P["v_margin"] = mg; so = solve(M); r = rollout(M, so, "dp")
        print(fmt(f"margin {mg:.0f} V", r))
    P["v_margin"] = 10.0
    print("\n=== MODEL VALIDATION (baseline only; fit laps 1-7, test laps 8-14) ===")
    val = validation(a.track, a.ds)
    for k, v in val.items(): print(f"{k:<22} {v:6.2f}")
    print(f"Voltage model rmse: {M['v_rmse']:.1f} V")

    base_t = res["static"]["time"]; dp_t = res["dp"]["time"]
    print(f"\n=== HEADLINE ===\nDP vs uniform static lift:   {base_t - dp_t:+.2f}s ({100*(base_t-dp_t)/base_t:+.2f}%)")
    if res["periodic"]:
        pt = res["periodic"]["time"]
        print(f"DP vs best repeating pattern: {pt - dp_t:+.2f}s ({100*(pt-dp_t)/pt:+.2f}%)")
    print(f"DP lift+cap vs DP lift-only:   {res['dp_lift_only']['time'] - dp_t:+.2f}s")
    print(f"DP vs energy-only bound: {dp_t - res['dp_energy_only']['time']:+.2f}s")

    # outputs
    sched = res["dp"]["lifts"].reshape(P["n_laps"], M["Z"])
    pd.DataFrame(sched, index=np.arange(1, 23), columns=[f"zone{z+1}@{int(M['bpts'][z])}m" for z in range(M["Z"])]
                 ).to_csv(f"{a.outdir}/lift_schedule.csv", index_label="lap")
    pd.DataFrame(M["caps"][res["dp"]["caps"]].reshape(P["n_laps"], M["Z"]), index=np.arange(1, 23),
                 columns=[f"zone{z+1}@{int(M['bpts'][z])}m" for z in range(M["Z"])]).to_csv(f"{a.outdir}/cap_schedule_kw.csv", index_label="lap")
    np.savez(f"{a.outdir}/policy.npz", policy=sol["pol"], durations=M["D"], E_axis=sol["E_axis"], zones=M["Z"])
    summary = {k: {kk: (float(vv) if np.isscalar(vv) else None) for kk, vv in v.items() if kk not in ("lifts", "caps", "per_lap", "pattern")}
               for k, v in {**res, **stress}.items() if v}
    summary.update(validation=val, solve_seconds=t_solve, usable_wh=M["E2"], r_mohm=M["r_pack"] * 1000,
                   v_rmse=M["v_rmse"], zones=M["Z"])
    json.dump(summary, open(f"{a.outdir}/metrics.json", "w"), indent=2)

    try:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 3, figsize=(15, 4))
        im = ax[0].imshow(sched.T, aspect="auto", cmap="viridis"); ax[0].set_title("DP lift duration [s]")
        ax[0].set_xlabel("lap"); ax[0].set_ylabel("zone"); plt.colorbar(im, ax=ax[0])
        for nm, r in (("DP lift+cap", res["dp"]), ("DP lift only", res["dp_lift_only"]), ("Uniform static", res["static"])):
            e = [x[0] for x in r["per_lap"]]
            ax[1].plot(range(1, 23), [soc_of_E(M, max(v, 0)) for v in e], label=nm)
        ax[1].axhline(2, color="r", ls="--"); ax[1].set_title("SoC at end of each lap [%]"); ax[1].legend()
        ax[1].set_xlabel("lap")
        ax[2].plot(range(1, 23), sched.sum(1)); ax[2].set_title("Total lift time per lap [s]"); ax[2].set_xlabel("lap")
        plt.tight_layout(); plt.savefig(f"{a.outdir}/dp_results.png", dpi=120)
    except Exception as ex:
        print("plot skipped:", ex)


if __name__ == "__main__":
    main()