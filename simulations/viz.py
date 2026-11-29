"""Strategy dashboard for the point-mass endurance simulator.

Runs a strategy (module name from simulations.strategies, or a path to a .py file exposing step(telemetry, track))
through simulate() and draws one dashboard:

  1. Track map (schematic, rebuilt from curvature), coloured by reference speed, with the selected lap's lift cues
     (green) and braking (red) overlaid
  2. Speed profile of one lap: reference, driven speed, cue windows, braking zones
  3. Lap x distance cue map for the WHOLE race: drive / LIFT / brake, so you can see when the policy lifts
  4. Per-lap time and total cue time
  5. SoC vs time (2% reserve), terminal voltage vs time (392 V cutoff), DC power vs time
  A grey baseline (no cues) is overlaid for comparison.

Also writes cue_schedule.csv (every lift interval: lap, start m, end m, length) and metrics.json.

    python -m simulations.viz --track data/track.csv --strategy v3_bellman_budget_guard --ir 1.25 --v-noise 3.5
    python -m simulations.viz --strategy my_team.py --lap 12 --outdir out
"""
import argparse
import importlib.util
import json
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import LineCollection
from matplotlib.colors import BoundaryNorm, ListedColormap
from matplotlib.patches import Patch

from .point_mass import DT, LAPS, Track, simulate
from .vehicle import PACK

C_DRIVE, C_LIFT, C_BRAKE = "#dfe6ee", "#06b27a", "#e0453a"
SPEED_SCALE = 0.965


# ----------------------------------------------------------------------------- helpers
def load_step(arg):
    """Return a fresh step function. `arg` is a strategy name or a path to a .py file."""
    if os.path.isfile(arg):
        spec = importlib.util.spec_from_file_location("team_strategy", arg)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    else:
        from . import strategies as S
        mod = S.load(arg)
    if not hasattr(mod, "step"):
        raise AttributeError(f"{arg} has no step(telemetry, track)")
    return mod.step


def track_xy(trk):
    """Schematic x,y (1 m per sample) from signed curvature. Forced to close; shape is approximate."""
    k = np.nan_to_num(trk.df["curvature_inv_m"].values.astype(float))
    h = np.cumsum(k)
    if abs(h[-1]) > 0.5:
        h = h * (2 * np.pi * np.sign(h[-1]) / h[-1])      # one full turn around the loop
    x, y = np.cumsum(np.cos(h)), np.cumsum(np.sin(h))
    ramp = np.arange(1, len(x) + 1) / len(x)
    return x - x[-1] * ramp, y - y[-1] * ramp


def lap_grid(tr, trk, laps=LAPS):
    """laps x track-metre grid: -1 not driven, 0 drive, 1 lift cue, 2 braking."""
    g = np.full((laps, trk.n), -1, int)
    lap = tr["lap"].values.astype(int) - 1
    idx = np.clip(np.round(tr["lap_dist"].values).astype(int), 0, trk.n - 1)
    val = np.where(tr["brake"].values > 0, 2, np.where(tr["cue"].values > 0, 1, 0))
    for i in range(len(lap)):
        end = idx[i] + 1
        if i + 1 < len(lap) and lap[i + 1] == lap[i] and idx[i + 1] > idx[i]:
            end = idx[i + 1]
        g[lap[i], idx[i]:end] = np.maximum(g[lap[i], idx[i]:end], val[i])
    return g


def cue_intervals(grid):
    rows = []
    for l in range(grid.shape[0]):
        m = np.r_[0, (grid[l] == 1).astype(int), 0]
        d = np.diff(m)
        for a, b in zip(np.where(d == 1)[0], np.where(d == -1)[0]):
            rows.append(dict(lap=l + 1, start_m=int(a), end_m=int(b), length_m=int(b - a)))
    return rows


def per_lap(tr):
    out = []
    for lap, g in tr.groupby("lap"):
        out.append(dict(lap=int(lap), time=float(g["t"].max() - g["t"].min() + DT),
                        cue_s=float(g["cue"].sum() * DT), energy_wh=float(g["P"].sum() * DT / 3.6)))
    return out


def default_lap(grid):
    done = [l for l in range(grid.shape[0]) if grid[l, -3:].max() >= 0]
    with_cue = [l for l in done if (grid[l] == 1).any()]
    pick = with_cue or done or [0]
    return pick[-1] + 1


def shade(ax, x, mask, color, alpha, label=None):
    ax.fill_between(x, 0, 1, where=mask, color=color, alpha=alpha, transform=ax.get_xaxis_transform(),
                    step="mid", label=label, lw=0)


# ----------------------------------------------------------------------------- dashboard
def dashboard(trk, r, base, name, lap_sel, path):
    tr = r["trace"]
    grid = lap_grid(tr, trk)
    lap_sel = lap_sel or default_lap(grid)
    row = grid[lap_sel - 1]
    xd = np.arange(trk.n)
    pl = per_lap(tr)
    pl_b = per_lap(base["trace"]) if base else None

    fig = plt.figure(figsize=(17, 11.5), dpi=120)
    gs = fig.add_gridspec(3, 3, hspace=0.38, wspace=0.26)

    # 1) track map
    ax = fig.add_subplot(gs[0, 0])
    x, y = track_xy(trk)
    pts = np.c_[x, y].reshape(-1, 1, 2)
    lc = LineCollection(np.concatenate([pts[:-1], pts[1:]], 1), cmap="viridis", linewidths=5)
    lc.set_array(trk.vref[:-1] * 3.6)
    ax.add_collection(lc)
    fig.colorbar(lc, ax=ax, fraction=0.046, pad=0.02, label="reference speed [km/h]")
    for v, c, s in ((1, C_LIFT, 26), (2, C_BRAKE, 16)):
        m = row == v
        ax.scatter(x[m], y[m], s=s, color=c, zorder=3)
    ax.scatter([x[0]], [y[0]], marker="s", s=60, color="k", zorder=4)
    for d in range(0, trk.n, 100):
        ax.annotate(f"{d}", (x[d], y[d]), fontsize=6, color="gray")
    ax.set_aspect("equal"); ax.autoscale_view(); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(f"Track, lap {lap_sel} (green lift, red brake)", fontsize=10)

    # 2) one-lap speed profile
    ax = fig.add_subplot(gs[0, 1:])
    lt = tr[tr["lap"] == lap_sel]
    ax.plot(xd, trk.vref * 3.6, color="gray", lw=1, ls=":", label="reference")
    ax.plot(xd, SPEED_SCALE * trk.vref * 3.6, color="gray", lw=1, label="driver target")
    ax.plot(lt["lap_dist"], lt["speed"], color="#1f6feb", lw=2, label="driven speed")
    if base:
        bt = base["trace"]; bt = bt[bt["lap"] == lap_sel]
        ax.plot(bt["lap_dist"], bt["speed"], color="k", lw=1, alpha=0.5, ls="--", label="baseline (no cues)")
    shade(ax, xd, row == 1, C_LIFT, 0.30, "lift cue")
    shade(ax, xd, trk.df["braking_zone"].values > 0, C_BRAKE, 0.12, "braking zone")
    ax.set_xlim(0, trk.n); ax.set_xlabel("lap distance [m]"); ax.set_ylabel("speed [km/h]")
    ax.set_title(f"Lap {lap_sel}: speed profile and cue windows"); ax.legend(ncol=5, fontsize=8, loc="lower center")

    # 3) cue map, whole race
    ax = fig.add_subplot(gs[1, 0:2])
    cm = ListedColormap(["white", C_DRIVE, C_LIFT, C_BRAKE])
    ax.imshow(grid, aspect="auto", cmap=cm,
              norm=BoundaryNorm([-1.5, -0.5, 0.5, 1.5, 2.5], 4), extent=[0, trk.n, grid.shape[0] + 0.5, 0.5],
              interpolation="nearest")
    ax.set_xlabel("lap distance [m]"); ax.set_ylabel("lap"); ax.set_title("When to lift: cue map over the race")
    ax.legend(handles=[Patch(color=C_DRIVE, label="drive"), Patch(color=C_LIFT, label="LIFT cue"),
                       Patch(color=C_BRAKE, label="brake")], ncol=3, fontsize=8, loc="upper center",
              bbox_to_anchor=(0.5, -0.22))

    # 4) per-lap time and cue seconds
    ax = fig.add_subplot(gs[1, 2])
    laps = [p["lap"] for p in pl]
    ax.bar(laps, [p["cue_s"] for p in pl], color=C_LIFT, alpha=0.8, label="cue time [s]")
    ax.set_xlabel("lap"); ax.set_ylabel("cue time per lap [s]")
    a2 = ax.twinx()
    a2.plot(laps, [p["time"] for p in pl], color="#1f6feb", marker="o", ms=3, label="lap time")
    if pl_b:
        a2.plot([p["lap"] for p in pl_b], [p["time"] for p in pl_b], color="k", ls="--", alpha=0.5, label="baseline")
    a2.set_ylabel("lap time [s]"); ax.set_title("Per-lap cue time and lap time")
    h1, l1 = ax.get_legend_handles_labels(); h2, l2 = a2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, fontsize=7, loc="lower center", ncol=3)

    # 5) SoC, voltage, power
    ax = fig.add_subplot(gs[2, 0])
    if base: ax.plot(base["trace"]["t"], base["trace"]["soc"], color="gray", lw=1.3, label="baseline")
    ax.plot(tr["t"], tr["soc"], color="#1f6feb", lw=1.8, label=name)
    ax.axhline(PACK["soc_reserve_pct"], color="orange", ls="--", label="2% reserve")
    ax.set_xlabel("time [s]"); ax.set_ylabel("SoC [%]"); ax.set_title("State of charge"); ax.legend(fontsize=8)

    ax = fig.add_subplot(gs[2, 1])
    if base: ax.plot(base["trace"]["t"], base["trace"]["V"], color="gray", lw=0.7, label="baseline")
    ax.plot(tr["t"], tr["V"], color="#1f6feb", lw=0.8, label=name)
    ax.axhline(PACK["v_cutoff"], color="orange", ls="--", label="392 V cutoff")
    ax.set_xlabel("time [s]"); ax.set_ylabel("terminal voltage [V]"); ax.set_title("Voltage sag"); ax.legend(fontsize=8)

    ax = fig.add_subplot(gs[2, 2])
    if base: ax.plot(base["trace"]["t"], base["trace"]["P"], color="gray", lw=0.5, alpha=0.6, label="baseline")
    ax.plot(tr["t"], tr["P"], color="#1f6feb", lw=0.5, alpha=0.9, label=name)
    ax.axhline(75.0, color="orange", ls="--", label="75 kW limit")
    ax.set_xlabel("time [s]"); ax.set_ylabel("DC power [kW]"); ax.set_title("Power"); ax.legend(fontsize=8)

    status = "FINISHED" if r["finished"] else f"DNF/FAIL: {r['dnf']}"
    s = (f"{name}  |  time {r['time_s']:.1f}s  final SoC {r['final_soc']:.2f}%  min V {r['min_v']:.1f}V  "
         f"peak {r['max_p_kw']:.1f}kW  laps {r['laps']}  |  {status}")
    if base:
        s += f"\nvs baseline: {r['time_s'] - base['time_s']:+.1f}s, SoC {r['final_soc'] - base['final_soc']:+.2f}%"
    fig.suptitle(s, fontsize=11, fontweight="bold")
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)
    return grid, lap_sel


# ----------------------------------------------------------------------------- CLI
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--track", default="data/track.csv")
    ap.add_argument("--strategy", default="v3_bellman_budget_guard", help="strategy name or path to .py")
    ap.add_argument("--ir", type=float, default=1.0, help="internal-resistance scale")
    ap.add_argument("--v-noise", type=float, default=0.0)
    ap.add_argument("--i-noise", type=float, default=0.0)
    ap.add_argument("--cap", type=float, default=66.0, help="default throttle cap %% (strategy may override)")
    ap.add_argument("--lap", type=int, default=None, help="lap to show in the speed panel (default: last with cues)")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--no-baseline", action="store_true")
    ap.add_argument("--outdir", default="viz_out")
    a = ap.parse_args()

    os.makedirs(a.outdir, exist_ok=True)
    trk = Track(a.track)
    kw = dict(ir_scale=a.ir, v_noise=a.v_noise, i_noise=a.i_noise, throttle_cap_pct=a.cap, seed=a.seed)
    r = simulate(trk, load_step(a.strategy), **kw)
    base = None if a.no_baseline else simulate(trk, lambda tel, t: {"lift_cue": 0}, **kw)

    name = os.path.basename(a.strategy).replace(".py", "")
    png = os.path.join(a.outdir, f"dashboard_{name}.png")
    grid, lap_sel = dashboard(trk, r, base, name, a.lap, png)

    iv = cue_intervals(grid)
    import pandas as pd
    pd.DataFrame(iv, columns=["lap", "start_m", "end_m", "length_m"]).to_csv(
        os.path.join(a.outdir, "cue_schedule.csv"), index=False)
    pd.DataFrame(per_lap(r["trace"])).to_csv(os.path.join(a.outdir, "per_lap.csv"), index=False)
    met = {k: (float(v) if isinstance(v, (int, float, np.floating)) else v) for k, v in r.items()
           if k not in ("trace", "dnf")}
    met.update(dnf=r["dnf"], n_cue_intervals=len(iv), total_cue_s=float(r["trace"]["cue"].sum() * DT),
               baseline=None if base is None else dict(time_s=base["time_s"], final_soc=base["final_soc"],
                                                       min_v=base["min_v"], finished=base["finished"]))
    json.dump(met, open(os.path.join(a.outdir, "metrics.json"), "w"), indent=2, default=str)

    print(f"{name}: time {r['time_s']:.1f}s | SoC {r['final_soc']:.2f}% | minV {r['min_v']:.1f}V | "
          f"{'FINISHED' if r['finished'] else 'FAIL ' + str(r['dnf'])}")
    if base:
        print(f"baseline: time {base['time_s']:.1f}s | SoC {base['final_soc']:.2f}% | minV {base['min_v']:.1f}V")
    print(f"{len(iv)} lift intervals, {met['total_cue_s']:.1f}s total  ->  {a.outdir}/ (png, cue_schedule.csv, per_lap.csv, metrics.json)")


if __name__ == "__main__":
    main()