#!/usr/bin/env python3
"""One command for the whole pipeline.

  python main.py                 # judge + point-mass sims + graphs + comparison table + ESP32 policy
  python main.py --skip-judge    # faster: point-mass only (judge results reused if present)
  python main.py --rebuild-policies --policy v3 --jobs 8

Outputs (results/):
  judge/<strategy>/            test.py's own Original-vs-Modified plots for every scenario
  judge_results.json           every judge score, per strategy and scenario
  figures/*.png                comparison graphs (time and lap axes, judge scores, time vs battery)
  comparison_table.md / .csv   scored comparison (time, efficiency, battery saved, judge score)
  parity/                      telemetry log + C-vs-Python cue agreement
and hardware/esp32_lift_cue/policy.h (the flashable policy).
"""
import argparse, json, os, sys, time, importlib.util
from multiprocessing import Pool
import numpy as np, pandas as pd
import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt

ROOT = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, ROOT)
from solver.config import POLICY_DIR
from simulations.point_mass import Track, simulate
from simulations import strategies as S

RES = os.path.join(ROOT, "results"); FIG = os.path.join(RES, "figures")
STRATS = S.NAMES
LABEL = {"no_cue_baseline": "No cues (baseline)", "ds1_flat_out": "1. Flat-out", "ds2_static_lift": "2. Static lift-and-coast",
         "ds3_hard_push_recover": "3. Hard push + recover", "ds4_high_ir_noisy": "4. High IR + noisy",
         "ds5_time_optimal": "5. Time-optimal fixed", "m6_bellman_time_min": "6. Model 6 (Bellman time-min)",
         "v3_bellman_budget_guard": "8. Bellman v3 (budget + guard)"}
COL = {"no_cue_baseline": "#888780", "ds1_flat_out": "#2a78d6", "ds2_static_lift": "#eb6834", "ds3_hard_push_recover": "#1baf7a",
       "ds4_high_ir_noisy": "#eda100", "ds5_time_optimal": "#e87ba4", "m6_bellman_time_min": "#008300", "v3_bellman_budget_guard": "#e34948"}


# ---------------------------------------------------------------- judge (test.py)
def _judge_one(name):
    import warnings; warnings.filterwarnings("ignore", category=SyntaxWarning)   # test.py has harmless escape warnings
    spec = importlib.util.spec_from_file_location("judge", os.path.join(ROOT, "judge", "test.py"))
    J = importlib.util.module_from_spec(spec); spec.loader.exec_module(J)
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()):
        rep = J.run_benchmark(os.path.join(ROOT, "simulations", "strategies", f"{name}.py"), data_dir=os.path.join(ROOT, "data"),
                              plots_dir=os.path.join(RES, "judge", name), public_only=True)
    return name, rep


def run_judge(jobs):
    names = ["no_cue_baseline"] + STRATS
    with Pool(min(jobs, len(names))) as pool:
        out = dict(pool.map(_judge_one, names))
    json.dump(out, open(os.path.join(RES, "judge_results.json"), "w"), indent=1)
    return out


# ---------------------------------------------------------------- point-mass
def run_sims():
    trk = Track(os.path.join(ROOT, "data", "track.csv")); out = {}
    for n in STRATS:
        mod = S.load(n); sc = getattr(mod, "SCENARIO", {})
        nominal = simulate(trk, mod.step, **sc)
        mod = S.load(n); weak = simulate(trk, mod.step, ir_scale=1.25, v_noise=3.5, i_noise=4.0)
        out[n] = dict(nominal=nominal, weak=weak, description=mod.DESCRIPTION)
        r = nominal
        print(f"  [sim] {LABEL[n]:32} {r['time_s']:7.1f} s  {r['energy_kwh']:.2f} kWh  SoC {r['final_soc']:5.1f}%  "
              f"min {r['min_v']:5.1f} V  {'DNF lap %d' % r['dnf']['lap'] if r['dnf'] else 'finish'} | weak: "
              f"{'DNF lap %d' % weak['dnf']['lap'] if weak['dnf'] else 'finish'}")
    return out


# ---------------------------------------------------------------- scoring
def fsae_points(rows):
    fin = [r for r in rows if r["finished"]]
    tmin = min(r["time"] for r in fin); tmax = 1.45 * tmin; co2 = lambda e: 0.65 * e
    co2min = min(co2(r["energy"]) for r in fin); L = 21.8647
    efmin = (tmin / tmax) * (co2min / (60.06 / 100 * L))
    ef = {r["key"]: (tmin / r["time"]) * (co2min / co2(r["energy"])) for r in fin}; efmax = max(ef.values())
    for r in rows:
        if r["finished"]:
            r["endurance"] = 250 * ((tmax / r["time"]) - 1) / ((tmax / tmin) - 1) + 25 if r["time"] < tmax else 25
            r["efficiency"] = 100 * ((efmin / ef[r["key"]]) - 1) / ((efmin / efmax) - 1)
        else:
            r["endurance"] = float(r["laps"]); r["efficiency"] = 0.0
        r["time_score"] = 100 * r["endurance"] / 275; r["fsae_total"] = r["endurance"] + r["efficiency"]
    return rows


def build_table(judge, sims):
    flat = sims["ds1_flat_out"]["nominal"]["trace"]; g = flat.groupby("lap")
    flat_lap_kwh = float(g.E.max().diff().dropna().mean())            # flat-out energy per lap
    rows = []
    for n in STRATS:
        r = sims[n]["nominal"]; w = sims[n]["weak"]
        j = judge.get(n) if judge else None
        rows.append(dict(key=n, strategy=LABEL[n], time=r["time_s"], energy=r["energy_kwh"], soc=r["final_soc"], vmin=r["min_v"],
                         finished=r["finished"], laps=r["laps"], dnf=r["dnf"],
                         saved_kwh=22 * flat_lap_kwh - r["energy_kwh"] if r["finished"] else float("nan"),
                         weak=("finishes" if w["finished"] else f"DNF lap {w['dnf']['lap']}"),
                         judge=j["weighted_auto_score_85"] if j else float("nan"),
                         judge_pass=sum(s["passed_gate"] for s in j["scenarios"]) if j else 0))
    rows = fsae_points(rows)
    rows.sort(key=lambda r: (-(r["judge"] if r["judge"] == r["judge"] else -1), -r["fsae_total"]))
    fastest = min(r["time"] for r in rows if r["finished"])
    lines = ["| Rank | Strategy | Judge /85 | Gates | Race time (s) | Δ fastest | Energy (kWh) | Saved vs flat-out (kWh) | Final SoC | Min V | Weak battery | Time score /100 | Efficiency /100 | FSAE /375 |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    csv_rows = []
    for i, r in enumerate(rows, 1):
        t = f"{r['time']:.1f}" if r["finished"] else f"DNF lap {r['dnf']['lap']}"
        dt = f"+{r['time'] - fastest:.1f}" if r["finished"] else "-"
        sv = f"{r['saved_kwh']:.2f}" if r["finished"] else "-"
        lines.append(f"| {i} | {r['strategy']} | {r['judge']:.2f} | {r['judge_pass']}/5 | {t} | {dt} | {r['energy']:.2f} | {sv} | "
                     f"{r['soc']:.1f}% | {r['vmin']:.1f} | {r['weak']} | {r['time_score']:.1f} | {r['efficiency']:.1f} | {r['fsae_total']:.1f} |")
        csv_rows.append({k: r[k] for k in ("strategy", "judge", "judge_pass", "time", "energy", "saved_kwh", "soc", "vmin", "weak",
                                           "time_score", "efficiency", "fsae_total")} | {"rank": i})
    md = "\n".join(lines)
    notes = ("\n\nJudge /85: weighted test.py auto score over the 5 public datasets (+15 HMI judged separately). "
             "Race time, energy, SoC and voltage: point-mass simulator, nominal battery. Weak battery: +25% pack resistance "
             "with sensor noise. Saved vs flat-out: 22 laps at the flat-out style's energy per lap, minus this strategy's "
             "energy. Time score: FSAE endurance points (Tmax = 1.45 x fastest finisher) scaled to 100. Efficiency: FSAE "
             "efficiency formula with these runs as the field. A DNF scores one point per completed lap.\n")
    open(os.path.join(RES, "comparison_table.md"), "w").write("# Strategy comparison\n\n" + md + notes)
    pd.DataFrame(csv_rows).to_csv(os.path.join(RES, "comparison_table.csv"), index=False)
    return rows, md


# ---------------------------------------------------------------- graphs
def style(ax, title, xl, yl):
    ax.set_title(title, fontsize=11, fontweight="bold", loc="left"); ax.set_xlabel(xl); ax.set_ylabel(yl)
    ax.grid(True, color="#e1e0d9", lw=0.6); [ax.spines[s].set_visible(False) for s in ("top", "right")]


def figures(sims, judge, rows):
    os.makedirs(FIG, exist_ok=True)
    for key, ylab, ref, fname in (("soc", "State of charge (%)", 2.0, "soc"), ("V", "Pack voltage (V)", 392.0, "voltage")):
        for axis in ("time", "lap"):
            fig, ax = plt.subplots(figsize=(11, 5), dpi=130)
            for n in STRATS:
                tr = sims[n]["nominal"]["trace"]
                x = tr.t if axis == "time" else (tr.lap - 1) + tr.lap_dist / 993.85
                if key == "V":   # lowest voltage per bin (sag envelope): what matters against the cutoff
                    b = (x // 5) * 5 if axis == "time" else (x * 20).round() / 20
                    env = tr.V.groupby(b).min(); x, y = env.index.values, env.values
                else:
                    y = tr[key].values
                ax.plot(x, y, color=COL[n], lw=2.2 if n.startswith(("v3", "m6")) else 1.1,
                        alpha=1 if n.startswith(("v3", "m6")) else 0.75, label=LABEL[n])
            ax.axhline(ref, color="#d03b3b", ls="--", lw=1.2, label="2% reserve" if key == "soc" else "392 V cutoff")
            style(ax, f"{'Lowest pack voltage' if key == 'V' else ylab} by {'race time' if axis == 'time' else 'lap'} (point-mass, nominal battery)",
                  "Race time (s)" if axis == "time" else "Laps completed", ylab)
            if key == "V": ax.set_ylim(370, 600)
            ax.legend(fontsize=8, ncol=2, frameon=False); fig.tight_layout()
            fig.savefig(os.path.join(FIG, f"pm_{fname}_{axis}.png")); plt.close(fig)
    # weak battery voltage by lap
    fig, ax = plt.subplots(figsize=(11, 5), dpi=130)
    for n in STRATS:
        tr = sims[n]["weak"]["trace"]; x = (tr.lap - 1) + tr.lap_dist / 993.85; env = tr.V.groupby((x * 20).round() / 20).min()
        ax.plot(env.index.values, env.values, color=COL[n], lw=2.2 if n.startswith(("v3", "m6")) else 1.1, label=LABEL[n])
    ax.axhline(392, color="#d03b3b", ls="--", lw=1.2, label="392 V cutoff"); ax.set_ylim(370, 600)
    style(ax, "Lowest pack voltage by lap on a +25% resistance pack (lines end at a BMS cutoff)", "Laps completed", "Pack voltage (V)")
    ax.legend(fontsize=8, ncol=2, frameon=False); fig.tight_layout(); fig.savefig(os.path.join(FIG, "pm_voltage_lap_weak.png")); plt.close(fig)
    # time vs battery
    fig, ax = plt.subplots(figsize=(9, 5.5), dpi=130)
    for r in rows:
        if not r["finished"]: continue
        ax.scatter(r["time"], r["soc"], s=90, color=COL[r["key"]], zorder=3); ax.annotate(r["strategy"], (r["time"], r["soc"]), xytext=(6, 4), textcoords="offset points", fontsize=8)
    style(ax, "Race time against battery left (finishers, point-mass)", "Race time (s)", "Final SoC (%)"); fig.tight_layout()
    fig.savefig(os.path.join(FIG, "time_vs_battery.png")); plt.close(fig)
    if judge:   # judge scores per scenario
        scen = [s["scenario"] for s in judge["v3_bellman_budget_guard"]["scenarios"]]; names = ["no_cue_baseline"] + STRATS
        fig, ax = plt.subplots(figsize=(12, 5), dpi=130); w = 0.8 / len(names); x = np.arange(len(scen) + 1)
        for i, n in enumerate(names):
            vals = [s["score_total"] for s in judge[n]["scenarios"]] + [judge[n]["weighted_auto_score_85"]]
            ax.bar(x + (i - len(names) / 2 + 0.5) * w, vals, w, color=COL[n], label=LABEL[n])
        ax.set_xticks(x); ax.set_xticklabels(scen + ["WEIGHTED"], rotation=15); ax.set_ylim(0, 85)
        style(ax, "Judge (test.py) score per scenario, out of 85", "", "Score"); ax.legend(fontsize=7.5, ncol=4, frameon=False)
        fig.tight_layout(); fig.savefig(os.path.join(FIG, "judge_scores.png")); plt.close(fig)
    # time / efficiency scores
    fig, ax = plt.subplots(figsize=(11, 5), dpi=130); x = np.arange(len(rows))
    ax.bar(x - 0.2, [r["time_score"] for r in rows], 0.4, color="#2a78d6", label="Time score /100")
    ax.bar(x + 0.2, [r["efficiency"] for r in rows], 0.4, color="#1baf7a", label="Efficiency /100")
    ax.set_xticks(x); ax.set_xticklabels([r["strategy"] for r in rows], rotation=20, ha="right", fontsize=8)
    style(ax, "Time and efficiency scores (FSAE formulas, point-mass field)", "", "Points /100"); ax.legend(frameon=False)
    fig.tight_layout(); fig.savefig(os.path.join(FIG, "time_efficiency_scores.png")); plt.close(fig)


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--skip-judge", action="store_true"); ap.add_argument("--rebuild-policies", action="store_true")
    ap.add_argument("--policy", default="v3", choices=["v3", "m6"], help="policy to flash on the ESP32")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 4)
    a = ap.parse_args(); t0 = time.time(); os.makedirs(RES, exist_ok=True)
    if a.rebuild_policies or not all(os.path.exists(os.path.join(POLICY_DIR, f"policy_{p}.npz")) for p in ("m6", "v3")):
        print("[1/5] Solving Bellman policies"); from solver.export_policy import export; export("m6"); export("v3")
    else:
        print("[1/5] Policies found in solver/policies (use --rebuild-policies to re-solve)")
    jpath = os.path.join(RES, "judge_results.json")
    if a.skip_judge:
        judge = json.load(open(jpath)) if os.path.exists(jpath) else None; print("[2/5] Judge skipped")
    else:
        print(f"[2/5] Running judge/test.py on {len(STRATS) + 1} strategies x 5 scenarios ({a.jobs} workers)")
        judge = run_judge(a.jobs)
        for n in ["no_cue_baseline"] + STRATS:
            print(f"  [judge] {LABEL[n]:32} {judge[n]['weighted_auto_score_85']:6.2f} / 85   gates passed "
                  f"{sum(s['passed_gate'] for s in judge[n]['scenarios'])}/5")
    print("[3/5] Point-mass simulations (nominal and +25% IR)"); sims = run_sims()
    print("[4/5] Comparison table and graphs"); rows, md = build_table(judge, sims); figures(sims, judge, rows); print(md)
    print(f"[5/5] ESP32 policy ({a.policy})")
    from tools.esp32_export import export as esp_export; from tools.verify_policy import verify
    esp_export(a.policy); ok = verify()
    if a.policy == "v3":
        from tools.parity_check import run as parity; parity(1.0); parity(1.25)
    print(f"Done in {time.time() - t0:.0f} s. See results/comparison_table.md, results/figures/, hardware/esp32_lift_cue/. Policy verified: {ok}")


if __name__ == "__main__":
    main()
