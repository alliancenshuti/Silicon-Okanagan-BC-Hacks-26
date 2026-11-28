"""Real-time controller: turns an exported Bellman policy into a lift cue, once per braking zone.

The same logic is ported line for line to C in hardware/esp32_lift_cue/cue_engine.h.
Interface: step(telemetry, track) -> {"lift_cue": 0 or 1}, the contract used by judge/test.py.
"""
import numpy as np

JUDGE_PACK_KWH = 5.04   # judge counts SoC as energy used / 5.04 kWh
R_INIT_OHM = 0.50       # guard's starting pack-resistance estimate (nominal), refined online from V and I
R_MARGIN = 1.10         # plan the guard's prediction on 10% more resistance than estimated
P_PEAK_INIT_KW = 50.0   # starting estimate of the driver's full-power burst, refined online


class BellmanCue:
    def __init__(self, policy_path, use_guard=None):
        p = np.load(policy_path)
        self.pol, self.nb, self.e_bin = p["pol"], int(p["nb"]), float(p["e_bin"])
        self.D, self.nJ, self.bpts, self.Z = p["D"], int(p["nJ"]), p["bpts"], int(p["Z"])
        self.E2, self.L, self.reserve = float(p["E2"]), float(p["L"]), float(p["reserve"])
        self.max_pulse_m = float(p["max_pulse_m"])
        self.guard = (float(p["guard_lo"]), float(p["guard_hi"])) if float(p["guard_hi"]) > 0 else None
        if use_guard is False:
            self.guard = None
        self.K = self.pol.shape[0]

        # the planner budgets E2 Wh above its reserve; the judge's budget is 5.04 kWh x (1 - reserve)
        self.E_h = JUDGE_PACK_KWH * (1 - self.reserve / 100.0) * 1000.0
        self.reset()

    def reset(self):
        self.decided = {}; self.guard_on = False
        self.r_est = R_INIT_OHM; self.p_peak = P_PEAK_INIT_KW
        self._m = dict(v=None, i=None, vv=0.0, ii=0.0, vi=0.0, n=0)

    def _learn(self, v, i):
        """Online resistance estimate: slope of V against I (exponentially weighted), clipped to a sane range."""
        m = self._m; a = 0.01
        if m["v"] is None: m.update(v=v, i=i); return
        m["v"] += a * (v - m["v"]); m["i"] += a * (i - m["i"])
        dv, di = v - m["v"], i - m["i"]
        m["ii"] += a * (di * di - m["ii"]); m["vi"] += a * (dv * di - m["vi"]); m["n"] += 1
        if m["n"] > 200 and m["ii"] > 25.0:
            self.r_est = min(max(-m["vi"] / m["ii"], 0.25), 1.2)
        self.p_peak = max(0.995 * self.p_peak, v * i / 1000.0, 20.0)

    def decision_index(self, lap, s):
        ahead = np.where(self.bpts > s)[0]
        if len(ahead):
            z, d_to, lap_k = int(ahead[0]), float(self.bpts[ahead[0]] - s), lap
        else:
            z, d_to, lap_k = 0, float(self.bpts[0] + self.L - s), lap + 1
        return min((lap_k - 1) * self.Z + z, self.K - 1), d_to

    def lift_duration(self, k, used_wh):
        E = self.E2 - used_wh * (self.E2 / self.E_h)          # budget left, in planner units
        i = int(np.clip(np.floor(E / self.e_bin), 0, self.nb - 1))
        a = int(self.pol[k, i]) if E > 0 else self.nJ - 1      # out of budget: longest lift
        return float(self.D[a % self.nJ])

    def step(self, tel, trk=None):
        lap = int(tel["lap"]); s = float(tel["lap_distance_m"]); v = max(float(tel["speed_kmh"]) / 3.6, 1.0)
        k, d_to = self.decision_index(lap, s)
        if k not in self.decided:                               # decide once per zone: no flicker inside a pulse
            self.decided[k] = self.lift_duration(k, float(tel["cum_energy_kwh"]) * 1000.0)
        dur = self.decided[k]
        reach = min(dur * v, self.max_pulse_m)
        cue = 1 if (dur > 0 and 0 < d_to <= reach) else 0
        if self.guard is not None:                              # predictive voltage guard (400-405 V band)
            lo, hi = self.guard
            vb = float(tel["bus_voltage_v"]); ib = abs(float(tel.get("bus_current_a", 0.0)))
            self._learn(vb, ib)
            r = self.r_est * R_MARGIN
            ocv_est = vb + ib * self.r_est                       # resting voltage seen through the pack resistance
            disc = ocv_est * ocv_est - 4.0 * r * self.p_peak * 1000.0
            v_pred = ocv_est / 2 if disc <= 0 else 0.5 * (ocv_est + disc ** 0.5)   # sag at the next full-power burst
            if self.guard_on and v_pred >= hi: self.guard_on = False
            elif not self.guard_on and v_pred < lo: self.guard_on = True
            if self.guard_on and float(tel.get("throttle_pct", 100.0)) > 5.0: cue = 1
        return {"lift_cue": cue}
