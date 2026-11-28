// cue_engine.h -- Bellman lift-and-coast cue engine (portable C99, no Arduino dependencies).
// Line-for-line port of solver/controller.py (BellmanCue). Used by the ESP32 sketch and hardware/host_test.
#pragma once
#include <stdint.h>
#include <math.h>
#include "policy.h"

#define CE_JUDGE_PACK_KWH 5.04f
#define CE_R_INIT_OHM 0.50f
#define CE_R_MARGIN 1.10f
#define CE_P_PEAK_INIT_KW 50.0f

typedef struct {
  int8_t decided[POLICY_K];      // lift-duration index chosen for each decision, -1 = not yet decided
  float e_h_wh;                  // judge budget above the reserve
  uint8_t guard_on;
  float r_est, p_peak;           // online pack resistance [ohm] and driver peak power [kW]
  float mv, mi, mii, mvi; int32_t mn; uint8_t m_init;   // EWMA state for the resistance estimate
  // last outputs, for the HMI
  int16_t k; float dur_s; float dist_to_brake_m; float budget_wh; uint8_t cue;
} CueEngine;

static inline void ce_init(CueEngine* c) {
  for (int k = 0; k < POLICY_K; k++) c->decided[k] = -1;
  c->e_h_wh = CE_JUDGE_PACK_KWH * (1.0f - POLICY_RESERVE_PCT / 100.0f) * 1000.0f;
  c->guard_on = 0; c->r_est = CE_R_INIT_OHM; c->p_peak = CE_P_PEAK_INIT_KW;
  c->mv = c->mi = c->mii = c->mvi = 0; c->mn = 0; c->m_init = 0;
  c->k = 0; c->dur_s = 0; c->dist_to_brake_m = 0; c->budget_wh = 0; c->cue = 0;
}

// policy lookup: run-length encoded row k, find the run that contains energy bin i
static inline uint8_t ce_policy_dur_idx(int k, int i) {
  uint32_t lo = POLICY_OFFS[k], hi = POLICY_OFFS[k + 1] - 1;   // last run with start <= i
  while (lo < hi) { uint32_t mid = (lo + hi + 1) >> 1; if (POLICY_RUN_START[mid] <= i) lo = mid; else hi = mid - 1; }
  return POLICY_RUN_DUR[lo];
}

static inline void ce_learn(CueEngine* c, float v, float i) {
  const float a = 0.01f;
  if (!c->m_init) { c->mv = v; c->mi = i; c->m_init = 1; return; }
  c->mv += a * (v - c->mv); c->mi += a * (i - c->mi);
  float dv = v - c->mv, di = i - c->mi;
  c->mii += a * (di * di - c->mii); c->mvi += a * (dv * di - c->mvi); c->mn++;
  if (c->mn > 200 && c->mii > 25.0f) { float r = -c->mvi / c->mii; c->r_est = r < 0.25f ? 0.25f : (r > 1.2f ? 1.2f : r); }
  float p = v * i / 1000.0f, pd = 0.995f * c->p_peak; c->p_peak = pd > p ? pd : p; if (c->p_peak < 20.0f) c->p_peak = 20.0f;
}

// One control step at 10 Hz. Returns 1 = cue a lift (driver releases throttle), 0 = push.
static inline uint8_t ce_step(CueEngine* c, int lap, float lap_dist_m, float speed_kmh, float cum_energy_kwh,
                              float bus_v, float bus_i, float throttle_pct) {
  float v = speed_kmh / 3.6f; if (v < 1.0f) v = 1.0f;
  int z = -1; float d_to = 0; int lap_k = lap;
  for (int q = 0; q < POLICY_Z; q++) if (POLICY_BPTS_M[q] > lap_dist_m) { z = q; d_to = POLICY_BPTS_M[q] - lap_dist_m; break; }
  if (z < 0) { z = 0; d_to = POLICY_BPTS_M[0] + POLICY_LAP_M - lap_dist_m; lap_k = lap + 1; }
  int k = (lap_k - 1) * POLICY_Z + z; if (k > POLICY_K - 1) k = POLICY_K - 1; if (k < 0) k = 0;
  float used = cum_energy_kwh * 1000.0f;
  float E = POLICY_E2_WH - used * (POLICY_E2_WH / c->e_h_wh);
  if (c->decided[k] < 0) {                                   // decide once per zone
    int i = (int)floorf(E / POLICY_E_BIN_WH); if (i < 0) i = 0; if (i > POLICY_NB - 1) i = POLICY_NB - 1;
    c->decided[k] = (int8_t)(E > 0 ? ce_policy_dur_idx(k, i) : POLICY_NJ - 1);
  }
  float dur = POLICY_DUR_S[c->decided[k]];
  float reach = dur * v; if (reach > POLICY_MAX_PULSE_M) reach = POLICY_MAX_PULSE_M;
  uint8_t cue = (dur > 0 && d_to > 0 && d_to <= reach) ? 1 : 0;
  if (POLICY_GUARD_HI_V > 0) {                               // predictive voltage guard
    float ib = fabsf(bus_i); ce_learn(c, bus_v, ib);
    float r = c->r_est * CE_R_MARGIN, ocv = bus_v + ib * c->r_est;
    float disc = ocv * ocv - 4.0f * r * c->p_peak * 1000.0f;
    float vp = disc <= 0 ? ocv / 2 : 0.5f * (ocv + sqrtf(disc));
    if (c->guard_on && vp >= POLICY_GUARD_HI_V) c->guard_on = 0;
    else if (!c->guard_on && vp < POLICY_GUARD_LO_V) c->guard_on = 1;
    if (c->guard_on && throttle_pct > 5.0f) cue = 1;
  }
  c->k = (int16_t)k; c->dur_s = dur; c->dist_to_brake_m = d_to; c->budget_wh = E; c->cue = cue;
  return cue;
}
