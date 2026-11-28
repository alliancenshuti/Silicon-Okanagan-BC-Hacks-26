"""Vehicle, motor and battery parameters for the point-mass simulator.

Values come from the challenge brief, the judge harness (judge/test.py) and the telemetry:
  - torque per % throttle (1.45-1.5 Nm/%), motor rpm per m/s (207.25) and drive efficiency (0.92) were fitted
    to BC_Hacks_unmanaged_energy.csv;
  - pack resistance, the OCV curve and the energy-based SoC match judge/test.py so both simulators agree on what
    a volt and a kWh mean;
  - effective mass (230 kg), CdA (0.90), speed_scale (0.965) and p_driver_kw (50) were fitted so the flat-out
    style reproduces dataset 1: 62.5 s laps, 237 Wh/lap gross, ~50 kW peaks.
"""
import math
import numpy as np

VEH = dict(
    mass_kg=230.0, rho=1.225, CdA=0.90, Crr=0.015, g=9.81,   # effective values fitted to dataset 1 (see docs/04_metrics.md)
    torque_per_pct=1.5,                          # Nm per % throttle (data: 66% -> 99 Nm, 78% -> 117 Nm)
    torque_max_nm=150.0,                         # EMRAX 208 peak torque
    wheel_force_per_nm=207.25 * 2 * math.pi / 60,  # N per Nm: rpm per (m/s) x 2pi/60 (gear ratio / wheel radius)
    eta_drive=0.92,                              # DC -> wheel efficiency fitted from torque x omega / P_dc
    aux_kw=0.15,                                 # low-voltage + inverter idle draw (judge coasting value)
    p_dc_max_kw=75.0,                            # vehicle DC bus ceiling
    brake_decel_ms2=1.4 * 9.81,                  # driver can always meet the reference braking curve
    speed_scale=0.965,                             # fraction of the track.csv reference speed the driver targets
    p_driver_kw=50.0,                            # driver's natural peak DC power (calibrated to dataset 1)
)

PACK = dict(
    capacity_kwh=5.04,                           # 140S2P Molicel P50B: 280 x 18 Wh
    r_nom_ohm=0.50,                              # judge nominal pack resistance
    v_cutoff=392.0,                              # 2.80 V/cell hard BMS cutoff
    soc_reserve_pct=2.0,                         # rule minimum at the finish
)

_OCV_X = [0.00, 0.05, 0.15, 0.50, 0.85, 1.00]    # same OCV table as judge/test.py
_OCV_Y = [392.0, 448.0, 476.0, 508.0, 556.0, 588.0]


def ocv(soc_pct):
    return float(np.interp(np.clip(soc_pct / 100.0, 0, 1), _OCV_X, _OCV_Y))


def terminal(ocv_v, p_kw, r_ohm):
    """Solve V = OCV - R*I with I = P/V. Returns (V, I); V = OCV/2 if the demand exceeds the pack."""
    disc = ocv_v * ocv_v - 4.0 * r_ohm * p_kw * 1000.0
    if disc <= 0:
        return ocv_v / 2.0, ocv_v / (2.0 * r_ohm)
    i = (ocv_v - math.sqrt(disc)) / (2.0 * r_ohm)
    return ocv_v - i * r_ohm, i
