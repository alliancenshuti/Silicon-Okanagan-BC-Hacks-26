"""Dataset 4 style: the static lift-and-coast plan, run on a +25% resistance pack with noisy sensors."""
DESCRIPTION = "Static lift-and-coast on a +25% IR pack with sensor noise"
SCENARIO = dict(ir_scale=1.25, v_noise=3.5, i_noise=4.0)
LIFT_M = 35.0
def step(telemetry, track):
    d = float(track["dist_to_next_brake_m"])
    return {"lift_cue": 1 if (0.0 < d <= LIFT_M and int(track["braking_zone"]) == 0) else 0, "throttle_cap_pct": 58.0}
