"""Dataset 5 style: time-optimal fixed plan. 63.8% cap, short 15 m lift before every braking zone."""
DESCRIPTION = "Time-optimal fixed: 63.8% throttle, 15 m lift before every brake"
def step(telemetry, track):
    d = float(track["dist_to_next_brake_m"])
    return {"lift_cue": 1 if (0.0 < d <= 15.0 and int(track["braking_zone"]) == 0) else 0, "throttle_cap_pct": 63.8}
