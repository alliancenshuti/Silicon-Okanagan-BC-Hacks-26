"""Dataset 2 style: balanced static lift-and-coast. 58% cap, lift in the last 35 m before every braking zone."""
DESCRIPTION = "Static lift-and-coast: 58% throttle, fixed 35 m lift before every brake"
LIFT_M = 35.0
def step(telemetry, track):
    d = float(track["dist_to_next_brake_m"])
    cue = 1 if (0.0 < d <= LIFT_M and int(track["braking_zone"]) == 0) else 0
    return {"lift_cue": cue, "throttle_cap_pct": 58.0}
