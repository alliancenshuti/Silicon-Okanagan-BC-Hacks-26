"""Dataset 3 style: 78% push with no lifts on laps 1-7, then 48% cap with a long 60 m lift to recover."""
DESCRIPTION = "Hard push laps 1-7 (78%), then recovery (48%, 60 m lifts)"
def step(telemetry, track):
    if int(telemetry["lap"]) <= 7:
        return {"lift_cue": 0, "throttle_cap_pct": 78.0}
    d = float(track["dist_to_next_brake_m"])
    return {"lift_cue": 1 if (0.0 < d <= 60.0 and int(track["braking_zone"]) == 0) else 0, "throttle_cap_pct": 48.0}
