"""Dataset 1 style: unmanaged full attack. 66% throttle cap, never lifts."""
DESCRIPTION = "Flat-out: 66% throttle, no lift cues"
def step(telemetry, track):
    return {"lift_cue": 0, "throttle_cap_pct": 66.0}
