"""Reference: never cue a lift. In judge/test.py this reproduces each dataset's own unaltered run."""
DESCRIPTION = "No cues (dataset baseline)"
def step(telemetry, track):
    return {"lift_cue": 0}
