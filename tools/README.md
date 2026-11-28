# Tools

| Command | What it does |
|---|---|
| `python -m tools.esp32_export --policy v3` | Run-length encodes `solver/policies/policy_v3.npz` into `hardware/esp32_lift_cue/policy.h` |
| `python -m tools.verify_policy` | Decodes the header back and checks every (decision, energy bin) against the solver policy |
| `python -m tools.parity_check` | Logs a point-mass race with the Python controller, replays it through the C engine (`hardware/host_test`), and reports agreement |
| `python -m tools.telemetry_streamer --port <port> --log <csv>` | Streams a telemetry log to a real ESP32 and prints its cue replies (needs `pyserial`) |
