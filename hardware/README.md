# Hardware: ESP32 lift-and-coast cue unit

`esp32_lift_cue/` is a ready-to-flash Arduino sketch that runs the Bellman v3 policy on an ESP32 and cues the driver with an LED bar and a buzzer.

| File | Purpose |
|---|---|
| `esp32_lift_cue/esp32_lift_cue.ino` | Sketch: serial telemetry in, LEDs, buzzer and status out |
| `esp32_lift_cue/cue_engine.h` | The controller in portable C99, line for line with `solver/controller.py` |
| `esp32_lift_cue/policy.h` | Generated policy tables (v3: 73,595 runs, about 216 KB, stored in flash) |
| `esp32_lift_cue/config.h` | Pins, LED count, brightness, baud rate, timeouts |
| `host_test/` | Builds the same engine for a PC (`make`) to replay telemetry logs |

## Bill of materials

| Part | Notes |
|---|---|
| ESP32 Dev Module (ESP32-WROOM-32, 4 MB flash) | from the hackathon kit |
| WS2812B LED stick, 8 pixels | steering-wheel bar; any NeoPixel-compatible strip |
| Piezo buzzer (active, 3.3-5 V) | through an NPN transistor (2N2222 / S8050) if it draws more than 20 mA |
| 330 Ω resistor, 470-1000 µF capacitor | LED data line and LED supply decoupling |
| 5 V supply | from the car's LV system through a buck converter; share ground with the ESP32 |

## Wiring

| ESP32 pin | Connects to |
|---|---|
| GPIO 5 | LED data in (through 330 Ω) |
| GPIO 18 | buzzer, or the transistor base through 1 kΩ |
| GPIO 2 | onboard LED (mirrors the cue) |
| 5V / VIN | LED stick 5 V (capacitor across 5 V and GND) |
| GND | LED GND, buzzer GND, supply GND |
| USB / UART0 | telemetry link (PC, data logger, or CAN-to-UART bridge) |

## Driver interface

| Bar shows | Meaning |
|---|---|
| All amber, blinking at 4 Hz, plus a short beep | **Lift now**: release the throttle and coast to the brake point |
| All red | **Voltage guard**: the pack is near 400-405 V under load; stay off the throttle |
| Green gauge | **Push**: lit pixels show the energy budget left in the plan |
| One dim blue pixel blinking | No telemetry for 500 ms; the unit never cues without data |

## Telemetry protocol (115200 baud, one line per 100 ms)

```
in : $T,<lap>,<lap_distance_m>,<speed_kmh>,<cum_energy_kwh>,<bus_voltage_v>,<bus_current_a>,<throttle_pct>
in : $R                      reset at the start of a race
out: $C,<cue>,<guard>,<k>,<lift_s>,<dist_to_brake_m>,<budget_wh>
```

`lap_distance_m` must reset at the start/finish line. `cum_energy_kwh` is the energy-meter reading (positive draw). The engine is stateful, so send `$R` before each race.

## Build and flash

1. Arduino IDE 2.x: add the board index `https://espressif.github.io/arduino-esp32/package_esp32_index.json`, install "esp32 by Espressif".
2. Library Manager: install **Adafruit NeoPixel**.
3. Open `esp32_lift_cue/esp32_lift_cue.ino`, select **ESP32 Dev Module** and your port, then Upload. On boot the bar sweeps amber, and `# lift-cue ready, policy v3` is printed at 115200 baud.

Or with arduino-cli:

```bash
arduino-cli core install esp32:esp32
arduino-cli lib install "Adafruit NeoPixel"
arduino-cli compile --fqbn esp32:esp32:esp32 hardware/esp32_lift_cue
arduino-cli upload  --fqbn esp32:esp32:esp32 -p /dev/ttyUSB0 hardware/esp32_lift_cue
```

## Regenerate and verify the policy

```bash
python -m tools.esp32_export --policy v3   # writes esp32_lift_cue/policy.h
python -m tools.verify_policy              # decodes every cell back: 0 mismatches expected
python -m tools.parity_check               # C engine (host build) against the Python controller: 100% expected
```

## Bench test with the board

```bash
pip install pyserial
python -m tools.telemetry_streamer --port /dev/ttyUSB0 --log results/parity/telemetry_ir1.0.csv --speed 5
```

The race log is played to the board at 5× speed; its `$C` replies are printed beside lap and distance.

## Notes

- The policy tables are `const`, so they live in flash (about 216 KB of the 4 MB) and use no RAM. The engine state is under 300 bytes.
- The decision is made once per braking zone, so the cue cannot flicker inside a pulse.
- The guard learns pack resistance from voltage and current. Feed real measured current: a constant zero current disables the learning.
- Not compiled with the ESP32 toolchain in this environment (it cannot download it). The engine was compiled and tested with gcc (`host_test/`), and the sketch uses only standard Arduino-ESP32 and NeoPixel calls.
