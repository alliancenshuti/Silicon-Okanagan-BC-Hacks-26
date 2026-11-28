// esp32_lift_cue.ino -- FSAE EV lift-and-coast driver cue (Bellman v3 policy) for an ESP32 Dev Module.
//
// Input : one telemetry line per 100 ms on Serial (115200 baud, newline terminated):
//           $T,<lap>,<lap_distance_m>,<speed_kmh>,<cum_energy_kwh>,<bus_voltage_v>,<bus_current_a>,<throttle_pct>
// Output: LED bar + buzzer cue for the driver, and one status line back per packet:
//           $C,<cue>,<guard>,<k>,<lift_s>,<dist_to_brake_m>,<budget_wh>
//         Send "$R" to reset the engine at the start of a race.
//
// LED language (8-pixel bar):
//   LIFT NOW   all pixels amber, blinking at 4 Hz, plus a short beep at onset
//   GUARD      all pixels red (voltage near 400-405 V: stay off the throttle)
//   PUSH       green budget gauge: lit pixels = energy budget left in the policy (full bar = start of race)
//   NO DATA    single dim blue pixel blinking (telemetry lost; never cues)
//
// Libraries: Adafruit NeoPixel (Library Manager). Board: "ESP32 Dev Module". Flash: the policy tables live in
// flash (const), about 216 KB for v3.
#include <Adafruit_NeoPixel.h>
#include "config.h"
#include "cue_engine.h"

static Adafruit_NeoPixel strip(LED_COUNT, PIN_LED_STRIP, NEO_GRB + NEO_KHZ800);
static CueEngine eng;
static char line[160];
static size_t len = 0;
static uint32_t last_packet_ms = 0, beep_until = 0;
static uint8_t last_cue = 0;

static void show_bar(uint32_t color, int lit) {
  for (int i = 0; i < LED_COUNT; i++) strip.setPixelColor(i, i < lit ? color : 0);
  strip.show();
}

static void render(uint32_t now) {
  if (now - last_packet_ms > TELEMETRY_TIMEOUT_MS) {                 // no data: never cue
    show_bar(0, 0); if ((now / 250) % 2) { strip.setPixelColor(0, strip.Color(0, 0, 40)); strip.show(); }
    digitalWrite(PIN_STATUS_LED, LOW); digitalWrite(PIN_BUZZER, LOW); return;
  }
  if (eng.guard_on && eng.cue) show_bar(strip.Color(255, 0, 0), LED_COUNT);
  else if (eng.cue) show_bar((now / 125) % 2 ? strip.Color(255, 140, 0) : strip.Color(60, 30, 0), LED_COUNT);
  else {
    float frac = eng.budget_wh / POLICY_E2_WH; if (frac < 0) frac = 0; if (frac > 1) frac = 1;
    show_bar(strip.Color(0, 180, 40), (int)ceilf(frac * LED_COUNT));
  }
  digitalWrite(PIN_STATUS_LED, eng.cue ? HIGH : LOW);
  digitalWrite(PIN_BUZZER, now < beep_until ? HIGH : LOW);
}

static void handle_packet(char* s, uint32_t now) {
  if (strncmp(s, "$R", 2) == 0) { ce_init(&eng); Serial.println("# race reset"); return; }   // new race
  if (strncmp(s, "$T,", 3) != 0) return;
  float f[7]; int n = 0; char* tok = strtok(s + 3, ",");
  while (tok && n < 7) { f[n++] = atof(tok); tok = strtok(NULL, ","); }
  if (n < 7) return;
  uint8_t cue = ce_step(&eng, (int)f[0], f[1], f[2], f[3], f[4], f[5], f[6]);
  if (cue && !last_cue) beep_until = now + BEEP_MS;
  last_cue = cue; last_packet_ms = now;
  Serial.printf("$C,%u,%u,%d,%.2f,%.1f,%.1f\n", cue, eng.guard_on, eng.k, eng.dur_s, eng.dist_to_brake_m, eng.budget_wh);
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  pinMode(PIN_BUZZER, OUTPUT); pinMode(PIN_STATUS_LED, OUTPUT);
  strip.begin(); strip.setBrightness(LED_BRIGHTNESS);
  for (int i = 0; i < LED_COUNT; i++) { strip.setPixelColor(i, strip.Color(255, 140, 0)); strip.show(); delay(40); }  // self-test sweep
  show_bar(0, 0);
  ce_init(&eng);
  Serial.printf("# lift-cue ready, policy %s, K=%d zones/lap=%d\n", POLICY_NAME, POLICY_K, POLICY_Z);
}

void loop() {
  uint32_t now = millis();
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') { if (len) { line[len] = 0; handle_packet(line, now); len = 0; } }
    else if (len < sizeof(line) - 1) line[len++] = ch;
  }
  render(now);
}
