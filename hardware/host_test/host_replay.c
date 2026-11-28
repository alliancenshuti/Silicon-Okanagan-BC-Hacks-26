// host_replay.c -- run the exact ESP32 cue engine on a PC: reads a telemetry log, prints the cue per line.
// Build: make   (from hardware/host_test)      Run: ./host_replay telemetry.csv > cues_c.csv
#include <stdio.h>
#include <stdlib.h>
#include "../esp32_lift_cue/cue_engine.h"

int main(int argc, char** argv) {
  if (argc < 2) { fprintf(stderr, "usage: %s telemetry.csv\n", argv[0]); return 1; }
  FILE* f = fopen(argv[1], "r"); if (!f) { perror("open"); return 1; }
  static CueEngine eng; ce_init(&eng);
  char buf[256]; if (!fgets(buf, sizeof buf, f)) return 1;   // header: lap,lap_distance_m,speed_kmh,cum_energy_kwh,bus_voltage_v,bus_current_a,throttle_pct
  printf("cue,guard,k,lift_s\n");
  int lap; float d, v, e, bv, bi, th;
  while (fscanf(f, "%d,%f,%f,%f,%f,%f,%f", &lap, &d, &v, &e, &bv, &bi, &th) == 7) {
    uint8_t c = ce_step(&eng, lap, d, v, e, bv, bi, th);
    printf("%u,%u,%d,%.2f\n", c, eng.guard_on, eng.k, eng.dur_s);
  }
  fclose(f); return 0;
}
