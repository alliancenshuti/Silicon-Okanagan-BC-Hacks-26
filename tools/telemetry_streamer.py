"""Bench test for the ESP32: stream a telemetry log to the board at 10 Hz and print its cue replies.

Usage: python -m tools.telemetry_streamer --port /dev/ttyUSB0 --log results/parity/telemetry_ir1.0.csv --speed 5
The log columns are those written by tools/parity_check.py:
lap,lap_distance_m,speed_kmh,cum_energy_kwh,bus_voltage_v,bus_current_a,throttle_pct
"""
import argparse, time, csv

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--port", required=True); ap.add_argument("--log", required=True)
    ap.add_argument("--baud", type=int, default=115200); ap.add_argument("--speed", type=float, default=1.0)
    a = ap.parse_args()
    import serial                                      # pip install pyserial
    ser = serial.Serial(a.port, a.baud, timeout=0.05); time.sleep(2.0); ser.write(b"$R\n")
    with open(a.log) as f:
        for row in csv.DictReader(f):
            pkt = "$T,{lap},{lap_distance_m},{speed_kmh},{cum_energy_kwh},{bus_voltage_v},{bus_current_a},{throttle_pct}\n".format(**row)
            ser.write(pkt.encode()); time.sleep(0.1 / a.speed)
            for ln in ser.read_all().decode(errors="ignore").splitlines():
                if ln.startswith("$C"): print(row["lap"], round(float(row["lap_distance_m"])), ln)

if __name__ == "__main__":
    main()
