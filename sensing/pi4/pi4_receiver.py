#!/usr/bin/env python3
"""
RescueRover - Raspberry Pi 4 side receiver for the Pico 2 sensing subsystem.

Reads JSON-line packets from the Pico on the Pi's UART (GPIO14/15) and prints
the operator alerts (thermal + radar target, sound and smoke bars), plus a
small ASCII heat-map of each thermal frame.

Setup on the Pi 4 (once):
    sudo raspi-config  -> Interface Options -> Serial Port
                          login shell: NO, serial hardware: YES
    add to /boot/firmware/config.txt :   dtoverlay=disable-bt
    sudo reboot
    pip install pyserial

Run:
    python3 pi4_receiver.py            (default /dev/serial0 @ 460800)
    python3 pi4_receiver.py --no-frames
"""
import argparse
import json
import sys

import serial  # pyserial

SHADES = " .:-=+*#%@"


def ascii_frame(pkt):
    w, h, s = pkt["w"], pkt["h"], pkt["scale"]
    temps = [v / s for v in pkt["data"]]
    lo, hi = min(temps), max(temps)
    span = max(hi - lo, 1e-3)
    rows = []
    for r in range(h):
        row = temps[r * w:(r + 1) * w]
        rows.append("".join(SHADES[int((t - lo) / span * (len(SHADES) - 1))] * 2 for t in row))
    return f"thermal frame {pkt['n']}  min {lo:.1f} C  max {hi:.1f} C\n" + "\n".join(rows)


def bar(level, mark, width=40):
    """Text bar like the Pico's test mode: '#' filled, '-' empty, '|' = alert line."""
    filled = level * width // 100
    m = min(mark * width // 100, width - 1)
    return "[" + "".join("|" if i == m else ("#" if i < filled else "-") for i in range(width)) + "]"


LIGHTS = {"NONE": "[   ]", "LOW": "[*  ]", "MEDIUM": "[** ]", "HIGH": "[***]"}


def show_status(p):
    fu, mi, sm = p["fusion"], p["mic"], p["smoke"]
    where = f"bearing {fu['bearing']:+5.1f} deg" if fu["has_bearing"] else "no direction"
    print(f"[{p['seq']:6d}] SURVIVOR={p['survivor']:8s} TARGET={fu['state']:12s} "
          f"{fu['confidence']:3d}%  {where}  - {fu['hint']}")
    snd = f"{mi['spl']:5.1f} dB  {LIGHTS.get(mi.get('ind'), '')} {mi.get('ind', '')}"
    print(f"         SOUND {bar(mi['level'], mi['alert_mark'])} {snd}")
    smk = f"{sm['mg_m3']:.3f} mg/m3" + ("  (warming up)" if sm["warmup"] else
                                         f"  {LIGHTS.get(sm.get('ind'), '')} {sm.get('ind', '')}")
    print(f"         SMOKE {bar(sm['level'], sm['alarm_mark'])} {smk}")
    if p["fire_warning"]:
        print("         *** FIRE / SMOKE WARNING - WITHDRAW ROVER ***")
    sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/serial0")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--no-frames", action="store_true")
    args = ap.parse_args()

    with serial.Serial(args.port, args.baud, timeout=2) as ser:
        ser.write(b"FRAMES OFF\n" if args.no_frames else b"FRAMES ON\n")
        while True:
            raw = ser.readline()
            if not raw:
                print("(no data from Pico - check wiring / baud rate)", file=sys.stderr)
                continue
            try:
                pkt = json.loads(raw)
            except ValueError:
                continue  # partial line at start-up
            kind = pkt.get("type")
            if kind == "status":
                show_status(pkt)
            elif kind == "frame":
                print(ascii_frame(pkt), flush=True)
            else:
                print(pkt, flush=True)


if __name__ == "__main__":
    main()
