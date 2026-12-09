#!/usr/bin/env python3
"""Rover side: forwards the sensing subsystem's data to the base station over the HaLow link.

Runs on the rover's Raspberry Pi 4, in place of pi4_receiver.py (same wiring and serial settings).
It reads the Pico's JSON lines, boils them down to the base station's compact messages
(sensor_adapter.py), and sends them over UDP.

  python3 rover_bridge.py                                 # Pico on /dev/serial0 at 460800, as pi4_receiver.py
  python3 rover_bridge.py --laptop-ip 192.168.100.2       # send to the laptop straight away
  python3 rover_bridge.py --replay saved_lines.jsonl      # no hardware: replay recorded Pico lines

Needs pyserial for the real Pico (pip install pyserial), the same as pi4_receiver.py.
Copy to the Pi: bridge, sensor_adapter.py, protocol.py and link.py (all in this folder).

Without --laptop-ip the bridge waits for the base station's first heartbeat and replies to that
address. Run the dashboard on the laptop as:   python web_ui.py --rover-ip <this Pi's address>

This only forwards sensor results. Rover status (battery, drive state), drive/arm commands, GPS
and video are the other subsystems' jobs and need to be added when the subsystems are integrated.
"""
import argparse
import sys
import time

import sensor_adapter as A
from link import Link, UdpTransport


def forward_line(line, send):
    """Convert one line from the Pico and pass each message to send(type, payload).
    Returns the number of messages sent. Raises A.BadSensorPacket for a packet we can't read."""
    messages = A.line_to_messages(line)
    for mtype, payload in messages:
        send(mtype, payload)
    return len(messages)


def serial_lines(port, baud):
    try:
        import serial   # pyserial
    except ImportError:
        raise SystemExit("pyserial is not installed. Run: pip install pyserial")
    with serial.Serial(port, baud, timeout=2) as ser:
        ser.write(b"FRAMES ON\n")     # the thermal summary needs the thermal frames
        while True:
            yield ser.readline()       # b"" after 2 s of silence


def replay_lines(path, delay):
    with open(path, "rb") as f:
        for line in f:
            yield line
            time.sleep(delay)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/serial0", help="serial port of the Pico (default /dev/serial0)")
    ap.add_argument("--baud", type=int, default=460800)
    ap.add_argument("--replay", help="replay a file of recorded Pico lines instead of reading the serial port")
    ap.add_argument("--replay-delay", type=float, default=0.05, help="seconds between replayed lines")
    ap.add_argument("--laptop-ip", help="base station's IP address; leave out to learn it from its heartbeat")
    ap.add_argument("--laptop-port", type=int, default=9001)
    ap.add_argument("--local-port", type=int, default=9000, help="UDP port this program listens on")
    args = ap.parse_args(argv)

    peer = (args.laptop_ip, args.laptop_port) if args.laptop_ip else None
    try:
        link = Link(UdpTransport(args.local_port, peer=peer))
    except OSError as e:
        raise SystemExit(f"Can't listen on UDP port {args.local_port}: {e}. Is another copy running?")
    link.start()
    lines = replay_lines(args.replay, args.replay_delay) if args.replay else serial_lines(args.port, args.baud)
    sent = bad = 0
    last_err, last_print = None, time.monotonic()
    print("Forwarding sensor data. Press Ctrl+C to stop.")
    try:
        for line in lines:
            if line:
                try:
                    sent += forward_line(line, link.send)
                except A.BadSensorPacket as e:
                    bad += 1
                    last_err = str(e)
            elif not args.replay:
                print("(no data from the Pico - check wiring and baud rate)", file=sys.stderr)
            if time.monotonic() - last_print >= 5:
                print(f"sent {sent} messages" + (f", {bad} unreadable packets (last: {last_err})" if bad else "") +
                      ("" if link.t.peer else "   (waiting for the base station to contact us)"), flush=True)
                last_print = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        link.stop()
    print(f"Done: {sent} messages sent, {bad} unreadable packets.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
