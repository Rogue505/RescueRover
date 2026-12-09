"""Base station (laptop side): heartbeat, commands, and a text dashboard.

  python base_station.py                        # demo with a simulated rover, no network
  python base_station.py --rover-ip 192.168.1.20   # real rover over the HaLow link

Commands in real mode:
  drive <throttle> <steer> | arm <v> <h> <rot> | video auto|full|reduced|snapshot|off | stop | estop | quit
The graphical dashboard is web_ui.py; this file is the engine it uses.
"""
import argparse
import ipaddress
import threading
import time

import protocol as P
from link import Link, LoopbackTransport, LossWindow, UdpTransport
from video_policy import LEVELS, MODES

STALE_S = 2.0           # readings older than this are flagged
HEARTBEAT_HZ = 2.0


class BaseStation:
    def __init__(self, transport):
        self.link = Link(transport)
        self.link.handlers.append(self._on_frame)
        self.hint = None                    # (sample number, text, monotonic time) of the newest complete hint
        self._hint_parts = {}
        self.video_request = P.VIDEO_AUTO   # what the operator wants; re-sent with every heartbeat
        self._loss = LossWindow()
        self._t0 = time.monotonic()
        self._hb_stop = threading.Event()
        self._hb_thread = threading.Thread(target=self._heartbeat, daemon=True)

    def start(self):
        self.link.start()
        self._hb_thread.start()

    def stop(self):
        self.stop_heartbeat()
        self.link.stop()

    def stop_heartbeat(self):
        self._hb_stop.set()

    def _heartbeat(self):
        """Every tick: tell the rover we're alive, how much of its traffic we're losing, and
        what video mode we want. Re-sending the wanted mode means a lost packet fixes itself."""
        while not self._hb_stop.is_set():
            now = time.monotonic()
            loss = self._loss.update(now, self.link.stats())
            try:
                self.link.send(P.HEARTBEAT, P.pack_heartbeat(int((now - self._t0) * 1000), loss))
                self.link.send(P.VIDEO_MODE, P.pack_video_mode(self.video_request))
            except OSError:
                pass   # network down; the dashboard shows the link as lost
            self._hb_stop.wait(1 / HEARTBEAT_HZ)

    def _on_frame(self, f):
        """Put a hint back together from its frames. A hint with a missing frame is simply not shown."""
        if f.type != P.HINT or not (d := P.decode(f)):
            return
        parts = self._hint_parts.setdefault(d["n"], {})
        parts[d["index"]] = d["text"]
        if len(parts) == d["count"]:
            self.hint = (d["n"], "".join(parts[i] for i in range(d["count"])), time.monotonic())
        for old in [k for k in self._hint_parts if k < d["n"] - 8]:
            del self._hint_parts[old]

    # commands
    def send_drive(self, throttle, steer):
        self.link.send(P.DRIVE, P.pack_drive(throttle, steer))

    def send_arm(self, vertical, horizontal, rotate):
        self.link.send(P.ARM, P.pack_arm(vertical, horizontal, rotate))

    def send_estop(self):
        for _ in range(3):   # the link is lossy; repeat
            self.link.send(P.ESTOP)

    def set_video_mode(self, mode):
        """mode: P.VIDEO_AUTO or a level 0..3. Takes effect within one heartbeat."""
        self.video_request = mode
        self.link.send(P.VIDEO_MODE, P.pack_video_mode(mode))

    # display
    def _line(self, label, mtype, fmt):
        item = self.link.latest.get(mtype)
        if item is None:
            return f"{label:<8} NO DATA"
        frame, t = item
        d = P.decode(frame)
        age = time.monotonic() - t
        flag = "  ** STALE **" if age > STALE_S else ""
        return f"{label:<8} {fmt(d) if d else 'bad payload':<34} {age:4.1f}s ago{flag}"

    def render(self):
        s = self.link.stats()
        lines = [f"LINK     rx={s['rx_frames']} lost={s['lost']} ({s['loss_pct']:.1f}%) bad_crc={s['bad_crc']}"]
        lines.append(self._line("STATUS", P.STATUS, lambda d: f"{d['state']}  battery {d['battery_pct']}%"))
        lines.append(self._line("VIDEO", P.STATUS, lambda d: (
            f"{LEVELS[d['video_level']]['name']} ({'auto' if d['video_auto'] else 'forced'})")))
        lines.append(self._line("TARGET", P.TARGET, lambda d: (
            f"survivor {d['survivor']}  {d['state']} {d['confidence']}%"
            + (f"  bearing {d['bearing']:+.1f}" if d["bearing"] is not None else "")
            + ("  FIRE WARNING" if d["fire"] else ""))))
        lines.append(self._line("THERMAL", P.THERMAL, lambda d: f"max {d['max_c']:.1f} C @ r{d['row']} c{d['col']}"))
        lines.append(self._line("SOUND", P.SOUND, lambda d: f"{d['spl_db']:.1f} dB  {d['ind']}"))
        lines.append(self._line("SMOKE", P.SMOKE, lambda d: f"{d['mg_m3']:.3f} mg/m3  {d['ind']}"
                                                          + ("  (warming up)" if d["warmup"] else "")))
        lines.append(self._line("GPS", P.GPS, lambda d: f"{d['lat']:.5f}, {d['lon']:.5f}  sats {d['sats']}  "
                                                       f"{'FIX' if d['fix'] else 'NO FIX'}"))
        return "\n".join(lines)


def run_demo():
    from fake_rover import FakeRover
    a, b = LoopbackTransport.pair(drop=0.05, corrupt=0.02)   # lossy simulated link
    rover = FakeRover(b, failsafe_s=1.0)
    bs = BaseStation(a)
    rover.start()
    bs.start()
    print("Driving for 3 s over a simulated lossy link...")
    for _ in range(30):
        bs.send_drive(50, 0)
        bs.send_arm(1, 0, 0)
        time.sleep(0.1)
    print(bs.render())
    print("rover state:", rover.state)
    print("\nStopping heartbeat and commands (simulating a dead link)...")
    bs.stop_heartbeat()
    time.sleep(1.8)
    print("rover failsafe active:", rover.state["failsafe"], "| drive:", rover.state["drive"],
          "| video:", LEVELS[rover.video.level]["name"])
    bs.stop()
    rover.stop()


def run_network(rover_ip, rover_port, local_port, interval):
    try:
        transport = UdpTransport(local_port, peer=(rover_ip, rover_port))
    except OSError as e:
        raise SystemExit(f"Can't listen on UDP port {local_port}: {e}. Try --local-port {local_port + 1}")
    bs = BaseStation(transport)
    bs.start()

    def show():
        while True:
            time.sleep(interval)
            print("\n" + bs.render())

    threading.Thread(target=show, daemon=True).start()
    usage = ("commands: drive <thr> <steer> | arm <v> <h> <rot> | video auto|full|reduced|snapshot|off "
             "| stop | estop | quit")
    try:
        while True:
            parts = input().split()
            if not parts:
                continue
            cmd, rest = parts[0], parts[1:]
            try:
                if cmd == "drive" and len(rest) == 2:
                    bs.send_drive(*[float(x) for x in rest])
                elif cmd == "arm" and len(rest) == 3:
                    bs.send_arm(*[float(x) for x in rest])
                elif cmd == "video" and len(rest) == 1 and rest[0] in MODES:
                    bs.set_video_mode(MODES[rest[0]])
                elif cmd == "stop":
                    bs.send_drive(0, 0)
                    bs.send_arm(0, 0, 0)
                elif cmd == "estop":
                    bs.send_estop()
                elif cmd == "quit":
                    break
                else:
                    print(usage)
            except ValueError:
                print(usage)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        bs.stop()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--rover-ip", help="rover's IP address on the HaLow network; leave out for the demo")
    ap.add_argument("--rover-port", type=int, default=9000)
    ap.add_argument("--local-port", type=int, default=9001, help="UDP port this laptop listens on")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between status prints")
    args = ap.parse_args()
    if args.rover_ip:
        try:
            ipaddress.ip_address(args.rover_ip)
        except ValueError:
            ap.error(f"'{args.rover_ip}' is not an IP address like 192.168.1.20")
        run_network(args.rover_ip, args.rover_port, args.local_port, args.interval)
    else:
        print("No --rover-ip given, so running the demo. For the real rover: "
              "python base_station.py --rover-ip 192.168.1.20\n")
        run_demo()
