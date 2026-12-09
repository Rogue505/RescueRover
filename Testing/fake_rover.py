"""Simulated rover: lets you develop and test the base station with no hardware.

Every 0.2 s it sends rover status plus the sensing subsystem's results: survivor / target /
hint, microphone and smoke (5 per second). Once a second it sends a thermal summary and GPS.
The sensor data is built as the sensing subsystem's JSON packets and converted by
sensor_adapter.py, the same code the real rover uses. It obeys drive/arm commands and enters
FAILSAFE (stops everything) if nothing arrives from the base station for failsafe_s seconds.
E-STOP latches until the rover restarts. It also runs the adaptive video policy, so you can
watch the video level step down when the link gets bad.

Run it on its own to test the real network path (no HaLow hardware needed):

    python fake_rover.py                 # listens on UDP port 9000
    python web_ui.py --rover-ip 127.0.0.1
"""
import argparse
import threading
import time

import protocol as P
import sensor_adapter as A
from link import Link, LossWindow, UdpTransport
from sim_scene import Scene
from video_policy import VideoPolicy


class FakeRover:
    def __init__(self, transport, failsafe_s=1.0, event_every=75, video_recover_s=10.0, scene=None):
        self.link = Link(transport)
        self.link.handlers.append(self._on_frame)
        self.failsafe_s = failsafe_s
        self.scene = scene or Scene(auto=True, event_every=event_every)
        self.video = VideoPolicy(recover_s=video_recover_s)
        self.base_loss = 0.0             # loss the base station reports for rover->base frames
        self._own_loss = LossWindow()    # loss this rover sees for base->rover frames
        self.state = {"drive": (0, 0), "arm": (0, 0, 0), "failsafe": False, "estop": False}
        self._last_rx = time.monotonic()
        self._t0 = time.monotonic()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.link.start()
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1)
        self.link.stop()

    def _on_frame(self, f):
        self._last_rx = time.monotonic()
        self.state["failsafe"] = False
        if f.type == P.HEARTBEAT and (d := P.decode(f)):
            self.base_loss = d["loss_pct"]
        elif f.type == P.VIDEO_MODE and (d := P.decode(f)):
            self.video.set_mode(d["mode"])      # still works after an E-STOP
        elif f.type == P.ESTOP:
            self.state.update(estop=True, drive=(0, 0), arm=(0, 0, 0))
        elif self.state["estop"]:
            return
        elif f.type == P.DRIVE and (d := P.decode(f)):
            self.state["drive"] = (d["throttle"], d["steer"])
        elif f.type == P.ARM and (d := P.decode(f)):
            self.state["arm"] = (d["vertical"], d["horizontal"], d["rotate"])

    def _code(self):
        if self.state["estop"]:
            return P.STATE_ESTOP
        return P.STATE_FAILSAFE if self.state["failsafe"] else P.STATE_OK

    def _run(self):
        n = 0
        while not self._stop.is_set():
            now = time.monotonic()
            silence = now - self._last_rx
            if silence > self.failsafe_s and not self.state["estop"]:
                self.state.update(failsafe=True, drive=(0, 0), arm=(0, 0, 0))
            own_loss = self._own_loss.update(now, self.link.stats())
            self.video.update(now, silence, max(own_loss, self.base_loss))

            up = int((now - self._t0) * 1000)
            send = self.link.send
            send(P.STATUS, P.pack_status(up, 74, self._code(), self.video.level, self.video.auto))
            for mtype, payload in A.status_to_messages(self.scene.next_status()):
                send(mtype, payload)
            if n % 5 == 0:       # thermal summary and GPS once a second
                mtype, payload = A.frame_to_message(self.scene.next_frame())
                send(mtype, payload)
                send(P.GPS, P.pack_gps(*self.scene.next_gps()))
            n += 1
            time.sleep(0.2)


def main():
    ap = argparse.ArgumentParser(description="Simulated rover for testing the base station over UDP")
    ap.add_argument("--port", type=int, default=9000, help="UDP port to listen on (default 9000)")
    ap.add_argument("--event-every", type=int, default=75, help="a survivor/fire event every ~N*0.2 s (minimum 20)")
    args = ap.parse_args()
    try:
        transport = UdpTransport(args.port)
    except OSError as e:
        raise SystemExit(f"Can't listen on UDP port {args.port}: {e}. Is another copy already running?")
    rover = FakeRover(transport, event_every=args.event_every)
    rover.start()
    print(f"Simulated rover listening on UDP port {args.port}. Press Ctrl+C to stop.")
    last = None
    try:
        while True:
            time.sleep(0.5)
            s = rover.state
            cur = (s["drive"], s["arm"], s["failsafe"], s["estop"], rover.video.level, rover.video.auto)
            if cur != last:
                print(f"drive={s['drive']} arm={s['arm']} failsafe={s['failsafe']} estop={s['estop']} "
                      f"video level={rover.video.level} {'auto' if rover.video.auto else 'forced'}")
                last = cur
    except KeyboardInterrupt:
        pass
    finally:
        rover.stop()


if __name__ == "__main__":
    main()
