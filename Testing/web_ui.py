"""Base station dashboard: a local web page served by Python's built-in web server.

  python web_ui.py                              # demo with a simulated rover (no hardware)
  python web_ui.py --rover-ip 192.168.1.20      # real rover over the HaLow link
  python web_ui.py --rover-ip 192.168.1.20 --video-url http://192.168.1.20:8080/video

Then open http://127.0.0.1:8000 (it opens automatically). Nothing to install: it uses only
Python's standard library. The page only listens on this computer.

Safety: the page sends the held drive/arm command ~10 times a second. If it stops
(tab closed, browser frozen, page lost focus) the stream falls back to zero within
0.5 s, and the rover's own heartbeat failsafe covers the radio side.
"""
import argparse
import ipaddress
import json
import math
import os
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import sensor_ranges
from base_station import BaseStation
from link import LoopbackTransport, UdpTransport, now_ms
from video_policy import MODES
from viewmodel import Monitor, STALE_S

HERE = os.path.dirname(os.path.abspath(__file__))


class Controller:
    CMD_TIMEOUT_S = 0.5

    def __init__(self, bs, meta, video_url=None, demo=False):
        self.bs = bs
        self.meta = dict(meta, **{"Readings flagged STALE after": f"{STALE_S} s"}, **sensor_ranges.describe())
        self.video_url = video_url
        self.demo = demo
        self.monitor = Monitor(bs)
        self.estop = False
        self._cmd = {"drive": (0, 0), "arm": (0, 0, 0), "t": 0.0}
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._stream, daemon=True)
        self._last_err = None
        # filled in by the page when it is opened with ?test (see display_test.py)
        self.display_records = []
        self.layout = None
        self.page_seen_ms = None
        self.page_hidden_seen = False

    def add_report(self, body):
        """What the page says it drew (only sent when the page is opened with ?test)."""
        records = body.get("records")
        with self._lock:
            if isinstance(records, list) and len(self.display_records) < 200000:
                self.display_records.extend(r for r in records if isinstance(r, dict))
            if isinstance(body.get("layout"), dict):
                self.layout = body["layout"]
            if body.get("hidden"):
                self.page_hidden_seen = True
            self.page_seen_ms = now_ms()

    def start(self):
        self.bs.start()
        self._thread.start()

    def stop(self):
        self._stop.set()
        self.bs.stop()

    def set_cmd(self, drive, arm):
        with self._lock:
            self._cmd = {"drive": tuple(drive), "arm": tuple(arm), "t": time.monotonic()}

    def set_video(self, name):
        self.bs.set_video_mode(MODES[name])
        self.monitor.log(f"Video mode requested: {name}")

    def do_estop(self):
        with self._lock:
            first = not self.estop
            self.estop = True
        if first:
            self.monitor.log("E-STOP sent")
        self.bs.send_estop()

    def _stream(self):
        while not self._stop.is_set():
            with self._lock:
                cmd, estop = dict(self._cmd), self.estop
            if not estop:
                fresh = time.monotonic() - cmd["t"] < self.CMD_TIMEOUT_S
                drive = cmd["drive"] if fresh else (0, 0)
                arm = cmd["arm"] if fresh else (0, 0, 0)
                try:
                    self.bs.send_drive(*drive)
                    self.bs.send_arm(*arm)
                except Exception as e:   # e.g. network adapter unplugged
                    if str(e) != self._last_err:
                        self.monitor.log(f"Send failed: {e}")
                        self._last_err = str(e)
            time.sleep(0.1)

    def snapshot(self):
        snap = self.monitor.snapshot()
        snap["estop"] = self.estop
        snap["meta"] = self.meta
        snap["video"].update(url=self.video_url, demo=self.demo)
        return snap


def _numbers(value, n):
    ok = (isinstance(value, list) and len(value) == n and
          all(isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x) for x in value))
    if not ok:
        raise ValueError("bad command")
    return value


class Handler(BaseHTTPRequestHandler):
    ctl = None
    allowed_hosts = set()

    def log_message(self, *args):
        pass

    def _allowed(self):
        """Reject requests from other web pages or rebinding tricks: only our own page may drive the rover."""
        if self.headers.get("Host", "") not in self.allowed_hosts:
            return False
        origin = self.headers.get("Origin")
        return origin is None or origin.split("://", 1)[-1] in self.allowed_hosts

    def _send(self, code, body, ctype="application/json"):
        data = body if isinstance(body, bytes) else body.encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if not self._allowed():
            return self._send(403, '{"error":"forbidden"}')
        path = self.path.split("?", 1)[0]
        if path in ("/", "/index.html"):
            with open(os.path.join(HERE, "dashboard.html"), "rb") as f:
                return self._send(200, f.read(), "text/html; charset=utf-8")
        if path == "/api/state":
            return self._send(200, json.dumps(self.ctl.snapshot()))
        if path == "/favicon.ico":
            return self._send(204, b"")
        self._send(404, '{"error":"not found"}')

    def do_POST(self):
        if not self._allowed():
            return self._send(403, '{"error":"forbidden"}')
        length = int(self.headers.get("Content-Length") or 0)
        if length > (262144 if self.path == "/api/report" else 2048):
            return self._send(413, '{"error":"too large"}')
        raw = self.rfile.read(length) if length else b""
        if self.path == "/api/report":
            try:
                body = json.loads(raw or b"{}")
            except ValueError:
                return self._send(400, '{"error":"bad report"}')
            if not isinstance(body, dict):
                return self._send(400, '{"error":"bad report"}')
            self.ctl.add_report(body)
            return self._send(200, "{}")
        if self.path == "/api/estop":
            self.ctl.do_estop()
            return self._send(200, json.dumps(self.ctl.snapshot()))
        if self.path == "/api/cmd":
            try:
                body = json.loads(raw or b"{}")
                drive = _numbers(body.get("drive"), 2)
                arm = _numbers(body.get("arm"), 3)
            except (ValueError, AttributeError):
                return self._send(400, '{"error":"bad command"}')
            self.ctl.set_cmd(drive, arm)
            return self._send(200, json.dumps(self.ctl.snapshot()))
        if self.path == "/api/video":
            try:
                mode = json.loads(raw or b"{}").get("mode")
            except (ValueError, AttributeError):
                mode = None
            if not isinstance(mode, str) or mode not in MODES:
                return self._send(400, '{"error":"bad video mode"}')
            self.ctl.set_video(mode)
            return self._send(200, json.dumps(self.ctl.snapshot()))
        self._send(404, '{"error":"not found"}')


def make_server(ctl, http_port):
    server = ThreadingHTTPServer(("127.0.0.1", http_port), Handler)
    port = server.server_address[1]
    Handler.ctl = ctl
    Handler.allowed_hosts = {f"127.0.0.1:{port}", f"localhost:{port}"}
    return server


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--rover-ip", help="rover's IP address on the HaLow network; leave out to run the demo")
    ap.add_argument("--rover-port", type=int, default=9000)
    ap.add_argument("--local-port", type=int, default=9001, help="UDP port this laptop listens on")
    ap.add_argument("--video-url", help="MJPEG video stream from the rover")
    ap.add_argument("--http-port", type=int, default=8000)
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    rover = None
    if args.rover_ip:
        try:
            ipaddress.ip_address(args.rover_ip)
        except ValueError:
            ap.error(f"'{args.rover_ip}' is not an IP address like 192.168.1.20")
        try:
            transport = UdpTransport(args.local_port, peer=(args.rover_ip, args.rover_port))
        except OSError as e:
            raise SystemExit(f"Can't listen on UDP port {args.local_port}: {e}. "
                             f"Is another copy running? Try --local-port {args.local_port + 1}")
        meta = {"Mode": "HaLow link", "Rover": f"{args.rover_ip}:{args.rover_port}",
                "This laptop listens on UDP port": args.local_port,
                "Video URL": args.video_url or "not set"}
        demo = False
    else:
        from fake_rover import FakeRover
        print("No --rover-ip given, so running the demo with a simulated rover.")
        transport, rover_side = LoopbackTransport.pair(drop=0.05, corrupt=0.02)
        rover = FakeRover(rover_side, event_every=75)
        rover.start()
        meta = {"Mode": "Demo (simulated rover and video)"}
        demo = True

    ctl = Controller(BaseStation(transport), meta, video_url=args.video_url, demo=demo)
    try:
        server = make_server(ctl, args.http_port)
    except OSError:
        raise SystemExit(f"Port {args.http_port} is busy. Try: python web_ui.py --http-port {args.http_port + 1}")
    ctl.start()
    url = f"http://127.0.0.1:{args.http_port}"
    print(f"Dashboard running at {url}   (press Ctrl+C to stop)")
    if not args.no_browser:
        webbrowser.open(url)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        ctl.stop()
        if rover:
            rover.stop()


if __name__ == "__main__":
    main()
