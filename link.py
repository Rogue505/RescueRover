"""Transport + link layer.

Transports only need write(bytes), read(timeout) -> bytes (b"" on timeout) and close():
  * UdpTransport      - the real thing: one frame per UDP datagram over the HaLow network
  * LoopbackTransport - in-memory pair with optional drop/corruption, for demos and tests
"""
import queue
import random
import socket
import threading
import time
from collections import deque

from protocol import FrameParser, encode

# A precise wall clock in milliseconds. time.time() can be coarse on Windows, so anchor the
# high-resolution counter to it once. The display tests compare this with the browser's clock
# (both are the same computer's clock), so they need no clock syncing.
_WALL0 = time.time()
_PERF0 = time.perf_counter()


def now_ms():
    return (_WALL0 + (time.perf_counter() - _PERF0)) * 1000.0


class LoopbackTransport:
    def __init__(self, drop=0.0, corrupt=0.0):
        self._rx = queue.Queue()
        self.peer = None
        self.drop = drop        # chance a whole write is lost
        self.corrupt = corrupt  # chance one byte of a write is flipped

    @staticmethod
    def pair(drop=0.0, corrupt=0.0):
        a, b = LoopbackTransport(drop, corrupt), LoopbackTransport(drop, corrupt)
        a.peer, b.peer = b, a
        return a, b

    def write(self, data):
        if self.peer is None or random.random() < self.drop:
            return
        if random.random() < self.corrupt:
            data = bytearray(data)
            data[random.randrange(len(data))] ^= 0xFF
            data = bytes(data)
        self.peer._rx.put(bytes(data))

    def read(self, timeout=0.1):
        try:
            return self._rx.get(timeout=timeout)
        except queue.Empty:
            return b""

    def close(self):
        pass


class UdpTransport:
    """One protocol frame per UDP datagram, over the HaLow network.

    Base station:  UdpTransport(9001, peer=(rover_ip, 9000))
    Rover:         UdpTransport(9000)    # learns the base station's address from its first datagram

    When a peer is given, datagrams from any other IP address are ignored.
    """

    def __init__(self, local_port, peer=None, bind_host="0.0.0.0"):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_host, local_port))
        self.sock.settimeout(0.1)
        self.peer = peer
        self.send_errors = 0

    @property
    def port(self):
        return self.sock.getsockname()[1]

    def write(self, data):
        if self.peer is None:
            return
        try:
            self.sock.sendto(data, self.peer)
        except OSError:          # network down or unplugged: the link indicator will show it
            self.send_errors += 1

    def read(self, timeout=0.1):
        try:
            data, addr = self.sock.recvfrom(2048)
        except (socket.timeout, OSError):   # includes Windows' "port unreachable" reset
            return b""
        if self.peer is None:
            self.peer = addr
        elif addr[0] != self.peer[0]:
            return b""
        return data

    def close(self):
        self.sock.close()


class LossWindow:
    """Loss over roughly the last `window_s` seconds, from a Link's running totals."""

    def __init__(self, window_s=10.0):
        self.window_s = window_s
        self._samples = deque()

    def update(self, now, stats):
        if not self._samples or now - self._samples[-1][0] >= 0.5:
            self._samples.append((now, stats["rx_frames"], stats["lost"]))
        while len(self._samples) > 2 and now - self._samples[0][0] > self.window_s:
            self._samples.popleft()
        _, rx0, lost0 = self._samples[0]
        d_lost = stats["lost"] - lost0
        total = (stats["rx_frames"] - rx0) + d_lost
        return 100.0 * d_lost / total if total else 0.0


class Link:
    """Background reader + sequence-numbered sender with loss statistics."""

    def __init__(self, transport):
        self.t = transport
        self.parser = FrameParser()
        self.handlers = []          # callables taking a Frame
        self.latest = {}            # msg type -> (Frame, time.monotonic())
        self.rx_frames = 0
        self.rx_lost = 0
        self._tx_seq = 0
        self._last_seq = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(timeout=1)
        self.t.close()

    def send(self, msg_type, payload=b""):
        with self._lock:
            seq = self._tx_seq
            self._tx_seq = (seq + 1) & 0xFF
        self.t.write(encode(msg_type, seq, payload))

    def stats(self):
        with self._lock:
            total = self.rx_frames + self.rx_lost
            return {
                "rx_frames": self.rx_frames,
                "lost": self.rx_lost,
                "bad_crc": self.parser.bad_crc,
                "loss_pct": 100.0 * self.rx_lost / total if total else 0.0,
            }

    def _run(self):
        while not self._stop.is_set():
            data = self.t.read(0.1)
            if data:
                t_rx = now_ms()          # stamped as soon as the datagram is in our hands
                for f in self.parser.feed(data):
                    f.rx_ms = t_rx
                    self._on_frame(f)

    def _on_frame(self, f):
        now = time.monotonic()
        with self._lock:
            if self._last_seq is not None:
                self.rx_lost += (f.seq - self._last_seq - 1) & 0xFF
            self._last_seq = f.seq
            self.rx_frames += 1
            self.latest[f.type] = (f, now)
        for h in list(self.handlers):
            h(f)
