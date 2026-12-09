"""What a simulated sensing subsystem reports. Used by fake_rover.py and the display test.

Scene(auto=True)   drifts randomly and stages survivor and fire events (the demo, and the
                   100-second timing run).
Scene(auto=False)  reports exactly the values you give it with set(...), so a test can send
                   "just inside" and "just outside" each limit.
"""
import random
import threading

import sensor_adapter as A

QUIET = dict(
    survivor="NONE", state="NONE", confidence=0, bearing=None, hint="no target in view", fire=False,
    spl=46.0, level=20, alert_mark=60, mic_ind="NONE",
    mg_m3=0.010, smoke_level=5, smoke_mark=75, warmup=False, smoke_ind="NONE",
    thermal_max=24.0, thermal_row=12, thermal_col=16,
    lat=35.0, lon=-90.0, sats=8, fix=True,
)

HINTS = {
    "NONE": "no target in view",
    "WARM_OBJECT": "warm object but no breathing sensed",
    "THERMAL_ONLY": "warm shape seen - move closer to check",
    "RADAR_ONLY": "person sensed but not visible - turn rover or check behind debris",
    "CONFIRMED": "living person confirmed by camera and radar",
}


class Scene:
    def __init__(self, auto=False, event_every=75):
        self.auto = auto
        self.event_every = max(event_every, 20)
        self.v = dict(QUIET)
        self._lock = threading.Lock()
        self._seq = 0
        self._frame_n = 0
        self._gps_n = 0

    def set(self, **values):
        unknown = set(values) - set(QUIET)
        if unknown:
            raise KeyError(f"unknown scene value(s): {sorted(unknown)}")
        with self._lock:
            self.v.update(values)

    def snapshot(self):
        with self._lock:
            return dict(self.v)

    # -- automatic behaviour: a quiet scene with a survivor event now and then, and one fire ----
    def _auto_step(self, seq):
        k = seq % (self.event_every * 3)
        v = self.v
        v["spl"] = max(30.0, random.gauss(47, 3))
        v["level"] = int(min(100, max(0, (v["spl"] - 30) / 60 * 100)))
        v["mg_m3"] = max(0.0, random.gauss(0.012, 0.004))
        v["smoke_level"] = int(min(100, v["mg_m3"] / 0.2 * 100))
        v["thermal_max"] = random.gauss(25.0, 1.0)
        v["survivor"], v["state"], v["confidence"], v["bearing"], v["fire"] = "NONE", "NONE", 0, None, False
        v["mic_ind"], v["smoke_ind"] = "NONE", "NONE"
        if self.event_every <= k < self.event_every + 12:          # radar only: possible survivor
            v.update(survivor="POSSIBLE", state="RADAR_ONLY", confidence=40)
        elif self.event_every + 12 <= k < self.event_every + 30:   # camera and radar agree: likely survivor
            v.update(survivor="LIKELY", state="CONFIRMED", confidence=90, bearing=random.uniform(-3, 3),
                     thermal_max=random.gauss(30.5, 0.5), spl=random.gauss(62, 2), level=75, mic_ind="HIGH")
        elif 2 * self.event_every <= k < 2 * self.event_every + 12:  # smoke
            v.update(mg_m3=random.gauss(0.17, 0.01), smoke_level=85, smoke_ind="HIGH", fire=True)
        v["hint"] = HINTS.get(v["state"], "")

    def next_status(self):
        with self._lock:
            self._seq += 1
            if self.auto:
                self._auto_step(self._seq)
            v = dict(self.v)
            seq = self._seq
        return A.make_status(seq, v["survivor"], v["state"], v["confidence"], v["bearing"], v["hint"],
                             v["spl"], v["level"], v["alert_mark"], v["mic_ind"], v["mg_m3"],
                             v["smoke_level"], v["smoke_mark"], v["warmup"], v["smoke_ind"], v["fire"])

    def next_frame(self):
        with self._lock:
            self._frame_n += 1
            v, n = dict(self.v), self._frame_n
        return A.make_frame(n, v["thermal_max"], v["thermal_row"], v["thermal_col"])

    def next_gps(self):
        with self._lock:
            self._gps_n += 1
            v, n = dict(self.v), self._gps_n
        return n, v["lat"], v["lon"], v["sats"], v["fix"]
