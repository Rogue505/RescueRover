"""Turns raw link state into what the dashboard shows. Pure logic, no GUI or HTTP code."""
import threading
import time
from collections import deque

import protocol as P
import sensor_ranges as R
from link import LossWindow
from video_policy import LEVELS

STALE_S = 2.0            # a reading older than this is flagged STALE
LINK_WARN_AGE_S = 1.5    # no frame for this long -> link WEAK
LINK_LOST_AGE_S = 3.0    # no frame for this long -> link LOST
LOSS_WARN_PCT = 15.0     # the 85% delivery goal: more than 15% loss -> WEAK
LOSS_WINDOW_S = 10.0     # loss is measured over roughly the last 10 s
BATTERY_WARN_PCT = 25

BADGES = {"in": "IN RANGE", "out": "OUT OF RANGE"}


def _sub(detail, age, state):
    parts = [detail] if detail else []
    if age is not None:
        parts.append(f"{age:.1f} s ago")
    if state == "stale":
        parts.append("STALE")
    return " · ".join(parts)


class Monitor:
    def __init__(self, bs):
        self.bs = bs
        self._events = deque(maxlen=200)
        self._loss = LossWindow(LOSS_WINDOW_S)
        self._seen = {"link": None, "rover": None, "video": None, "survivor": None}
        self._lock = threading.Lock()
        self.log("Dashboard started")

    def log(self, msg):
        self._events.append(f"{time.strftime('%H:%M:%S')}  {msg}")

    # -- helpers ------------------------------------------------------------
    def _get(self, mtype, now):
        """(decoded payload, age in s, frame) of the newest message of this type, or (None, None, None)."""
        item = self.bs.link.latest.get(mtype)
        if item is None:
            return None, None, None
        frame, t = item
        return P.decode(frame), now - t, frame

    def _link(self, now):
        stats = self.bs.link.stats()
        loss = self._loss.update(now, stats)
        times = [t for _, t in list(self.bs.link.latest.values())]
        if not times:
            return {"level": "idle", "text": "HaLow: waiting for rover"}, stats
        age = now - max(times)
        if age > LINK_LOST_AGE_S:
            level, word = "bad", "LOST"
        elif age > LINK_WARN_AGE_S or loss > LOSS_WARN_PCT:
            level, word = "warn", "WEAK"
        else:
            level, word = "ok", "OK"
        if level != self._seen["link"]:
            if self._seen["link"] is not None or level != "ok":
                self.log(f"HaLow link {word}")
            self._seen["link"] = level
        return {"level": level, "text": f"HaLow {word} · {loss:.0f}% loss · last rx {age:.1f} s ago"}, stats

    def _tile(self, mtype, now, fmt):
        """One sensor tile. fmt(decoded) -> (value, detail, verdict, note): verdict is "in", "out" or
        "none"; note replaces the badge when there is no verdict (e.g. "WARMING UP")."""
        d, age, frame = self._get(mtype, now)
        base = {"range": "none", "badge": "NO DATA", "n": None, "rx_ms": None}
        if age is None:
            return dict(base, value="—", sub="no data", state="nodata")
        if d is None:
            return dict(base, value="—", sub=_sub("bad payload", age, "stale"), state="stale", badge="STALE")
        value, detail, verdict, note = fmt(d)
        n, rx = d.get("n"), round(frame.rx_ms, 1)
        if age > STALE_S:   # an old reading never shows a range verdict
            return dict(base, value=value, sub=_sub(detail, age, "stale"), state="stale", badge="STALE", n=n, rx_ms=rx)
        state = {"in": "ok", "out": "out"}.get(verdict, "ok")
        return {"value": value, "sub": _sub(detail, age, state), "state": state, "range": verdict,
                "badge": BADGES.get(verdict, note), "n": n, "rx_ms": rx}

    @staticmethod
    def _thermal(d):
        verdict = "in" if R.thermal_in_range(d["max_c"]) else "out"
        return (f"{d['max_c']:.1f} °C", f"hottest at row {d['row']}, col {d['col']} · mean {d['mean_c']:.1f} · "
                f"min {d['min_c']:.1f}", verdict, "")

    @staticmethod
    def _sound(d):
        verdict = "in" if R.sound_in_range(d["level"], d["alert_mark"]) else "out"
        return (f"{d['spl_db']:.1f} dB", f"level {d['level']}% (alert line {d['alert_mark']}%) · {d['ind']}",
                verdict, "")

    @staticmethod
    def _smoke(d):
        if d["warmup"]:
            return f"{d['mg_m3']:.3f} mg/m³", "sensor warming up", "none", "WARMING UP"
        verdict = "in" if R.smoke_in_range(d["mg_m3"]) else "out"
        return f"{d['mg_m3']:.3f} mg/m³", f"level {d['level']}% (alarm line {d['alarm_mark']}%) · {d['ind']}", verdict, ""

    @staticmethod
    def _gps(d):
        verdict = "in" if R.gps_in_range(d["fix"], d["sats"]) else "out"
        return (f"{d['lat']:.5f}, {d['lon']:.5f}", f"{d['sats']} sats · {'FIX' if d['fix'] else 'NO FIX'}",
                verdict, "")

    @staticmethod
    def _radar(d):
        sees = not R.radar_in_range(d["state"])
        return ("Person sensed" if sees else "No person sensed",
                f"target {d['state']} {d['confidence']}%", "out" if sees else "in", "")

    def _survivor(self, now):
        """The banner: survivor assessment, target, hint and fire warning, all from the TARGET message."""
        d, age, frame = self._get(P.TARGET, now)
        if d is None:
            text = "no survivor data yet" if age is None else "bad survivor data"
            return {"level": "nodata", "text": "SURVIVOR: —", "target": "TARGET: —", "hint": text,
                    "fire": False, "stale": age is not None, "n": None, "rx_ms": None}
        level = R.survivor_level(d["survivor"])
        stale = age > STALE_S
        h = getattr(self.bs, "hint", None)
        hint = h[1] if h and now - h[2] <= STALE_S and d["n"] - h[0] in (0, 1) else ""
        bearing = f"bearing {d['bearing']:+.1f}°" if d["bearing"] is not None else "no direction"
        word = d["survivor"] or "NONE"
        if stale:   # keep the last result on screen, clearly marked, rather than letting it vanish
            hint = f"STALE: last report {age:.0f} s ago. {hint}".strip()
        cur, prev = (level, d["fire"]), self._seen["survivor"]
        if not stale and cur != prev:
            if level in ("possible", "likely", "unknown") and (prev is None or prev[0] != level):
                self.log(f"Survivor {word} ({d['state']} {d['confidence']}%)")
            elif level == "none" and prev is not None and prev[0] != "none":
                self.log("Survivor alert cleared")
            if d["fire"] and not (prev and prev[1]):
                self.log("FIRE / SMOKE WARNING")
            elif not d["fire"] and prev and prev[1]:
                self.log("Fire warning cleared")
            self._seen["survivor"] = cur
        return {"level": level, "text": f"SURVIVOR: {word}", "stale": stale,
                "target": f"TARGET: {d['state']} {d['confidence']}% · {bearing}",
                "hint": hint, "fire": d["fire"], "n": d["n"], "rx_ms": round(frame.rx_ms, 1)}

    def _rover(self, now):
        d, age, _ = self._get(P.STATUS, now)
        if d is None:
            return {"level": "idle", "text": "Rover: no status yet"}
        if age > STALE_S:
            return {"level": "warn", "text": f"Rover status stale ({age:.0f} s)"}
        if d["state"] != self._seen["rover"]:
            if self._seen["rover"] is not None or d["state"] != "OK":
                self.log(f"Rover state: {d['state']}")
            self._seen["rover"] = d["state"]
        level = "ok"
        if d["state"] == "ESTOP":
            level = "bad"
        elif d["state"] != "OK" or d["battery_pct"] < BATTERY_WARN_PCT:
            level = "warn"
        return {"level": level, "text": f"Rover {d['state']} · battery {d['battery_pct']}%"}

    def _video(self, now):
        """What the rover says it is sending. level None means 'don't show a picture':
        no status yet, or status too old to trust."""
        d, age, _ = self._get(P.STATUS, now)
        base = {"level": None, "name": None, "res": "", "fps": 0, "kbps": 0, "auto": True}
        if d is None:
            return dict(base, pill="idle", text="Video: no status yet")
        if age > STALE_S:
            return dict(base, pill="warn", text=f"Video: status stale ({age:.0f} s)")
        level, auto = d["video_level"], d["video_auto"]
        info = LEVELS[level]
        if (level, auto) != self._seen["video"]:
            if self._seen["video"] is not None:
                self.log(f"Video {info['name']} ({'auto' if auto else 'forced'})")
            self._seen["video"] = (level, auto)
        parts = [f"Video {info['name']}" if level != P.VIDEO_OFF else "Video paused"]
        if info["fps"]:
            parts += [info["res"], f"{info['fps']} fps"]
        parts.append("auto" if auto else "forced")
        return dict(base, level=level, name=info["name"], res=info["res"], fps=info["fps"],
                    kbps=info["kbps"], auto=auto, pill="ok" if level == P.VIDEO_FULL else "warn",
                    text=" · ".join(parts))

    # -- public -------------------------------------------------------------
    def snapshot(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            link, stats = self._link(now)
            tiles = {
                "thermal": self._tile(P.THERMAL, now, self._thermal),
                "radar": self._tile(P.TARGET, now, self._radar),
                "sound": self._tile(P.SOUND, now, self._sound),
                "smoke": self._tile(P.SMOKE, now, self._smoke),
                "gps": self._tile(P.GPS, now, self._gps),
            }
            return {
                "link": link,
                "rover": self._rover(now),
                "video": self._video(now),
                "tiles": tiles,
                "survivor": self._survivor(now),
                "stats": stats,
                "events": list(self._events)[-100:],
            }
