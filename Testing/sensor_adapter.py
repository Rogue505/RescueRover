"""Turns the sensing subsystem's JSON packets into base station link messages.

The sensing subsystem (a Pico 2) prints one JSON object per line, and pi4_receiver.py reads
them on the Raspberry Pi. Two kinds are used here, with exactly the fields pi4_receiver.py reads:

  {"type": "status", "seq": N, "survivor": "LIKELY",
   "fusion": {"state": "CONFIRMED", "confidence": 90, "has_bearing": true, "bearing": -0.4, "hint": "..."},
   "mic":    {"spl": 61.6, "level": 62, "alert_mark": 60, "ind": "HIGH"},
   "smoke":  {"mg_m3": 0.01, "level": 5, "alarm_mark": 75, "warmup": false, "ind": "NONE"},
   "fire_warning": false}

  {"type": "frame", "n": N, "w": 32, "h": 24, "scale": 100, "data": [768 whole numbers]}

The base station only needs results, so a thermal frame is boiled down to its hottest, average
and coolest temperature plus where the hottest pixel is. Everything fits in a 64-byte frame.
Any other fields in the packets (the sensing team's extras) are ignored.

The make_* functions build packets in this format for the simulator and the tests.
"""
import json

import protocol as P


class BadSensorPacket(ValueError):
    """A packet is missing a field or has a value of the wrong kind."""


def _get(d, *path):
    cur = d
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            raise BadSensorPacket("missing field " + ".".join(path))
        cur = cur[key]
    return cur


def _num(d, *path):
    v = _get(d, *path)
    if isinstance(v, bool) or not isinstance(v, (int, float)):
        raise BadSensorPacket("field " + ".".join(path) + " is not a number")
    return v


def _word(d, *path):
    v = _get(d, *path)
    if not isinstance(v, str):
        raise BadSensorPacket("field " + ".".join(path) + " is not text")
    return v


def status_to_messages(pkt):
    """One 'status' packet -> [(message type, payload), ...] for TARGET, SOUND, SMOKE and HINT (1-4 frames)."""
    n = int(_num(pkt, "seq"))
    has_bearing = bool(_get(pkt, "fusion", "has_bearing"))
    bearing = _num(pkt, "fusion", "bearing") if has_bearing else None
    messages = [
        (P.TARGET, P.pack_target(n, _word(pkt, "survivor"), _word(pkt, "fusion", "state"),
                                 _num(pkt, "fusion", "confidence"), bearing, bool(_get(pkt, "fire_warning")))),
        (P.SOUND, P.pack_sound(n, _num(pkt, "mic", "spl"), _num(pkt, "mic", "level"),
                               _num(pkt, "mic", "alert_mark"), _word(pkt, "mic", "ind"))),
        (P.SMOKE, P.pack_smoke(n, _num(pkt, "smoke", "mg_m3"), _num(pkt, "smoke", "level"),
                               _num(pkt, "smoke", "alarm_mark"), bool(_get(pkt, "smoke", "warmup")),
                               _word(pkt, "smoke", "ind"))),
    ]
    messages += [(P.HINT, chunk) for chunk in P.pack_hint(n, _word(pkt, "fusion", "hint"))]
    return messages


def frame_to_message(pkt):
    """One thermal 'frame' packet -> (THERMAL, payload) with min / mean / max and the hottest pixel's row and column."""
    w, h, scale = int(_num(pkt, "w")), int(_num(pkt, "h")), _num(pkt, "scale")
    data = _get(pkt, "data")
    if not isinstance(data, list) or w <= 0 or h <= 0 or len(data) != w * h or scale <= 0:
        raise BadSensorPacket("thermal frame has the wrong size")
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in data):
        raise BadSensorPacket("thermal frame has non-numeric pixels")
    temps = [v / scale for v in data]
    hottest = max(range(len(temps)), key=temps.__getitem__)
    return (P.THERMAL, P.pack_thermal(int(_num(pkt, "n")), temps[hottest], sum(temps) / len(temps),
                                      min(temps), hottest // w, hottest % w))


def packet_to_messages(pkt):
    """Any decoded JSON packet -> list of messages ([] for packet types we don't forward)."""
    if not isinstance(pkt, dict):
        return []
    kind = pkt.get("type")
    if kind == "status":
        return status_to_messages(pkt)
    if kind == "frame":
        return [frame_to_message(pkt)]
    return []


def line_to_messages(line):
    """A raw line from the sensing subsystem -> messages. Partial or non-JSON lines (normal at start-up) give []."""
    try:
        pkt = json.loads(line)
    except ValueError:
        return []
    return packet_to_messages(pkt)


# ---- packet builders for the simulator and tests ---------------------------------------

def make_status(seq, survivor="NONE", state="NONE", confidence=0, bearing=None,
                hint="no target", spl=46.0, level=20, alert_mark=60, mic_ind="NONE",
                mg_m3=0.010, smoke_level=5, smoke_mark=75, warmup=False, smoke_ind="NONE", fire=False):
    return {
        "type": "status", "seq": seq, "survivor": survivor,
        "fusion": {"state": state, "confidence": confidence, "has_bearing": bearing is not None,
                   "bearing": 0.0 if bearing is None else bearing, "hint": hint},
        "mic": {"spl": spl, "level": level, "alert_mark": alert_mark, "ind": mic_ind},
        "smoke": {"mg_m3": mg_m3, "level": smoke_level, "alarm_mark": smoke_mark,
                  "warmup": warmup, "ind": smoke_ind},
        "fire_warning": fire,
    }


def make_frame(n, max_c=24.0, row=12, col=16, base_c=20.0, w=32, h=24, scale=100):
    """A thermal frame that is `base_c` everywhere except one pixel at `max_c`."""
    data = [int(round(base_c * scale))] * (w * h)
    data[row * w + col] = int(round(max_c * scale))
    return {"type": "frame", "n": n, "w": w, "h": h, "scale": scale, "data": data}
