"""Framing for the rover <-> base station link.

Each frame travels as one UDP datagram over the HaLow network. This module defines
our own compact protocol (no MAVLink needed).

Frame layout (all multi-byte fields little-endian):

    | 0xA5 | TYPE | SEQ | LEN | PAYLOAD (0..64 bytes) | CRC16 (2 bytes) |

CRC16-CCITT (poly 0x1021, init 0xFFFF) covers TYPE, SEQ, LEN and PAYLOAD.
Bad or garbled frames are dropped; SEQ gaps are counted as lost frames.
"""
import struct
from dataclasses import dataclass

SYNC = 0xA5
MAX_PAYLOAD = 64
HEADER = 4            # SYNC, TYPE, SEQ, LEN
OVERHEAD = HEADER + 2  # plus CRC

# base station -> rover
HEARTBEAT = 0x01
ESTOP = 0x02
DRIVE = 0x10
ARM = 0x11
VIDEO_MODE = 0x12
# rover -> base station
STATUS = 0x20
THERMAL = 0x21
SMOKE = 0x22
SOUND = 0x23
GPS = 0x24
TARGET = 0x25     # survivor assessment + target state from the sensing subsystem's fusion step
HINT = 0x26       # the sensing subsystem's one-line advice for the operator

NAMES = {
    HEARTBEAT: "HEARTBEAT", ESTOP: "ESTOP", DRIVE: "DRIVE", ARM: "ARM", VIDEO_MODE: "VIDEO_MODE",
    STATUS: "STATUS", THERMAL: "THERMAL", SMOKE: "SMOKE", SOUND: "SOUND", GPS: "GPS",
    TARGET: "TARGET", HINT: "HINT",
}

# Sensor messages (THERMAL, SMOKE, SOUND, GPS, TARGET, HINT) all start with a 4-byte sample number `n`
# that goes up by one for every new reading. The display tests use it to match what was sent
# with what appeared on screen.
SAMPLE_TYPES = (THERMAL, SMOKE, SOUND, GPS, TARGET, HINT)

# Indicator words used by the sensing subsystem for the microphone and smoke sensor.
IND_NAMES = {0: "NONE", 1: "LOW", 2: "MEDIUM", 3: "HIGH"}
IND_CODES = {v: k for k, v in IND_NAMES.items()}
IND_UNKNOWN = 255
BEARING_NONE = -32768     # TARGET bearing value meaning "no direction"
HINT_CHUNK = MAX_PAYLOAD - 6   # text bytes per HINT frame (a long hint is sent as up to 4 frames)
HINT_CHUNKS_MAX = 4
SURVIVOR_TEXT = 8         # longest survivor word ("POSSIBLE")
STATE_TEXT = 12           # longest target state ("THERMAL_ONLY")

STATE_OK, STATE_FAILSAFE, STATE_ESTOP = 0, 1, 2
STATE_NAMES = {STATE_OK: "OK", STATE_FAILSAFE: "FAILSAFE", STATE_ESTOP: "ESTOP"}

# video levels, best to worst (see video_policy.LEVELS for what each one means)
VIDEO_FULL, VIDEO_REDUCED, VIDEO_SNAPSHOT, VIDEO_OFF = 0, 1, 2, 3
VIDEO_AUTO = 255   # VIDEO_MODE payload meaning "rover decides from link quality"


@dataclass
class Frame:
    type: int
    seq: int
    payload: bytes
    rx_ms: float = 0.0     # wall-clock time (ms) the datagram arrived at this computer; set by link.Link


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def encode(msg_type, seq, payload=b""):
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")
    body = bytes([msg_type, seq & 0xFF, len(payload)]) + payload
    return bytes([SYNC]) + body + struct.pack("<H", crc16(body))


class FrameParser:
    """Incremental parser: feed() raw bytes in any chunking, get whole valid frames back."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0
        self.garbage_bytes = 0

    def feed(self, data):
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(SYNC)
            if i < 0:
                self.garbage_bytes += len(self.buf)
                self.buf.clear()
                break
            if i > 0:
                self.garbage_bytes += i
                del self.buf[:i]
            if len(self.buf) < HEADER:
                break
            length = self.buf[3]
            if length > MAX_PAYLOAD:          # can't be a real header; resync
                self.garbage_bytes += 1
                del self.buf[0]
                continue
            total = OVERHEAD + length
            if len(self.buf) < total:
                break                         # wait for the rest
            body = bytes(self.buf[1:HEADER + length])
            (crc,) = struct.unpack_from("<H", self.buf, HEADER + length)
            if crc16(body) == crc:
                frames.append(Frame(body[0], body[1], body[3:]))
                del self.buf[:total]
            else:
                self.bad_crc += 1
                del self.buf[0]               # that SYNC was probably data; rescan
        return frames


# ---- payload helpers -------------------------------------------------------

def _clamp(v, lo, hi):
    return max(lo, min(hi, int(round(v))))


def pack_drive(throttle, steer):
    """throttle / steer in -100..100 (percent)."""
    return struct.pack("<bb", _clamp(throttle, -100, 100), _clamp(steer, -100, 100))


def pack_arm(vertical, horizontal, rotate):
    """Each axis -1, 0 or +1 (up/down, left/right, rotate ccw/cw). Press-and-hold style."""
    return struct.pack("<bbb", _clamp(vertical, -1, 1), _clamp(horizontal, -1, 1), _clamp(rotate, -1, 1))


def pack_heartbeat(uptime_ms, loss_pct=0):
    """loss_pct: the base station's measured loss of rover->base frames (0..100),
    so the rover knows how the link looks in both directions."""
    return struct.pack("<IB", uptime_ms & 0xFFFFFFFF, _clamp(loss_pct, 0, 100))


def pack_video_mode(mode):
    """mode: VIDEO_AUTO (rover adapts to the link) or a level 0..3 to force."""
    return struct.pack("<B", VIDEO_AUTO if mode == VIDEO_AUTO else _clamp(mode, 0, 3))


def pack_status(uptime_ms, battery_pct, state, video_level=VIDEO_FULL, video_auto=True):
    return struct.pack("<IBBBB", uptime_ms & 0xFFFFFFFF, _clamp(battery_pct, 0, 100), state,
                       _clamp(video_level, 0, 3), 1 if video_auto else 0)


def _text(s, size):
    """ASCII, NUL-padded / truncated to exactly `size` bytes."""
    return str(s).encode("ascii", "replace")[:size].ljust(size, b"\0")


def _untext(raw):
    return raw.split(b"\0", 1)[0].decode("ascii", "replace")


def pack_thermal(n, max_c, mean_c, min_c, row, col):
    """Result of one thermal camera frame: hottest / average / coolest pixel (deg C) and where the hottest is."""
    return struct.pack("<IhhhBB", n & 0xFFFFFFFF, _clamp(max_c * 10, -32768, 32767),
                       _clamp(mean_c * 10, -32768, 32767), _clamp(min_c * 10, -32768, 32767),
                       _clamp(row, 0, 255), _clamp(col, 0, 255))


def pack_smoke(n, mg_m3, level, alarm_mark, warmup, ind):
    """mg_m3: dust density; level / alarm_mark: bar position and alarm line, 0..100; ind: NONE/LOW/MEDIUM/HIGH."""
    return struct.pack("<IHBBBB", n & 0xFFFFFFFF, _clamp(mg_m3 * 1000, 0, 65535), _clamp(level, 0, 100),
                       _clamp(alarm_mark, 0, 100), 1 if warmup else 0, IND_CODES.get(ind, IND_UNKNOWN))


def pack_sound(n, spl_db, level, alert_mark, ind):
    """spl_db: sound level; level / alert_mark: bar position and alert line, 0..100."""
    return struct.pack("<IHBBB", n & 0xFFFFFFFF, _clamp(spl_db * 10, 0, 65535), _clamp(level, 0, 100),
                       _clamp(alert_mark, 0, 100), IND_CODES.get(ind, IND_UNKNOWN))


def pack_gps(n, lat, lon, sats, fix):
    return struct.pack("<IiiBB", n & 0xFFFFFFFF, _clamp(lat * 1e7, -2**31, 2**31 - 1),
                       _clamp(lon * 1e7, -2**31, 2**31 - 1), _clamp(sats, 0, 255), 1 if fix else 0)


def pack_target(n, survivor, state, confidence, bearing=None, fire=False):
    """survivor: e.g. "LIKELY"; state: e.g. "CONFIRMED"; confidence 0..100; bearing in degrees or None."""
    b = BEARING_NONE if bearing is None else _clamp(bearing * 10, -32767, 32767)
    return struct.pack("<I8s12sBhB", n & 0xFFFFFFFF, _text(survivor, SURVIVOR_TEXT), _text(state, STATE_TEXT),
                       _clamp(confidence, 0, 100), b, 1 if fire else 0)


def pack_hint(n, text):
    """The operator hint, as a list of payloads (one per HINT frame). Text is cut at 4 x 58 characters."""
    raw = str(text).encode("ascii", "replace")[:HINT_CHUNK * HINT_CHUNKS_MAX]
    pieces = [raw[i:i + HINT_CHUNK] for i in range(0, len(raw), HINT_CHUNK)] or [b""]
    return [struct.pack("<IBB", n & 0xFFFFFFFF, i, len(pieces)) + piece for i, piece in enumerate(pieces)]


def sample_id(frame):
    """The sample number of a sensor message, or None for other message types."""
    if frame.type in SAMPLE_TYPES and len(frame.payload) >= 4:
        return struct.unpack_from("<I", frame.payload)[0]
    return None


def decode(frame):
    """Frame -> dict of fields, or None if the type is unknown or the payload size is wrong."""
    t, p = frame.type, frame.payload
    try:
        if t == HEARTBEAT:
            up, loss = struct.unpack("<IB", p)
            return {"uptime_ms": up, "loss_pct": loss}
        if t == ESTOP:
            return {}
        if t == VIDEO_MODE:
            (mode,) = struct.unpack("<B", p)
            if mode != VIDEO_AUTO and mode > VIDEO_OFF:
                return None
            return {"mode": mode}
        if t == DRIVE:
            th, st = struct.unpack("<bb", p)
            return {"throttle": th, "steer": st}
        if t == ARM:
            v, h, r = struct.unpack("<bbb", p)
            return {"vertical": v, "horizontal": h, "rotate": r}
        if t == STATUS:
            up, batt, state, vlevel, vauto = struct.unpack("<IBBBB", p)
            if vlevel > VIDEO_OFF:
                return None
            return {"uptime_s": up / 1000, "battery_pct": batt, "state": STATE_NAMES.get(state, "?"),
                    "video_level": vlevel, "video_auto": bool(vauto)}
        if t == THERMAL:
            n, mx, mean, mn, row, col = struct.unpack("<IhhhBB", p)
            return {"n": n, "max_c": mx / 10, "mean_c": mean / 10, "min_c": mn / 10, "row": row, "col": col}
        if t == SMOKE:
            n, mg, level, mark, warm, ind = struct.unpack("<IHBBBB", p)
            return {"n": n, "mg_m3": mg / 1000, "level": level, "alarm_mark": mark, "warmup": bool(warm),
                    "ind": IND_NAMES.get(ind, "?")}
        if t == SOUND:
            n, db, level, mark, ind = struct.unpack("<IHBBB", p)
            return {"n": n, "spl_db": db / 10, "level": level, "alert_mark": mark, "ind": IND_NAMES.get(ind, "?")}
        if t == GPS:
            n, lat, lon, sats, fix = struct.unpack("<IiiBB", p)
            return {"n": n, "lat": lat / 1e7, "lon": lon / 1e7, "sats": sats, "fix": bool(fix)}
        if t == TARGET:
            n, surv, state, conf, bearing, fire = struct.unpack("<I8s12sBhB", p)
            return {"n": n, "survivor": _untext(surv), "state": _untext(state), "confidence": conf,
                    "bearing": None if bearing == BEARING_NONE else bearing / 10, "fire": bool(fire)}
        if t == HINT:
            if len(p) < 6:
                return None
            n, index, count = struct.unpack_from("<IBB", p)
            if count < 1 or count > HINT_CHUNKS_MAX or index >= count:
                return None
            return {"n": n, "index": index, "count": count, "text": p[6:].decode("ascii", "replace")}
    except struct.error:
        return None
    return None
