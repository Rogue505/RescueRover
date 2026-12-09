"""Decides how much video the rover should send so control traffic always gets through.

The rover calls update() a few times a second with (a) how long it has been since it last
heard anything from the base station and (b) how much traffic is being lost. Video steps DOWN
immediately when the link gets worse, and steps back UP one level at a time only after the
link has looked better for `recover_s` seconds in a row, so it does not flicker. The operator
can override with set_mode(); VIDEO_AUTO hands control back to the rover.

The numbers in LEVELS and THRESHOLDS are starting values to tune on the real link.
"""
import threading

import protocol as P

LEVELS = (
    {"name": "Full",     "res": "640x480", "fps": 15, "kbps": 2000},
    {"name": "Reduced",  "res": "320x240", "fps": 10, "kbps": 400},
    {"name": "Snapshot", "res": "320x240", "fps": 1,  "kbps": 40},
    {"name": "Off",      "res": "-",       "fps": 0,  "kbps": 0},
)

# What the dashboard buttons / command line say -> protocol value
MODES = {"auto": P.VIDEO_AUTO, "full": P.VIDEO_FULL, "reduced": P.VIDEO_REDUCED,
         "snapshot": P.VIDEO_SNAPSHOT, "off": P.VIDEO_OFF}

# (silence in seconds, loss in percent, level): the link is at least this bad when EITHER is exceeded.
# Checked worst first. Loss above 15% already breaks the 85% delivery goal, so video backs off earlier.
THRESHOLDS = (
    (3.0, 40.0, P.VIDEO_OFF),
    (1.5, 25.0, P.VIDEO_SNAPSHOT),
    (0.8, 10.0, P.VIDEO_REDUCED),
)


def target_level(silence_s, loss_pct):
    for max_silence, max_loss, level in THRESHOLDS:
        if silence_s > max_silence or loss_pct > max_loss:
            return level
    return P.VIDEO_FULL


class VideoPolicy:
    def __init__(self, recover_s=10.0):
        self.recover_s = recover_s
        self._auto_level = P.VIDEO_FULL
        self._forced = None
        self._better_since = None
        self._lock = threading.Lock()

    def update(self, now, silence_s, loss_pct):
        target = target_level(silence_s, loss_pct)
        with self._lock:
            if target > self._auto_level:          # worse: react immediately
                self._auto_level = target
                self._better_since = None
            elif target < self._auto_level:        # better: wait, then climb one step at a time
                if self._better_since is None:
                    self._better_since = now
                elif now - self._better_since >= self.recover_s:
                    self._auto_level -= 1
                    self._better_since = now
            else:
                self._better_since = None
            return self._effective()

    def set_mode(self, mode):
        """VIDEO_AUTO, or a level 0..3 to force. Anything else is ignored."""
        with self._lock:
            if mode == P.VIDEO_AUTO:
                self._forced = None
            elif isinstance(mode, int) and 0 <= mode <= P.VIDEO_OFF:
                self._forced = mode

    def _effective(self):
        return self._auto_level if self._forced is None else self._forced

    @property
    def level(self):
        with self._lock:
            return self._effective()

    @property
    def auto(self):
        with self._lock:
            return self._forced is None
