"""Expected ranges for every sensor, and the survivor alert rules. Edit the numbers here.

The dashboard shows an IN RANGE / OUT OF RANGE badge on each sensor tile. "Expected range" here
means the normal reading when nothing of interest is in view, so OUT OF RANGE is the operator's
cue that something needs attention (a warm body, a voice-band sound, smoke, a lost GPS fix).

The starting values were read off the sensing subsystem's own test screens, so confirm them
with that team (the rubric says the ranges come from the sensor tests):

  Thermal    hottest pixel <= 28.0 C. Their plot marks the body range as 28-40 C.
  Sound      level below the alert line (alert_mark). Both come from the sensing subsystem,
             which sets the line from the background noise, so there is no fixed dB number.
  Smoke      <= 0.050 mg/m3. Their plot marks LOW at about 0.05, MEDIUM at 0.10, ALARM at 0.15.
  Radar      in range when no person is sensed. Their code has no separate radar field, so this
             is taken from the target state (CONFIRMED or RADAR_ONLY means radar senses a person).
  GPS        a position fix with at least 4 satellites.

Change a limit here and the dashboard and the display test both follow it.
"""

THERMAL_MAX_C = 28.0
SMOKE_MG_M3 = 0.050
GPS_MIN_SATS = 4
RADAR_DETECT_STATES = ("CONFIRMED", "RADAR_ONLY")
THERMAL_DETECT_STATES = ("CONFIRMED", "THERMAL_ONLY")

# The sensing subsystem's survivor words that raise the alert banner. Anything else that
# arrives is shown as text on the target line but does not raise the banner.
SURVIVOR_ALERT = {"POSSIBLE": "possible", "LIKELY": "likely"}
SURVIVOR_CLEAR = ("NONE", "")


def thermal_in_range(max_c):
    return max_c <= THERMAL_MAX_C


def sound_in_range(level, alert_mark):
    return level < alert_mark


def smoke_in_range(mg_m3):
    return mg_m3 <= SMOKE_MG_M3


def radar_in_range(state):
    """Radar is 'in range' while it senses nobody."""
    return state not in RADAR_DETECT_STATES


def gps_in_range(fix, sats):
    return bool(fix) and sats >= GPS_MIN_SATS


def survivor_level(word):
    """'likely' / 'possible' raise the alert; 'none' is clear; 'unknown' is a word we don't recognise."""
    w = (word or "").strip().upper()
    if w in SURVIVOR_ALERT:
        return SURVIVOR_ALERT[w]
    return "none" if w in SURVIVOR_CLEAR else "unknown"


def describe():
    """Lines for the Settings window."""
    return {
        "Thermal in range": f"hottest pixel <= {THERMAL_MAX_C:g} °C",
        "Sound in range": "level below the alert line",
        "Smoke in range": f"<= {SMOKE_MG_M3:g} mg/m³",
        "Radar in range": "no person sensed",
        "GPS in range": f"fix with >= {GPS_MIN_SATS} satellites",
    }
