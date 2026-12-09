#!/usr/bin/env python3
"""Display tests for the base station: rubric items 3 and 4.

  python display_test.py                 # opens the dashboard in your normal browser (about 2.5 minutes)
  python display_test.py --duration 20   # quick dry run
  python display_test.py --headless      # no visible window; needs "pip install playwright" and Chrome

What it does
  The program starts a simulated rover and the real base station (the same code and the same
  dashboard page you use with the rover), opens the dashboard, and sends sensor data. The page
  reports back what it actually drew, and the test compares that with what was sent.

  Rubric 3  Every update must be on screen within 250 ms of the laptop receiving it, for at least
            90% of updates. Measured over 100 seconds of normal sensor traffic.
  Rubric 4  (a) Each sensor value's IN RANGE / OUT OF RANGE badge is correct at least 95% of the time.
            Values just inside, just outside and far outside each limit are sent.
            (b) The survivor alert (and the fire warning) appears whenever the sensors report one.
            (c) Every sensor value is visible on the first screen: no scrolling, no clicks, nothing cut off.

Keep the browser window visible and in front for the whole run. Browsers slow a hidden tab down,
and that would show up as late updates. The test notices and tells you.

Every run is saved in its own time-stamped folder inside display_test_results, so running the
test again never overwrites an earlier run. Each run folder holds:
  summary.txt            the pass / fail report
  results.json           the same results in machine-readable form, with the run settings and limits
  messages_received.csv  EVERY message the base station received during the run (all types, in order),
                         with test phase, receive time, sample number, raw bytes and decoded values
  steps.csv              the scripted values sent in the indicator test, with the time of each step
  screen_records.csv     what the dashboard reported drawing (value, badge, banner) and when
  timing.csv, indicators.csv   one row per judged update
  screenshots (.png)     with --headless
display_test_results/history.csv gets one line per run, so you can compare runs.
"""
import argparse
import bisect
import csv
import datetime
import json
import os
import platform
import statistics
import sys
import threading
import time
import webbrowser

import protocol as P
import sensor_ranges as R
import web_ui
from base_station import BaseStation
from fake_rover import FakeRover
from link import UdpTransport, now_ms
from sim_scene import QUIET, Scene

DEADLINE_MS = 250.0       # rubric 3: on screen within this long after the laptop received it
TIMING_GOAL_PCT = 90.0    # rubric 3: for at least this share of updates
INDICATOR_GOAL_PCT = 95.0  # rubric 4: range badge correct at least this often
ALERT_GOAL_PCT = 100.0    # rubric 4: the survivor alert / fire warning must never be missed
DWELL_S = 0.8             # how long each scripted value is held (about 4 updates)

# which dashboard element(s) each message type feeds
ELEMENTS = {P.THERMAL: ["thermal"], P.SOUND: ["sound"], P.SMOKE: ["smoke"], P.GPS: ["gps"],
            P.TARGET: ["radar", "survivor"]}

# Scripted values for the indicator test: (sensor, how it relates to the limit, scene values)
STEPS = (
    [("thermal", "inside", {"thermal_max": v}) for v in (18.0, 22.0, R.THERMAL_MAX_C - 0.1)] +
    [("thermal", "just outside", {"thermal_max": R.THERMAL_MAX_C + 0.1})] +
    [("thermal", "far outside", {"thermal_max": v}) for v in (31.0, 36.5, 45.0)] +
    [("sound", "inside", {"level": v, "spl": 40 + v / 2}) for v in (0, 20, 59)] +
    [("sound", "just outside", {"level": 61, "spl": 70.0})] +
    [("sound", "far outside", {"level": v, "spl": 40 + v / 2, "mic_ind": "HIGH"}) for v in (80, 100)] +
    [("smoke", "inside", {"mg_m3": v}) for v in (0.0, 0.010, R.SMOKE_MG_M3 - 0.001)] +
    [("smoke", "just outside", {"mg_m3": R.SMOKE_MG_M3 + 0.001, "smoke_ind": "LOW"})] +
    [("smoke", "far outside", {"mg_m3": v, "smoke_ind": "HIGH"}) for v in (0.171, 0.6)] +
    [("smoke", "warming up", {"mg_m3": 0.010, "warmup": True})] +
    [("radar", "inside", {"state": s, "survivor": "NONE"}) for s in ("NONE", "WARM_OBJECT", "THERMAL_ONLY")] +
    [("radar", "far outside", {"state": s, "survivor": "POSSIBLE", "confidence": 40}) for s in ("RADAR_ONLY", "CONFIRMED")] +
    [("gps", "inside", {"fix": True, "sats": 8}), ("gps", "inside", {"fix": True, "sats": R.GPS_MIN_SATS}),
     ("gps", "just outside", {"fix": True, "sats": R.GPS_MIN_SATS - 1}),
     ("gps", "far outside", {"fix": False, "sats": 0})] +
    [("survivor", "none", {"survivor": "NONE", "state": "NONE"}),
     ("survivor", "possible", {"survivor": "POSSIBLE", "state": "RADAR_ONLY", "confidence": 40,
                               "hint": "person sensed but not visible - turn rover or check behind debris"}),
     ("survivor", "likely", {"survivor": "LIKELY", "state": "CONFIRMED", "confidence": 90, "bearing": -0.4,
                             "hint": "living person confirmed by camera and radar"}),
     ("survivor", "none", {"survivor": "NONE", "state": "NONE"}),
     ("survivor", "fire", {"fire": True, "mg_m3": 0.2, "smoke_ind": "HIGH"}),
     ("survivor", "fire + likely", {"fire": True, "survivor": "LIKELY", "state": "CONFIRMED", "confidence": 90,
                                    "bearing": 3.2, "hint": "living person confirmed by camera and radar"}),
     ("survivor", "none", {"survivor": "NONE", "state": "NONE"})]
)

# the longest text the screen has to show (checked for cut-off text at the end)
WORST_CASE = dict(fire=True, survivor="POSSIBLE", state="THERMAL_ONLY", confidence=100, bearing=-12.3,
                  hint="person sensed but not visible - turn rover or check behind debris",
                  thermal_max=44.4, thermal_row=23, thermal_col=31, mg_m3=0.612, smoke_ind="MEDIUM",
                  lat=-35.12345, lon=-179.12345, sats=12, spl=100.0, level=100, mic_ind="MEDIUM")


# ---- what the correct answer is (written out separately from the dashboard code) ---------

def expected_range(msg_type, d):
    if msg_type == P.THERMAL:
        return "in" if d["max_c"] <= R.THERMAL_MAX_C else "out"
    if msg_type == P.SOUND:
        return "in" if d["level"] < d["alert_mark"] else "out"
    if msg_type == P.SMOKE:
        if d["warmup"]:
            return "none"
        return "in" if d["mg_m3"] <= R.SMOKE_MG_M3 else "out"
    if msg_type == P.GPS:
        return "in" if (d["fix"] and d["sats"] >= R.GPS_MIN_SATS) else "out"
    if msg_type == P.TARGET:   # radar tile
        return "out" if d["state"] in R.RADAR_DETECT_STATES else "in"
    raise ValueError(msg_type)


def expected_level(d):
    word = d["survivor"].strip().upper()
    if word in R.SURVIVOR_ALERT:
        return R.SURVIVOR_ALERT[word]
    return "none" if word in R.SURVIVOR_CLEAR else "unknown"


# ---- the test rig -----------------------------------------------------------------------

class Rig:
    """Simulated rover + the real base station + the dashboard web server, all on this computer."""

    def __init__(self):
        self.scene = Scene(auto=True)
        rover_t = UdpTransport(0, bind_host="127.0.0.1")
        self.rover = FakeRover(rover_t, scene=self.scene)
        base_t = UdpTransport(0, peer=("127.0.0.1", rover_t.port), bind_host="127.0.0.1")
        self.ctl = web_ui.Controller(BaseStation(base_t), {"Mode": "Display test (simulated rover)"}, demo=True)
        self.rx = []        # (message type, sample number, rx_ms, decoded) for every sensor message received
        self.log = []       # every message received, for messages_received.csv
        self.steps = []     # the scripted indicator steps as they were applied
        self.phase = "setup"
        self.ctl.bs.link.handlers.append(self._on_rx)
        self.server = web_ui.make_server(self.ctl, 0)
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    def _on_rx(self, f):
        n = P.sample_id(f)
        try:
            decoded = P.decode(f)
        except Exception as e:                      # keep a record even of a message we cannot read
            decoded = {"decode_error": str(e)}
        if n is not None and f.type in ELEMENTS:
            self.rx.append((f.type, n, f.rx_ms, decoded))
        self.log.append({"phase": self.phase, "time": datetime.datetime.fromtimestamp(f.rx_ms / 1000).strftime("%H:%M:%S.%f")[:-3],
                         "rx_ms": round(f.rx_ms, 3), "type": P.NAMES.get(f.type, hex(f.type)),
                         "seq": f.seq, "n": "" if n is None else n, "payload_bytes": len(f.payload),
                         "wire_hex": P.encode(f.type, f.seq, f.payload).hex(),
                         "decoded": json.dumps(decoded, default=str, sort_keys=True)})

    def start(self):
        self.ctl.start()
        self.rover.start()
        self._thread.start()

    def stop(self):
        self.server.shutdown()
        self.server.server_close()
        self.ctl.stop()
        self.rover.stop()

    @property
    def url(self):
        return f"http://127.0.0.1:{self.port}/?test=1"


class Browser:
    """Your normal browser (default), or an invisible Chrome driven by Playwright (--headless)."""

    def __init__(self, headless, size):
        self.headless, self.size = headless, size
        self._pw = self._browser = self.page = None

    def open(self, url):
        if not self.headless:
            if not webbrowser.open(url):
                print(f"Couldn't open a browser by itself. Open this address yourself: {url}")
            return
        try:
            from playwright.sync_api import sync_playwright
        except ImportError:
            raise SystemExit("--headless needs Playwright: pip install playwright   (then: playwright install chromium)")
        self._pw = sync_playwright().start()
        args = ["--no-sandbox"] if getattr(os, "geteuid", lambda: 1)() == 0 else []
        try:
            self._browser = self._pw.chromium.launch(args=args)
        except Exception:
            self._browser = self._pw.chromium.launch(channel="chrome", args=args)
        self.page = self._browser.new_page(viewport={"width": self.size[0], "height": self.size[1]})
        self.page.goto(url)

    def resize(self, w, h):
        if self.page:
            self.page.set_viewport_size({"width": w, "height": h})

    def screenshot(self, path):
        if self.page:
            self.page.screenshot(path=path)

    def close(self):
        if self._browser:
            self._browser.close()
            self._pw.stop()


def pause(seconds):
    time.sleep(seconds)


def wait_for_page(rig, timeout=60):
    t0 = time.time()
    while rig.ctl.page_seen_ms is None:
        if time.time() - t0 > timeout:
            return False
        time.sleep(0.2)
    return True


def fresh_layout(rig, wait=1.4):
    rig.ctl.layout = None
    t0 = time.time()
    while rig.ctl.layout is None and time.time() - t0 < wait + 3:
        time.sleep(0.1)
    return rig.ctl.layout


# ---- analysis ---------------------------------------------------------------------------

def per_element_display(records):
    """id -> (sorted sample numbers, shown times in the same order, {n: record})."""
    out = {}
    for r in sorted(records, key=lambda r: (r["id"], r["shown_ms"])):
        ns, shown, by_n = out.setdefault(r["id"], ([], [], {}))
        if by_n.get(r["n"]) is None:
            by_n[r["n"]] = r
        if not ns or r["n"] > ns[-1]:
            ns.append(r["n"])
            shown.append(r["shown_ms"])
    return out


def timing_rows(rx, display):
    """One row per (update, screen element): how long until that update, or a newer one, was on screen."""
    rows = []
    for mtype, n, rx_ms, _ in rx:
        for el in ELEMENTS[mtype]:
            ns, shown, _by = display.get(el, ([], [], {}))
            i = bisect.bisect_left(ns, n)
            delay = shown[i] - rx_ms if i < len(ns) else None
            rows.append({"element": el, "n": n, "rx_ms": rx_ms, "shown_ms": shown[i] if i < len(ns) else None,
                         "delay_ms": delay, "superseded": i < len(ns) and ns[i] != n})
    return rows


def pct(a, b):
    return 100.0 * a / b if b else 0.0


def summarize_delays(delays):
    d = sorted(delays)
    if not d:
        return None
    q = lambda p: d[min(len(d) - 1, int(round(p / 100 * (len(d) - 1))))]
    return {"min": d[0], "mean": statistics.mean(d), "median": statistics.median(d), "p90": q(90),
            "p95": q(95), "p99": q(99), "max": d[-1]}


def judge_indicators(rx, display):
    """Compare the badge / banner that was on screen with the correct answer for every displayed sample."""
    rows = []
    for mtype, n, rx_ms, d in rx:
        for el in ELEMENTS[mtype]:
            rec = display.get(el, ([], [], {}))[2].get(n)
            if rec is None:
                continue               # replaced by a newer reading before the page drew it
            if el == "survivor":
                want = expected_level(d)
                ok = rec["level"] == want and rec["fire"] == d["fire"]
                rows.append({"element": el, "n": n, "expected": f"{want}{' +fire' if d['fire'] else ''}",
                             "shown": f"{rec['level']}{' +fire' if rec['fire'] else ''}", "ok": ok,
                             "delay_ms": rec["shown_ms"] - rx_ms})
            else:
                want = expected_range(mtype, d)
                rows.append({"element": el, "n": n, "expected": want, "shown": rec["range"],
                             "ok": rec["range"] == want and (want == "none" or rec["badge"] in ("IN RANGE", "OUT OF RANGE")),
                             "delay_ms": rec["shown_ms"] - rx_ms})
    return rows


# ---- the three test phases ----------------------------------------------------------------

def run_timing(rig, seconds):
    print(f"Test 1 of 3: timing. Normal sensor traffic for {seconds:g} s ...")
    rig.phase = "timing"
    i0 = len(rig.rx)
    rig.scene.auto = True
    t0 = time.time()
    while time.time() - t0 < seconds:
        left = seconds - (time.time() - t0)
        print(f"\r  {left:5.0f} s left", end="", flush=True)
        time.sleep(min(1.0, left))
    print("\r  done            ")
    return i0, len(rig.rx)


def run_indicators(rig, browser, outdir):
    print(f"Test 2 of 3: indicators and survivor alert. {len(STEPS)} scripted values, {DWELL_S:g} s each ...")
    rig.scene.auto = False
    shots = {"possible": "alert_possible.png", "likely": "alert_likely.png", "fire": "fire_warning.png"}
    rig.phase = "indicators"
    i0 = len(rig.rx)
    for k, (sensor, rel, values) in enumerate(STEPS):
        rig.scene.set(**{**QUIET, **values})
        rig.steps.append({"step": k + 1, "sensor": sensor, "relation": rel, "set_ms": round(now_ms(), 3),
                          "values": json.dumps(values, sort_keys=True)})
        if sensor == "survivor" and rel in shots:
            pause(DWELL_S * 0.6)
            browser.screenshot(os.path.join(outdir, shots[rel]))
            pause(DWELL_S * 0.4)
        else:
            pause(DWELL_S)
        print(f"\r  step {k + 1}/{len(STEPS)}", end="", flush=True)
    print("\r  done            ")
    return i0, len(rig.rx)


def run_layout(rig, browser, outdir, sizes):
    """Put the longest possible text on screen and check the layout at each window size
    (size None = leave the window as it is)."""
    print("Test 3 of 3: everything visible on one screen (worst-case text) ...")
    rig.phase = "layout"
    rig.scene.auto = False
    rig.scene.set(**{**QUIET, **WORST_CASE})
    pause(1.5)
    layouts = []
    for size in sizes:
        if size and browser.page:
            browser.resize(*size)
            pause(0.8)
        lay = fresh_layout(rig)
        layouts.append(lay)
        if size and browser.page:
            browser.screenshot(os.path.join(outdir, f"screen_{size[0]}x{size[1]}.png"))
    return layouts


def judge_layout(lay):
    if not lay:
        return False, "the page sent no layout report"
    problems = []
    if lay["scrollH"] > lay["innerH"] + 1 or lay["bodyScrollH"] > lay["innerH"] + 1:
        problems.append(f"page is {max(lay['scrollH'], lay['bodyScrollH'])} px tall in a {lay['innerH']} px window (scrolling needed)")
    if lay["scrollW"] > lay["innerW"] + 1:
        problems.append(f"page is {lay['scrollW']} px wide in a {lay['innerW']} px window (sideways scrolling needed)")
    outside = [t["id"] for t in lay["tiles"] if not t["inside"]]
    if outside:
        problems.append("not fully on screen: " + ", ".join(outside))
    cut = lay.get("cutoff") or []
    if cut:
        problems.append("text cut off in: " + ", ".join(cut))
    return not problems, "; ".join(problems)


# ---- report -----------------------------------------------------------------------------

def write_csv(path, rows, fields):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def build_report(rig, timing_span, ind_span, layouts, sizes, browser, outdir, seconds, meta=None):
    meta = meta or {"started": "", "headless": False}
    lines = []
    out = lines.append
    records = list(rig.ctl.display_records)
    display = per_element_display(records)
    results = {}

    hidden = rig.ctl.page_hidden_seen or any(not r.get("visible", True) for r in records)
    valid = not hidden

    out("=" * 72)
    out("Base station display test")
    out("=" * 72)
    if hidden:
        out("WARNING: the dashboard tab was hidden or in the background at some point.")
        out("Browsers slow hidden tabs down, so these results are not valid. Run it again and")
        out("keep the dashboard window visible and in front.")
        out("")

    # --- rubric 3 ---
    rx_t = rig.rx[timing_span[0]:timing_span[1]]
    rows = timing_rows(rx_t, display)
    delays = [r["delay_ms"] for r in rows if r["delay_ms"] is not None]
    on_time = sum(1 for r in rows if r["delay_ms"] is not None and r["delay_ms"] <= DEADLINE_MS)
    t_pct = pct(on_time, len(rows))
    stats = summarize_delays(delays)
    t_ok = bool(rows) and t_pct >= TIMING_GOAL_PCT and valid
    results["timing"] = t_ok
    out(f"RUBRIC 3  Updates on screen within {DEADLINE_MS:g} ms of the laptop receiving them ({seconds:g} s of traffic)")
    out(f"  Updates received (counted once per screen element): {len(rows)}")
    out(f"  Drawn at all:                {len(delays)}   never drawn: {len(rows) - len(delays)}")
    out(f"  Within {DEADLINE_MS:g} ms:               {on_time}  ({t_pct:.1f} %)   goal {TIMING_GOAL_PCT:g} %   {'PASS' if t_ok else 'FAIL'}")
    if stats:
        out(f"  Delay (ms): min {stats['min']:.0f}   mean {stats['mean']:.0f}   median {stats['median']:.0f}   "
            f"90th {stats['p90']:.0f}   95th {stats['p95']:.0f}   99th {stats['p99']:.0f}   max {stats['max']:.0f}")
    for el in ("survivor", "radar", "thermal", "sound", "smoke", "gps"):
        d_el = [r["delay_ms"] for r in rows if r["element"] == el and r["delay_ms"] is not None]
        n_el = sum(1 for r in rows if r["element"] == el)
        if n_el:
            ok_el = sum(1 for x in d_el if x <= DEADLINE_MS)
            s = summarize_delays(d_el)
            out(f"    {el:9s} {n_el:5d} updates  {pct(ok_el, n_el):5.1f} % on time" +
                (f"   mean {s['mean']:.0f}  max {s['max']:.0f} ms" if s else "   (none drawn)"))
    skipped = sum(1 for r in rows if r["superseded"])
    if skipped:
        out(f"  {skipped} updates were replaced by a newer reading before the page drew them; "
            f"they count as on time if the newer reading was.")
    out("  Delay includes the page's 100 ms refresh, and the time to draw. It starts when the")
    out("  laptop's network code receives the data.")
    out("")

    # --- rubric 4a/4b ---
    rx_i = rig.rx[ind_span[0]:ind_span[1]]
    judged = judge_indicators(rx_i, display)
    rng = [r for r in judged if r["element"] != "survivor"]
    srv = [r for r in judged if r["element"] == "survivor"]
    r_ok_n = sum(1 for r in rng if r["ok"])
    r_pct = pct(r_ok_n, len(rng))
    per = {}
    for el in ("thermal", "radar", "sound", "smoke", "gps"):
        sub = [r for r in rng if r["element"] == el]
        per[el] = (sum(1 for r in sub if r["ok"]), len(sub))
    # the rubric says EACH sensor's indicator must be right 95% of the time, so a sensor that is
    # always wrong must not be hidden by the others
    r_ok = valid and all(n > 0 and pct(c, n) >= INDICATOR_GOAL_PCT for c, n in per.values())
    results["indicators"] = r_ok
    out("RUBRIC 4  Range indicators (values just inside, just outside and far outside each limit)")
    out(f"  Goal: every sensor's indicator correct at least {INDICATOR_GOAL_PCT:g} % of the time   {'PASS' if r_ok else 'FAIL'}")
    out(f"  All readings together: {r_ok_n}/{len(rng)} correct ({r_pct:.1f} %)")
    for el, (c, n) in per.items():
        status = "no readings drawn" if n == 0 else f"{pct(c, n):5.1f} %  {'ok' if pct(c, n) >= INDICATOR_GOAL_PCT else 'BELOW GOAL'}"
        out(f"    {el:9s} {c}/{n} correct   {status}")
    bad = [r for r in rng if not r["ok"]]
    for r in bad[:8]:
        out(f"    WRONG {r['element']} #{r['n']}: expected {r['expected']}, screen showed {r['shown'] or 'nothing'}")
    out("")
    s_ok_n = sum(1 for r in srv if r["ok"])
    s_pct = pct(s_ok_n, len(srv))
    s_ok = bool(srv) and s_pct >= ALERT_GOAL_PCT and valid
    results["alert"] = s_ok
    out("RUBRIC 4  Survivor alert and fire warning on the banner")
    out(f"  Banner states judged: {len(srv)}   correct: {s_ok_n}  ({s_pct:.1f} %)   goal {ALERT_GOAL_PCT:g} %   {'PASS' if s_ok else 'FAIL'}")
    alert_delays = [r["delay_ms"] for r in srv if r["expected"] != "none"]
    if alert_delays:
        out(f"  Alert on screen {min(alert_delays):.0f} to {max(alert_delays):.0f} ms after receipt "
            f"({len(alert_delays)} alert readings)")
    for r in [r for r in srv if not r["ok"]][:6]:
        out(f"    WRONG banner #{r['n']}: expected {r['expected']}, screen showed {r['shown'] or 'nothing'}")
    out("")

    # --- rubric 4c ---
    out("RUBRIC 4  Every sensor visible on the first screen (no scrolling, no clicks, nothing cut off)")
    all_layout_ok = bool(layouts)
    for (w, h), lay in zip(sizes, layouts):
        ok, why = judge_layout(lay)
        all_layout_ok &= ok
        size = f"{lay['innerW']}x{lay['innerH']}" if lay else f"{w}x{h}"
        out(f"  Window {size}: {'PASS' if ok else 'FAIL'}" + (f"  ({why})" if why else ""))
    results["layout"] = all_layout_ok
    out("  Worst-case text (fire warning, longest hint, extreme values) was on screen for this check.")
    out("  All sensor tiles are on the main screen, so 0 clicks are needed to see any of them.")
    out("")

    overall = all(results.values())
    out("OVERALL: " + ("PASS" if overall else "FAIL") + "   " +
        "  ".join(f"{k}={'pass' if v else 'FAIL'}" for k, v in results.items()))
    out("")
    out(f"Everything from this run is saved in: {os.path.abspath(outdir)}")
    out("  summary.txt, results.json, messages_received.csv (all data sent to the base station), steps.csv,")
    out("  screen_records.csv, timing.csv, indicators.csv" + (", screenshots (.png)" if browser.page else ""))
    out("  One line for this run was added to history.csv in the parent folder.")
    if not browser.page:
        out("Take screenshots of the dashboard yourself for the report (the test does not capture them in a normal browser).")

    write_csv(os.path.join(outdir, "timing.csv"), rows, ["element", "n", "rx_ms", "shown_ms", "delay_ms", "superseded"])
    write_csv(os.path.join(outdir, "indicators.csv"), judged, ["element", "n", "expected", "shown", "ok", "delay_ms"])
    write_csv(os.path.join(outdir, "messages_received.csv"), rig.log,
              ["phase", "time", "rx_ms", "type", "seq", "n", "payload_bytes", "wire_hex", "decoded"])
    write_csv(os.path.join(outdir, "steps.csv"), rig.steps, ["step", "sensor", "relation", "set_ms", "values"])
    write_csv(os.path.join(outdir, "screen_records.csv"), records,
              ["id", "n", "rx_ms", "shown_ms", "visible", "range", "badge", "level", "fire", "stale", "text"])
    counts = {}
    for m in rig.log:
        counts.setdefault(m["phase"], {}).setdefault(m["type"], 0)
        counts[m["phase"]][m["type"]] += 1
    summary = {
        "overall": "PASS" if overall else "FAIL", "results": {k: ("PASS" if v else "FAIL") for k, v in results.items()},
        "valid_run": valid,
        "timing": {"updates": len(rows), "drawn": len(delays), "within_deadline": on_time, "percent": round(t_pct, 2),
                   "deadline_ms": DEADLINE_MS, "goal_percent": TIMING_GOAL_PCT, "delay_ms": stats},
        "indicators": {el: {"correct": c, "judged": n} for el, (c, n) in per.items()},
        "indicator_goal_percent": INDICATOR_GOAL_PCT,
        "alert": {"correct": s_ok_n, "judged": len(srv), "goal_percent": ALERT_GOAL_PCT},
        "layout": [{"window": [l["innerW"], l["innerH"]] if l else None, "ok": judge_layout(l)[0],
                    "problems": judge_layout(l)[1]} for l in layouts],
        "messages_received_by_phase": counts,
        "limits": R.describe(),
        "run": {"started": meta["started"], "duration_s": seconds, "headless": meta["headless"],
                "python": platform.python_version(), "platform": platform.platform(),
                "folder": os.path.abspath(outdir)},
    }
    with open(os.path.join(outdir, "results.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, default=str)
    hist = os.path.join(os.path.dirname(os.path.abspath(outdir)), "history.csv")
    row = {"started": meta["started"], "folder": os.path.basename(outdir), "overall": summary["overall"],
           "timing_pct_within_250ms": round(t_pct, 1), "timing_mean_ms": round(stats["mean"]) if stats else "",
           "timing_max_ms": round(stats["max"]) if stats else "",
           "indicators": results["indicators"], "alert": results["alert"], "layout": results["layout"],
           "valid_run": valid, "messages_received": len(rig.log)}
    new = not os.path.exists(hist)
    with open(hist, "a", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(row))
        if new:
            w.writeheader()
        w.writerow(row)
    text = "\n".join(lines)
    with open(os.path.join(outdir, "summary.txt"), "w", encoding="utf-8") as f:
        f.write(text + "\n")
    return text, overall


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duration", type=float, default=100.0, help="seconds of normal traffic for the timing test (default 100)")
    ap.add_argument("--headless", action="store_true", help="drive an invisible Chrome with Playwright instead of your browser")
    ap.add_argument("--out", default="display_test_results",
                    help="folder that holds all runs; each run gets its own time-stamped sub-folder")
    ap.add_argument("--name", default="", help="optional label added to the run folder name, e.g. before_fix")
    ap.add_argument("--size", default="1366x768", help="window size for --headless, WIDTHxHEIGHT")
    args = ap.parse_args(argv)
    try:
        w, h = (int(x) for x in args.size.lower().split("x"))
    except ValueError:
        ap.error("--size must look like 1366x768")
    started = datetime.datetime.now()
    stamp = started.strftime("run_%Y%m%d_%H%M%S") + (f"_{args.name}" if args.name else "")
    args.out = os.path.join(args.out, stamp)
    os.makedirs(args.out, exist_ok=True)
    meta = {"started": started.isoformat(timespec="seconds"), "headless": args.headless}

    rig = Rig()
    browser = Browser(args.headless, (w, h))
    rig.start()
    try:
        print(f"Dashboard test page: {rig.url}")
        browser.open(rig.url)
        if not args.headless:
            print("A browser window should open. Keep it visible and in front until the test says it is done.")
        if not wait_for_page(rig):
            print("The dashboard page never reported in. Is the browser open at the address above, and is that tab visible?")
            return 2
        pause(1.5)
        timing_span = run_timing(rig, args.duration)
        ind_span = run_indicators(rig, browser, args.out)
        sizes = [(1280, 720), (1366, 768), (1920, 1080)] if args.headless else [None]
        layouts = run_layout(rig, browser, args.out, sizes)
        sizes = [(l["innerW"], l["innerH"]) if l else (0, 0) for l in layouts]
        pause(1.0)   # let the last reports arrive
        text, ok = build_report(rig, timing_span, ind_span, layouts, sizes, browser, args.out, args.duration, meta)
        print("\n" + text)
        return 0 if ok else 1
    finally:
        browser.close()
        rig.stop()


if __name__ == "__main__":
    sys.exit(main())
