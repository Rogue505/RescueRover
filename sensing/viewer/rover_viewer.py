#!/usr/bin/env python3
"""
RescueRover live sensor viewer - graphical window for the Pico 2 sensing subsystem.

Shows, live:
  * the MLX90640 thermal image in colour (32 x 24, smoothed), with the warm-body
    outline, the hottest pixel and the survivor bearing line; hover for degrees C
  * 60 s graphs of sound (level, background, alert line), smoke (mg/m3 with the
    LOW / MEDIUM / alarm lines), temperatures (max, mean, sensor Ta) and the
    radar / fusion state over time
  * a banner with the survivor alert, and a panel with every raw value per sensor

Works on BOTH ends of the project, no firmware change needed:
  * Pico in TEST_MODE on your PC's USB:   python rover_viewer.py
        (finds the Pico by itself; it sends DASH OFF, MAP OFF, JSON ON, FRAMES ON)
  * On the Pi 4 over the UART link:        python3 rover_viewer.py --port /dev/serial0 --baud 460800

Extras:
  --log run1          also save everything to run1.jsonl (replayable) and run1.csv (Excel)
  --replay run1.jsonl play a saved run back without the rover
  --flip-h            mirror the image (use if you set THERM_FLIP_H 1 in the firmware)

Keys in the window:
  a  auto / fixed (15-45 C) colour scale     i  smooth / blocky pixels
  s  save a PNG snapshot + the current frame as CSV temperatures
  p  pause / resume

Needs:  pip install pyserial matplotlib numpy
Close the VS Code Serial Monitor first - only one program can open the port.
"""
import argparse
import collections
import csv
import json
import queue
import sys
import threading
import time

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.gridspec import GridSpec

# Same numbers as the firmware defines (src/rescuerover.c) ------------------------
W, H = 32, 24
HFOV_DEG = 55.0
BODY_MIN_C, BODY_MAX_C, BODY_ABOVE_MEAN = 28.0, 40.0, 1.5
HOTSPOT_C = 60.0
SMOKE_LOW, SMOKE_MED, SMOKE_ALARM = 0.05, 0.10, 0.15
MIC_ALERT_ABOVE, MIC_ALERT_MIN = 10.0, 45.0

PICO_USB_VID = 0x2E8A
HISTORY_S = 60.0
SETUP_CMDS = (b"DASH OFF\n", b"MAP OFF\n", b"JSON ON\n", b"FRAMES ON\n")
FUSION_STATES = ["NONE", "WARM_OBJECT", "RADAR_ONLY", "THERMAL_ONLY", "CONFIRMED"]
CSV_FIELDS = [
    "t_s", "seq", "survivor", "score", "fire_warning",
    "fusion_state", "confidence", "bearing", "thermal_seen", "radar_seen",
    "ta", "t_min", "t_max", "t_mean", "blob_px",
    "radar_ok", "radar_present",
    "mic_ok", "spl_db", "peak_db", "ambient_db", "sound_ind", "sound_alert",
    "smoke_ok", "smoke_warmup", "vo_v", "clean_air_v", "smoke_mg_m3", "smoke_ind", "smoke_alarm",
]


# ==============================================================================
# Packet sources (run in a background thread, push into a queue)
# ==============================================================================
class Logger:
    def __init__(self, base):
        self.jsonl = open(base + ".jsonl", "w", encoding="utf-8")
        self.csvf = open(base + ".csv", "w", newline="", encoding="utf-8")
        self.csv = csv.writer(self.csvf)
        self.csv.writerow(CSV_FIELDS)

    def write(self, pkt):
        pkt = dict(pkt, _rx=round(time.time(), 3))
        self.jsonl.write(json.dumps(pkt, separators=(",", ":")) + "\n")
        if pkt.get("type") == "status":
            fu, th, ra = pkt["fusion"], pkt["thermal"], pkt["radar"]
            mi, sm = pkt["mic"], pkt["smoke"]
            self.csv.writerow([
                pkt["t_ms"] / 1000, pkt["seq"], pkt["survivor"], pkt["score"], pkt["fire_warning"],
                fu["state"], fu["confidence"], fu["bearing"] if fu["has_bearing"] else "",
                fu["thermal_seen"], fu["radar_seen"],
                th["ta"], th["min"], th["max"], th["mean"], th["blob"],
                ra["ok"], ra["present"],
                mi["ok"], mi["spl"], mi["peak"], mi["ambient"], mi.get("ind", ""), mi["sound"],
                sm["ok"], sm["warmup"], sm["vo"], sm["voc"], sm["mg_m3"], sm.get("ind", ""), sm["alarm"],
            ])

    def flush(self):
        self.jsonl.flush()
        self.csvf.flush()


def handle_line(raw, q, log):
    line = raw.decode("utf-8", "replace").strip()
    if not line:
        return
    if line.startswith("{"):
        try:
            pkt = json.loads(line)
        except ValueError:
            return                       # partial line (start-up / reconnect)
        q.put(("pkt", pkt))
        if log:
            log.write(pkt)
    else:
        q.put(("note", line))            # firmware messages, e.g. "# thermal: NOT FOUND"


def serial_reader(port, baud, q, log, stop):
    try:
        import serial
        from serial.tools import list_ports
    except ImportError:
        q.put(("note", "pyserial is missing - run:  pip install pyserial"))
        return

    def find_pico():
        for p in list_ports.comports():
            if p.vid == PICO_USB_VID:
                return p.device
        return None

    while not stop.is_set():
        dev = port or find_pico()
        if not dev:
            q.put(("link", "looking for the Pico on USB... (plug it in, or use --port)"))
            time.sleep(1.0)
            continue
        try:
            with serial.Serial(dev, baud, timeout=1.0) as ser:
                ser.reset_input_buffer()

                def setup():
                    for c in SETUP_CMDS:
                        ser.write(c)
                        time.sleep(0.03)

                setup()
                q.put(("link", f"connected to {dev}"))
                quiet = 0
                while not stop.is_set():
                    raw = ser.readline()
                    if not raw:
                        quiet += 1
                        q.put(("link", f"{dev}: no data for {quiet} s - check wiring / baud"))
                        setup()                       # Pico may have rebooted
                        continue
                    quiet = 0
                    if raw.startswith(b'{"type":"boot"'):
                        setup()                       # rebooted on the UART link
                    handle_line(raw, q, log)
                    if log and q.qsize() < 2:
                        log.flush()
        except (serial.SerialException, OSError) as e:
            q.put(("link", f"{dev}: {e} - retrying"))
            time.sleep(2.0)


def replay_reader(path, q, stop, speed):
    with open(path, "rb") as f:
        lines = f.readlines()
    q.put(("link", f"replaying {path} ({len(lines)} packets)"))
    last_rx = None
    for raw in lines:
        if stop.is_set():
            return
        try:
            rx = json.loads(raw).get("_rx")
        except ValueError:
            rx = None
        if rx is not None and last_rx is not None:
            time.sleep(min(max(rx - last_rx, 0), 2.0) / speed)
        elif rx is None:
            time.sleep(0.1 / speed)
        last_rx = rx
        handle_line(raw, q, None)
    q.put(("link", f"replay finished: {path}"))


# ==============================================================================
# Viewer window
# ==============================================================================
class Viewer:
    def __init__(self, q, flip_h=False, source_name=""):
        self.q = q
        self.flip_h = flip_h
        self.source_name = source_name
        self.paused = False
        self.auto_scale = True
        self.smooth = True
        self.status = None
        self.frame = None
        self.frame_n = 0
        self.link_msg = "starting..."
        self.notes = collections.deque(maxlen=3)
        self.status_rx = collections.deque(maxlen=40)
        self.frame_rx = collections.deque(maxlen=20)
        self.last_rx = 0.0
        self.hist = collections.deque()
        self._contour = None
        self._build()

    # ---- layout --------------------------------------------------------------
    def _build(self):
        plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.titleweight": "bold"})
        self.fig = plt.figure(figsize=(15, 8.6))
        try:
            self.fig.canvas.manager.set_window_title("RescueRover sensor viewer")
        except Exception:
            pass
        gs = GridSpec(4, 2, figure=self.fig, width_ratios=[1.25, 1],
                      height_ratios=[1, 1, 1, 1.05], left=0.05, right=0.97,
                      top=0.88, bottom=0.06, hspace=0.55, wspace=0.18)

        self.banner = self.fig.text(0.5, 0.945, "waiting for data...", ha="center", va="center",
                                    fontsize=15, fontweight="bold", color="white",
                                    bbox=dict(boxstyle="round,pad=0.5", fc="#555555", ec="none"))
        self.hint = self.fig.text(0.5, 0.900, "", ha="center", va="center", fontsize=10)

        # thermal image
        self.ax_img = self.fig.add_subplot(gs[0:3, 0])
        self.im = self.ax_img.imshow(np.full((H, W), 20.0), cmap="inferno", vmin=15, vmax=45,
                                     interpolation="bicubic", origin="upper",
                                     extent=(-0.5, W - 0.5, H - 0.5, -0.5))
        self.cbar = self.fig.colorbar(self.im, ax=self.ax_img, fraction=0.035, pad=0.02)
        self.cbar.set_label("°C")
        self.max_mark, = self.ax_img.plot([], [], "c+", ms=16, mew=2.5)
        self.max_text = self.ax_img.text(0, 0, "", color="cyan", fontsize=9, fontweight="bold")
        self.bear_line = self.ax_img.axvline(W / 2, color="lime", lw=2, ls="--", visible=False)
        self.bear_text = self.ax_img.text(0, H - 1.2, "", color="black", fontsize=10,
                                          fontweight="bold", ha="center",
                                          bbox=dict(boxstyle="round,pad=0.2", fc="lime", ec="none"))
        ticks = np.linspace(-0.5, W - 0.5, 5)
        self.ax_img.set_xticks(ticks)
        self.ax_img.set_xticklabels([f"{d:+.0f}°" for d in np.linspace(-HFOV_DEG / 2, HFOV_DEG / 2, 5)])
        self.ax_img.set_yticks([])
        self.ax_img.set_title("Thermal camera (cyan + hottest pixel, green outline = warm body)")
        self.ax_img.format_coord = self._img_coord

        # raw values panel
        self.ax_info = self.fig.add_subplot(gs[3, 0])
        self.ax_info.axis("off")
        self.info = self.ax_info.text(0.0, 1.0, "", va="top", ha="left", family="monospace",
                                      fontsize=8.6, transform=self.ax_info.transAxes)

        # graphs
        self.ax_snd = self.fig.add_subplot(gs[0, 1])
        self.ax_smk = self.fig.add_subplot(gs[1, 1], sharex=self.ax_snd)
        self.ax_tmp = self.fig.add_subplot(gs[2, 1], sharex=self.ax_snd)
        self.ax_det = self.fig.add_subplot(gs[3, 1], sharex=self.ax_snd)

        a = self.ax_snd
        a.set_title("Sound (voice band)")
        a.set_ylabel("dB SPL")
        self.l_spl, = a.plot([], [], color="tab:blue", lw=1.4, label="level")
        self.l_peak, = a.plot([], [], color="tab:blue", lw=0.6, alpha=0.5, label="peak")
        self.l_amb, = a.plot([], [], color="grey", lw=1.2, label="background")
        self.l_alert, = a.plot([], [], color="tab:red", lw=1, ls="--", label="alert line")
        a.set_ylim(30, 100)
        a.legend(loc="upper left", fontsize=7, ncol=4)

        a = self.ax_smk
        a.set_title("Smoke")
        a.set_ylabel("mg/m³")
        self.l_smk, = a.plot([], [], color="tab:brown", lw=1.5)
        for y, c, lab in ((SMOKE_LOW, "gold", "LOW"), (SMOKE_MED, "orange", "MED"),
                          (SMOKE_ALARM, "red", "ALARM")):
            a.axhline(y, color=c, lw=1, ls="--")
            a.text(1.005, y, lab, color=c, fontsize=7, va="center", transform=a.get_yaxis_transform())
        a.set_ylim(0, 0.25)

        a = self.ax_tmp
        a.set_title("Thermal scene")
        a.set_ylabel("°C")
        a.axhspan(BODY_MIN_C, BODY_MAX_C, color="green", alpha=0.08)
        a.text(0.995, BODY_MIN_C + 0.4, "body range 28-40 °C", color="green", fontsize=7,
               va="bottom", ha="right",
               transform=a.get_yaxis_transform())
        self.l_tmax, = a.plot([], [], color="tab:red", lw=1.4, label="max")
        self.l_tmean, = a.plot([], [], color="tab:orange", lw=1.2, label="mean")
        self.l_ta, = a.plot([], [], color="grey", lw=1, ls=":", label="sensor Ta")
        a.legend(loc="upper left", fontsize=7, ncol=3)

        a = self.ax_det
        a.set_title("Detection (shaded = radar senses breathing/movement)")
        a.set_yticks(range(len(FUSION_STATES)))
        a.set_yticklabels(FUSION_STATES, fontsize=7)
        a.set_ylim(-0.5, len(FUSION_STATES) - 0.5)
        a.set_xlabel("seconds since Pico start")
        self.l_state, = a.step([], [], where="post", color="tab:purple", lw=2)
        self._radar_fill = None
        self._sound_fill = None

        for ax in (self.ax_snd, self.ax_smk, self.ax_tmp, self.ax_det):
            ax.grid(alpha=0.3)

        self.fig.text(0.05, 0.012, "keys: a = colour scale   i = smoothing   s = snapshot   p = pause",
                      ha="left", fontsize=8, color="grey")
        self.fig.canvas.mpl_connect("key_press_event", self._on_key)

    def _img_coord(self, x, y):
        c, r = int(round(x)), int(round(y))
        if self.frame is not None and 0 <= c < W and 0 <= r < H:
            t = self._shown_frame()[r, c]
            return f"row {r}  col {c}  {t:.1f} °C"
        return ""

    def _shown_frame(self):
        return np.fliplr(self.frame) if self.flip_h else self.frame

    # ---- input ---------------------------------------------------------------
    def _on_key(self, ev):
        if ev.key == "a":
            self.auto_scale = not self.auto_scale
        elif ev.key == "i":
            self.smooth = not self.smooth
            self.im.set_interpolation("bicubic" if self.smooth else "nearest")
        elif ev.key == "p":
            self.paused = not self.paused
        elif ev.key == "s":
            self.snapshot()
        self.update(None)
        self.fig.canvas.draw_idle()

    def snapshot(self):
        stamp = time.strftime("%Y%m%d_%H%M%S")
        self.fig.savefig(f"rover_{stamp}.png", dpi=110)
        msg = f"saved rover_{stamp}.png"
        if self.frame is not None:
            np.savetxt(f"rover_{stamp}_frame.csv", self._shown_frame(), fmt="%.1f", delimiter=",")
            msg += f" + rover_{stamp}_frame.csv"
        self.notes.append(msg)

    def drain(self):
        now = time.time()
        while True:
            try:
                kind, val = self.q.get_nowait()
            except queue.Empty:
                break
            if kind == "link":
                self.link_msg = val
                continue
            if kind == "note":
                self.notes.append(val)
                continue
            self.last_rx = now
            t = val.get("type")
            if t == "status":
                self.status_rx.append(now)
                self._add_status(val)
            elif t == "frame":
                self.frame_rx.append(now)
                d = np.asarray(val["data"], dtype=float) / val.get("scale", 10)
                if d.size == W * H:
                    self.frame = d.reshape(H, W)
                    self.frame_n = val.get("n", 0)

    def _add_status(self, p):
        t = p["t_ms"] / 1000.0
        if self.hist and t < self.hist[-1][0]:
            self.hist.clear()                         # Pico restarted
            self.notes.append("Pico restarted - graphs cleared")
        self.status = p
        th, mi, sm, fu = p["thermal"], p["mic"], p["smoke"], p["fusion"]
        alert_line = max(mi["ambient"] + MIC_ALERT_ABOVE, MIC_ALERT_MIN)
        self.hist.append((
            t,
            mi["spl"] if mi["ok"] else np.nan, mi["peak"] if mi["ok"] else np.nan,
            mi["ambient"] if mi["ok"] else np.nan, alert_line,
            sm["mg_m3"] if sm["ok"] else np.nan,
            th["max"] if th["ok"] else np.nan, th["mean"] if th["ok"] else np.nan,
            th["ta"] if th["ok"] else np.nan,
            FUSION_STATES.index(fu["state"]) if fu["state"] in FUSION_STATES else 0,
            1 if fu["radar_seen"] else 0,
            1 if (mi["ok"] and mi["sound"]) else 0,
        ))
        while self.hist and t - self.hist[0][0] > HISTORY_S:
            self.hist.popleft()

    # ---- drawing -------------------------------------------------------------
    @staticmethod
    def _rate(dq, now):
        recent = [x for x in dq if now - x < 5.0]
        return len(recent) / 5.0

    def update(self, _frame):
        if not self.paused:
            self.drain()
        self._draw_image()
        self._draw_graphs()
        self._draw_text()
        return []

    def _draw_image(self):
        if self.frame is None:
            return
        f = self._shown_frame()
        self.im.set_data(f)
        if self.auto_scale:
            lo, hi = float(f.min()), float(f.max())
            if hi - lo < 4:
                mid = (hi + lo) / 2
                lo, hi = mid - 2, mid + 2
            self.im.set_clim(lo, hi)
        else:
            self.im.set_clim(15, 45)

        # warm-body outline: same rule as the firmware
        mean = f.mean()
        mask = (f >= BODY_MIN_C) & (f <= BODY_MAX_C) & (f >= mean + BODY_ABOVE_MEAN)
        if self._contour is not None:
            try:
                self._contour.remove()
            except Exception:
                for c in getattr(self._contour, "collections", []):
                    c.remove()
            self._contour = None
        if mask.any():
            self._contour = self.ax_img.contour(mask.astype(float), levels=[0.5],
                                                colors="lime", linewidths=1.8)

        r, c = np.unravel_index(np.argmax(f), f.shape)
        self.max_mark.set_data([c], [r])
        self.max_text.set_position((min(c + 0.8, W - 6), max(r - 0.8, 0.5)))
        self.max_text.set_text(f"{f[r, c]:.1f}°C")
        self.ax_img.set_title(f"Thermal camera  -  frame {self.frame_n}   "
                              f"({'auto' if self.auto_scale else 'fixed 15-45 °C'} scale)")

        fu = self.status["fusion"] if self.status else None
        if fu and fu["has_bearing"]:
            x = (W - 1) / 2 + fu["bearing"] / (HFOV_DEG / W)
            self.bear_line.set_xdata([x, x])
            self.bear_line.set_visible(True)
            self.bear_text.set_position((x, H - 1.2))
            self.bear_text.set_text(f"{fu['bearing']:+.1f}°")
        else:
            self.bear_line.set_visible(False)
            self.bear_text.set_text("")

    def _draw_graphs(self):
        if not self.hist:
            return
        a = np.array(self.hist, dtype=float)
        t = a[:, 0]
        self.l_spl.set_data(t, a[:, 1])
        self.l_peak.set_data(t, a[:, 2])
        self.l_amb.set_data(t, a[:, 3])
        self.l_alert.set_data(t, a[:, 4])
        self.l_smk.set_data(t, a[:, 5])
        self.l_tmax.set_data(t, a[:, 6])
        self.l_tmean.set_data(t, a[:, 7])
        self.l_ta.set_data(t, a[:, 8])
        self.l_state.set_data(t, a[:, 9])

        t1 = t[-1]
        self.ax_snd.set_xlim(max(t1 - HISTORY_S, t[0]), max(t1, t[0] + 5))

        smk = a[:, 5]
        top = np.nanmax(smk) if np.isfinite(smk).any() else 0
        self.ax_smk.set_ylim(0, max(0.25, top * 1.2))

        temps = a[:, 6:9]
        if np.isfinite(temps).any():
            lo, hi = np.nanmin(temps), np.nanmax(temps)
            self.ax_tmp.set_ylim(min(lo - 2, 18), max(hi + 3, 42))

        for attr, ax, col, color in (("_radar_fill", self.ax_det, 10, "tab:green"),
                                     ("_sound_fill", self.ax_snd, 11, "tab:red")):
            old = getattr(self, attr)
            if old is not None:
                old.remove()
            setattr(self, attr, ax.fill_between(t, 0, 1, where=a[:, col] > 0, step="post",
                                                color=color, alpha=0.15,
                                                transform=ax.get_xaxis_transform()))

    def _draw_text(self):
        now = time.time()
        p = self.status
        if p is None:
            self.banner.set_text("waiting for data...")
            self.hint.set_text(self.link_msg)
            self.info.set_text(self._info_lines(now))
            return

        fu = p["fusion"]
        surv = p["survivor"]
        where = f"bearing {fu['bearing']:+.1f}°" if fu["has_bearing"] else "no direction"
        text = f"SURVIVOR: {surv}  (score {p['score']})     TARGET: {fu['state']} {fu['confidence']}%  {where}"
        color = {"LIKELY": "#1a8f3a", "POSSIBLE": "#d08000"}.get(surv, "#555555")
        if p["fire_warning"]:
            text = "!! FIRE / SMOKE WARNING - WITHDRAW ROVER !!     " + text
            color = "#c0001a"
        if now - self.last_rx > 3:
            text = "NO DATA  -  " + text
            color = "#333333"
        self.banner.set_text(text)
        self.banner.get_bbox_patch().set_facecolor(color)
        self.hint.set_text(fu["hint"] + ("   [PAUSED]" if self.paused else ""))
        self.info.set_text(self._info_lines(now))

    def _info_lines(self, now):
        L = []
        age = now - self.last_rx if self.last_rx else float("nan")
        L.append(f"LINK     {self.link_msg}")
        L.append(f"         status {self._rate(self.status_rx, now):.1f}/s   frames "
                 f"{self._rate(self.frame_rx, now):.1f}/s   last packet {age:.1f} s ago")
        p = self.status
        if p:
            th, ra, mi, sm, fu = p["thermal"], p["radar"], p["mic"], p["smoke"], p["fusion"]
            ok = lambda v: " OK " if v else "FAIL"
            L.append(f"THERMAL  {ok(th['ok'])}  Ta {th['ta']:.1f}  min {th['min']:.1f}  "
                     f"mean {th['mean']:.1f}  max {th['max']:.1f} @ r{th['max_rc'][0]} c{th['max_rc'][1]}  "
                     f"blob {th['blob']} px (need {fu['min_blob']})" + ("  HOT SPOT" if th["hotspot"] else ""))
            L.append(f"RADAR    {ok(ra['ok'])}  present now {ra['present']}   held as seen {fu['radar_seen']}")
            L.append(f"MIC      {ok(mi['ok'])}  level {mi['spl']:.1f}  peak {mi['peak']:.1f}  "
                     f"background {mi['ambient']:.1f} dB   {mi.get('ind', '')}" + ("  ALERT" if mi["sound"] else ""))
            L.append(f"SMOKE    {ok(sm['ok'])}  Vo {sm['vo']:.3f} V  clean air {sm['voc']:.3f} V  "
                     f"{sm['mg_m3']:.3f} mg/m3  {sm.get('ind', '')}"
                     + ("  WARMING UP" if sm["warmup"] else "") + ("  ALARM" if sm["alarm"] else ""))
            L.append(f"PICO     seq {p['seq']}   up {p['t_ms'] / 1000:.1f} s")
        for n in self.notes:
            L.append(f"NOTE     {n[:110]}")
        return "\n".join(L)

    def run(self):
        self.anim = FuncAnimation(self.fig, self.update, interval=150, cache_frame_data=False)
        plt.show()


def main():
    ap = argparse.ArgumentParser(description="RescueRover live sensor viewer")
    ap.add_argument("--port", help="serial port (default: find the Pico on USB), "
                                   "e.g. COM5, /dev/ttyACM0, /dev/serial0")
    ap.add_argument("--baud", type=int, default=115200, help="460800 for the Pi 4 UART link")
    ap.add_argument("--log", metavar="NAME", help="save to NAME.jsonl + NAME.csv")
    ap.add_argument("--replay", metavar="FILE.jsonl", help="play back a saved run")
    ap.add_argument("--speed", type=float, default=1.0, help="replay speed")
    ap.add_argument("--flip-h", action="store_true", help="mirror image left/right")
    args = ap.parse_args()

    q = queue.Queue()
    stop = threading.Event()
    if args.replay:
        th = threading.Thread(target=replay_reader, args=(args.replay, q, stop, args.speed), daemon=True)
    else:
        log = Logger(args.log) if args.log else None
        th = threading.Thread(target=serial_reader, args=(args.port, args.baud, q, log, stop), daemon=True)
    th.start()
    try:
        Viewer(q, flip_h=args.flip_h).run()
    finally:
        stop.set()


if __name__ == "__main__":
    main()
