# Base station software (comms subsystem)

The rover and the laptop talk over a Heltec Wi-Fi HaLow link (902-928 MHz). HaLow carries ordinary
network traffic, so commands and sensor data travel as small UDP messages (one frame per datagram,
format in `protocol.py`), and video travels as a separate stream over the same link.

## Run the dashboard
    python web_ui.py                                  # demo: simulated rover and simulated video
    python web_ui.py --rover-ip 192.168.1.20 --video-url http://192.168.1.20:8080/video

It opens http://127.0.0.1:8000 in your browser. Nothing to install: it uses only Python's standard
library. (On Mac/Linux use `python3`.) Use `--http-port 8001` if port 8000 is busy.

Controls: hold the on-screen buttons, or use W A S D (drive), arrow keys (arm), Q / E (rotate arm),
Space (E-STOP). Releasing, switching tabs, or closing the page stops motion.

## Test the network path on one computer (no HaLow hardware)
Open two terminals in this folder:

    python fake_rover.py                              # terminal 1: simulated rover on UDP port 9000
    python web_ui.py --rover-ip 127.0.0.1             # terminal 2: dashboard talking to it over real UDP

Windows may ask to allow Python through the firewall; allow it on private networks.

## Setting up the two HaLow units
1. Configure one unit as the access point (AP) and the other as the station (STA) following Heltec's
   user guide for your exact model: https://docs.heltec.org/en/wifi_halow/ht-hd01/index.html
   (written for the HT-HD01 dongle; check that your listing is that model).
2. Laptop on the AP side, rover computer on the STA side (USB-C networking or Ethernet, per the guide).
3. Give both computers addresses in the same subnet and check that `ping <rover ip>` works before
   starting the software. Use the address the AP actually hands out or that you set; 192.168.1.20 above
   is only an example.
4. Ports: the rover listens on UDP 9000, the laptop on UDP 9001 (`--rover-port`, `--local-port` to change).

## Video: how it adapts when the link gets bad
The rover decides how much video to send, because it is the one that can slow the encoder down.
Control traffic always has priority; video is what gets cut. Levels (starting values to tune on the
real link, in `video_policy.py`):

| Level    | Picture       | Frame rate | Rough budget |
|----------|---------------|------------|--------------|
| Full     | 640x480       | 15 fps     | 2000 kbps    |
| Reduced  | 320x240       | 10 fps     | 400 kbps     |
| Snapshot | 320x240       | 1 fps      | 40 kbps      |
| Off      | none          | 0          | 0            |

- The rover measures how long since it last heard the base station and how much it is losing, and the
  base station adds the loss it sees in the other direction to every heartbeat.
- It steps down immediately: Reduced above 0.8 s of silence or 10% loss, Snapshot above 1.5 s or 25%,
  Off above 3 s or 40%.
- It steps back up one level at a time, only after 10 s of the link looking better each time, so the
  picture does not flicker.
- The operator can override with the Auto / Full / Reduced / Snapshot / Off buttons on the video panel
  (or `video full` etc. in the text console). Auto hands control back to the rover. The wanted mode is
  re-sent with every heartbeat, so a lost packet corrects itself.
- Whenever the rover's status is missing or older than 2 s, the dashboard hides the picture and says so,
  so an old frame is never mistaken for live video.

### What the real rover has to do
`fake_rover.py` is the reference. The real rover program needs to (1) speak the same UDP protocol,
(2) use `VideoPolicy` from `video_policy.py` unchanged, and (3) serve the camera as an MJPEG stream
(for example at `http://<rover ip>:8080/video`) whose resolution, frame rate and JPEG quality follow
the current level, and stop the stream at Off. The analog camera needs a capture device and a small
computer on the rover to digitize and compress it.

## Files
- `web_ui.py`       dashboard server (start here); `dashboard.html` is the page it serves
- `viewmodel.py`    decides what each tile, the survivor banner and the pills show; keeps the event log
- `sensor_ranges.py` the in-range / out-of-range limits for every sensor (edit here, confirm with the sensor team)
- `sensor_adapter.py` turns the sensor team's JSON lines (as read by `pi4_receiver.py`) into link messages
- `rover_bridge.py` runs on the Raspberry Pi: reads the Pico, forwards sensor results to the laptop
- `sim_scene.py`    simulated sensor scene used by `fake_rover.py` and the tests
- `display_test.py` the display test for rubric items 3 and 4 (see below)
- `video_policy.py` the step-down / step-up video rules and the level table
- `protocol.py`     frame format (payload max 64 bytes), CRC16, parser, message encode/decode
- `link.py`         UDP transport, loopback transport, reader thread (stamps receive time), loss statistics
- `base_station.py` heartbeat, commands, text console (`--rover-ip`, or no arguments for the demo)
- `fake_rover.py`   simulated rover; run on its own to test over UDP
- `test_base_station.py`, `test_sensor_adapter.py` unit tests (`python -m unittest`)

## Sensor data path
Pico 2 -> (UART JSON lines) -> Raspberry Pi 4 -> `rover_bridge.py` -> HaLow UDP -> laptop.
On the Pi: `python rover_bridge.py --port /dev/ttyACM0 --laptop-ip <laptop ip>` (or `--replay file.jsonl`
to test without the Pico). Copy to the Pi: `rover_bridge.py sensor_adapter.py sensor_ranges.py protocol.py link.py`.
Only sensor results are forwarded; the thermal image is reduced to hottest / mean / coolest temperature and
the hottest pixel's position. Radar is taken from the target state (CONFIRMED or RADAR_ONLY = person sensed).
Rover status, drive commands, GPS and video belong to other subsystems and are not handled by the bridge.

## What the screen shows
- **Survivor banner:** NONE / POSSIBLE (orange) / LIKELY (green) from the sensor team's survivor word, plus
  target state, bearing and hint. FIRE / SMOKE WARNING turns it red. If reports stop, the last result stays
  on screen marked STALE rather than disappearing.
- **Sensor tiles (thermal, radar, microphone, smoke, GPS):** each shows its value and an IN RANGE / OUT OF RANGE
  badge. In range = the normal reading; out of range = notable. Limits are in `sensor_ranges.py`
  (thermal hottest pixel <= 28.0 C, sound level below its alert mark, smoke <= 0.050 mg/m3, GPS fix with 4+
  satellites, radar: no person sensed). Smoke shows WARMING UP, with no verdict, during its warm-up.
- **HaLow pill:** OK / WEAK / LOST from how recently any frame arrived and loss over about 10 s (over 15% = WEAK).
- **Video pill:** the level the rover says it is sending, and whether it is automatic or forced.
- **Staleness:** every reading shows its age and is marked STALE after 2 s (`STALE_S` in `viewmodel.py`).
- **Logs / Settings:** one click each. Settings lists the range limits.

## Display test (rubric items 3 and 4)
`python display_test.py` opens the dashboard in your browser and runs three checks, then writes
`display_test_results/summary.txt` (plus CSV files). Keep the browser window visible and in front: a hidden
tab is throttled and the test will tell you the run is invalid.
1. **Timing (rubric 3):** 100 s of simulated sensor data. Each update's time from the laptop receiving it
   to being drawn must be under 250 ms for at least 90% of updates.
2. **Indicators and alert (rubric 4):** 36 scripted steps put each sensor inside, just outside and far
   outside its limit, and raise POSSIBLE, LIKELY and fire. Each sensor's badge must be right at least 95% of
   the time; the survivor and fire banner 100%.
3. **Layout (rubric 4):** worst-case text at 1280x720, 1366x768 and 1920x1080 must fit with no scrolling and
   nothing cut off. All sensors are on the first screen, so every value is 0 clicks away.
Options: `--duration 100`, `--headless` (needs Playwright), `--out DIR`, `--name LABEL`.
Every run is saved in its own time-stamped folder under `display_test_results/`, so reruns never overwrite
earlier ones. A run folder holds `summary.txt`, `results.json`, `messages_received.csv` (every message the
base station received, all types, with test phase, time, sample number, raw bytes and decoded values),
`steps.csv` (the scripted values), `screen_records.csv` (what the page drew), `timing.csv`, `indicators.csv`
and screenshots. `display_test_results/history.csv` gets one line per run for comparing runs.
The expected answers in the test are written separately from the dashboard's own logic, so a wrong badge is caught.

## Safety behavior
- The base station sends a heartbeat at 2 Hz; the rover stops drive and arm if nothing arrives for 1 s.
- The drive/arm command is streamed at 10 Hz (zeros included), so a lost "stop" packet is corrected 100 ms later.
- E-stop is sent 3 times (the link can drop packets) and latches on the rover until it restarts. The
  dashboard stops streaming commands after E-STOP; restart the program to drive again.
- Other web pages can't drive the rover: requests from any origin other than the dashboard itself are rejected.
- The laptop ignores anything that doesn't come from the rover's IP address. The simulated rover locks onto
  the first address that sends to it and ignores others after that, so start the dashboard before anything
  else on the network talks to it, and restart the rover program if the laptop's address changes. Keep the
  HaLow network password-protected so nothing else can send commands to the rover.
