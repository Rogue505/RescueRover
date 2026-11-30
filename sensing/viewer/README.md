# RescueRover – Sensing & Detecting Subsystem (Raspberry Pi Pico 2)

All firmware is in one file: **`src/rescuerover.c`** (settings, sensors, fusion, detection, Pi 4 link, test display). The only other source is the unchanged Melexis MLX90640 library in `lib/mlx90640/`.

| Sensor | Bus | Output |
|---|---|---|
| MLX90640 thermal camera | I2C0 (GP4/GP5) | warm blobs 28–40 °C, bearing, hot spot ≥ 60 °C |
| SEN0395 mmWave radar | UART1 (GP8/GP9) | presence (moving or still), 9 m |
| ICS-43434 I2S mic | PIO0 (GP10/11/12), core 1 | voice-band dB SPL, sound indicator |
| GP2Y1010AU0F smoke | ADC0 (GP26) + GP15 | mg/m³, smoke indicator, alarm |

## Thermal + radar fusion
| State | Meaning | Points |
|---|---|---|
| `CONFIRMED` | warm body + radar breathing/movement | 3 |
| `THERMAL_ONLY` | warm body, radar not confirming yet | 2 |
| `RADAR_ONLY` | radar senses someone the camera can't see | 1 |
| `WARM_OBJECT` | warm area the working radar never confirms for 10 s | 0 |

While the radar senses someone, the camera accepts a 2-pixel blob instead of 4. A sound alert adds 1 point. A score of 3 or more is **LIKELY**, and 1–2 is **POSSIBLE**.

## Smoke and sound levels (sent to the Pi 4)
| Level | Sound (peak dB above background) | Smoke (mg/m³) |
|---|---|---|
| NONE | < 3 | < 0.05 |
| LOW | 3–6 | 0.05–0.10 |
| MEDIUM | 6–10 | 0.10–0.15 |
| HIGH | ≥ 10 and ≥ 45 dB (sound alert) | alarm (≥ 0.15 for 1 s) |

Each status packet carries `ind` (name) and `ind_lvl` (0–3) in the `mic` and `smoke` objects, plus the 0–100 `level` bar. Thresholds are the `SOUND_*` / `SMOKE_*` defines at the top of the file.

## Test mode (Pi 4 not connected) – ON by default
`#define TEST_MODE 1` at the top of `src/rescuerover.c`. UART0 is left unused. Open the Serial Monitor on the Pico's USB port and you get this every 0.5 s:
```
==== t=  12.5s  seq 48 [TEST MODE] fw 1.4 ==========
SURVIVOR  LIKELY   (score 3)
TARGET    CONFIRMED     90%  bearing -12.0 deg  - living person confirmed by camera and radar
  thermal max  33.8C mean  23.1C  blob  11 px (need 2)  WARM BODY
  radar   PRESENCE (breathing/movement)
SOUND     [#########|#####---------------]  62.0 dB (bg 41.0)  raw -48211..51377
SMOKE     [###--------|------------------] 0.030 mg/m3
```
You also get a text heat map of each thermal frame. Type these commands in the monitor:

| Command | Effect |
|---|---|
| `PING` | reply as to the Pi |
| `FRAMES ON/OFF` | send thermal frames |
| `JSON ON/OFF` | also print the raw packets the Pi would receive |
| `MAP ON/OFF` | heat map |
| `DASH ON/OFF` | dashboard |
| `RADAR SETUP` | save the 9 m range in the radar and start it (needed once per radar) |
| `RADAR RESET` | restore the radar's factory settings and start it |
| `LOOP ON/OFF` | send test text out GP8 (jumper GP8–GP9 to test the radar pins) |

When the Pi 4 is wired, set `TEST_MODE 0` and rebuild. Packets then go out on UART0 at 460 800 baud, and the dashboard stays on USB for debugging.

## Live graphical viewer (`viewer/rover_viewer.py`)
A window with the thermal camera in colour, 60 s graphs of sound, smoke, temperature and radar/detection state, and every raw value. It works with no firmware change.
```
pip install pyserial matplotlib numpy
python viewer/rover_viewer.py                    # Pico on USB (TEST_MODE), found automatically
python3 viewer/rover_viewer.py --port /dev/serial0 --baud 460800   # on the Pi 4
python viewer/rover_viewer.py --log run1         # also save run1.jsonl + run1.csv
python viewer/rover_viewer.py --replay run1.jsonl
```
Close the VS Code Serial Monitor first. Keys: `a` colour scale, `i` smoothing, `s` snapshot (PNG + frame CSV), `p` pause.
For a smoother thermal picture set `FRAME_PERIOD_MS` to 250 (4 frames/s instead of 1).

## Build (VS Code + Raspberry Pi Pico extension)
1. Import this folder with Pico SDK 2.1.0 or newer, and pick the Pico 2 board.
2. Click **Compile Project** to build `build/rescuerover_sensors.uf2`.
3. Hold BOOTSEL, plug in the board and drag the `.uf2` onto `RP2350`.

## Packets (one JSON object per line)
```json
{"type":"status","seq":42,"t_ms":10500,"survivor":"LIKELY","score":3,"fire_warning":0,
 "fusion":{"state":"CONFIRMED","confidence":90,"has_bearing":1,"bearing":8.6,"min_blob":2,"thermal_seen":1,"radar_seen":1,"hint":"..."},
 "thermal":{"ok":1,"ta":24.3,"min":21.0,"max":33.8,"mean":23.1,"max_rc":[12,20],"blob":11,"bearing":8.6,"person":1,"hotspot":0},
 "radar":{"ok":1,"present":1},
 "mic":{"ok":1,"spl":48.2,"peak":61.5,"ambient":41.0,"level":26,"alert_mark":30,"ind":"HIGH","ind_lvl":3,"sound":1},
 "smoke":{"ok":1,"warmup":0,"vo":0.912,"voc":0.880,"mg_m3":0.006,"level":1,"alarm_mark":30,"ind":"NONE","ind_lvl":0,"alarm":0}}
{"type":"frame","n":118,"w":32,"h":24,"scale":10,"data":[231,229, ...]}
```
To set up the Pi 4, add `enable_uart=1` and `dtoverlay=disable-bt` to `/boot/firmware/config.txt`, turn off the serial login shell, run `pip install pyserial`, then run `python3 pi4/pi4_receiver.py`.

Wiring: see the pin map at the top of `src/rescuerover.c`.
