# Project context and working guide

Everything needed to understand, run and keep developing the UAV oscillating-platform landing system: the hardware, how the onboard and ground-station software fit together, how a flight is flown, where the data goes, the current tuning, the known problems and the rules the team works by.

State as of **2026-12-02**. Code changes fast: check a file before relying on what this guide says about it.

---

## 1. Goal

An F450 quadcopter lands autonomously on an ArUco landing pad, and finally on a **platform that oscillates up and down**, touching down softly. The Raspberry Pi on the drone sees the pad with a downward camera and guides the Pixhawk; a pilot on the RC transmitter can take over at any moment.

## 2. Hardware

| Part | Details |
|---|---|
| Airframe | F450 quadcopter, 3S LiPo |
| Flight controller | Pixhawk 1 running **ArduPilot ArduCopter 4.7.2** (not PX4, despite some older notes) |
| Companion computer | Raspberry Pi 5 (4 GB), runs `src/main.py` as the `uav-opl` systemd service from `/home/pi/uav-opl` |
| Camera | USB `usb_0bdc_8088`, **640 x 360 @ 30 fps** MJPG, pointing straight down. Used for ArUco **and** optical flow |
| Rangefinder | VL53L1X time-of-flight lidar on I2C (ground clearance on the floor: 0.09 m) |
| Pi ↔ Pixhawk | CP2102 USB-serial adapter on TELEM2, 921600 baud, MAVLink 2 (`/dev/serial/by-id/usb-Silicon_Labs_CP2102_...`) |
| Ground station | Laptop on the same Wi-Fi as the Pi |
| Landing pad | 762 x 762 mm corrugated plastic mat with speckle tiles and ArUco markers |
| Oscillating platform | Three lead screws driven by an ESP32 (`firmware/esp32/ground_station/`) |

Camera calibration: `src/inputs/camera_driver/calib/usb_0bdc_8088_640x360.yaml` (fx 654.1, fy 654.7, cx 326.1, cy 160.2, rms 0.33 px, FOV 52.1° x 30.8°). The fx standard deviation (12.7 px, ~1.9 %) means up to ~2 % scale uncertainty in distances.

No GPS and no compass: everything is indoors.

## 3. Architecture

```
 Camera ──► camera_node ──► ArUco detection + pad fusion ──► landing law / pad locator ──► GUIDED sender ──┐
   │                                                                                                      │
   └─────► optical flow ──┐                                                                               ▼
 VL53L1X ─► lidar gate ───┴─► sensor feed: OPTICAL_FLOW, DISTANCE_SENSOR, LANDING_TARGET ──► MAVLink ──► Pixhawk
                                                                                                          │
 Ground station ◄──── Wi-Fi: telemetry, video, CLI, logs ────► Raspberry Pi (MasterNode + Wi-Fi bridge) ◄─┘
```

### Onboard (`src/`, Raspberry Pi)

| Path | What it does |
|---|---|
| `main.py` | Starts `MasterNode` (every subsystem) and the Wi-Fi bridge |
| `inputs/camera_driver/` | Camera backends (USB, CSI), calibration, `camera_node.py` (runs detection, flow and the landing law on every frame), `config.yaml` |
| `inputs/distance_sensor/` | VL53L1X driver and state |
| `interfaces/MAVLink/` | Link to the Pixhawk: listener, `vehicle_state.py`, `tx/sensor_feed.py` (flow, rangefinder, LANDING_TARGET at 20 Hz), `tx/flight_cmd.py` (GUIDED setpoints), `flow_check.py`, ArduPilot parameter files |
| `interfaces/Bridge_WIFI/` | UDP bridge to the ground station (telemetry, video, CLI); locked to one ground station at a time |
| `logic/vision/` | ArUco detector, pose, tracker, `pixel_target.py` (tilt-compensated target), `pad_fusion.py`, `optical_flow.py`, `height_check.py` |
| `logic/control/` | `landing_law.py`, `guided_sender.py`, `pad_locator.py`, `lidar_gate.py`, `auto_height_source.py`, `touchdown_cut.py` |
| `logic/master/` | `MasterNode`, command guard, and the CLI command handlers (`cmd_nodes/`) |

### Ground station (`ground_station/`, laptop)

Tkinter panel (`panel/master_panel.py`, started with `launchers/run_linux.sh` or `run_windows.bat`): live telemetry, camera video, 3-axis plots, the flight buttons and an embedded terminal for the Pi's CLI. All logs are written **on the laptop**, nothing on the Pi (`utils/`: flight, vision, PID and precision-landing loggers, and `flight_plots.py`).

### Platform (`firmware/esp32/ground_station/`)

ESP32 sketch with its own web page: Z routine (home, lower, swing up and down), move Z by a distance, manual jog, emergency stop, OTA updates. Wi-Fi passwords go in `secrets.h` (not in git). See its README.

## 4. Landing pad

Pad frame, seen from above, in mm: **origin = where the drone centre touches down (mat centre), x = right, y = front (landing heading), z = up**. Every marker is glued with its printed top edge towards the front. Dictionary `DICT_4X4_50`. The `landing_pad` section of `src/inputs/camera_driver/config.yaml` is the single source of truth for both printing (`tests/vision/make_pad.py`) and the code.

| ID | Black square | Centre (mm) | Role | Working range |
|---|---|---|---|---|
| 20 | 24.9 mm | (0, 0) | Touchdown point | 0.09–0.6 m |
| 10 | 100 mm | (−126, 10), measured 2026-11-27 | Main approach marker | ~0.33–2.5 m |
| 31–34 | 50 mm | (±280, ±280) | Corner markers (designed values, not in use) | ~0.3–1.3 m |

The onboard tracker reports IDs **10 and 20** (`aruco.ids`). `pad_fusion.py` averages every visible pad marker, weighted by height (ID 10 above 0.70 m, ID 20 below 0.60 m, linear hand-over in between) and fades out the difference when the set of markers changes, so the touchdown point never jumps.

Decisions already made:
- No two markers with the same ID and no marker inside another (the tracker is keyed by ID; `DICT_4X4_50` corrects only 1 bit).
- The speckle background exists because the **optical flow uses the same camera**: a plain mat kills the flow right over the pad. Do not make it sparser.
- Matte only: glossy tape or laminate over the markers causes glare and lost detections.
- `camera_offset_mm: [0, 0]` is still a placeholder. If the real lens offset is measured and is not zero, ID 20 must move to that point.

## 5. Estimation: flow, height and EKF

- **Optical flow** (`logic/vision/optical_flow.py`): computed on the Pi from the camera and sent as MAVLink `OPTICAL_FLOW` (msg 100, `flow_rate_x/y` in rad/s, so MAVLink 2 is required). ArduPilot removes the drone's own rotation with its gyro. The camera → body axis mapping is set only in `optical_flow` of the camera `config.yaml` (`swap_xy`, `invert_x`, `invert_y`), chosen with the `flowtest` rotation test; the final sign multipliers in `sensor_feed.py` stay at 1. Lamp-flicker row bands are removed before tracking (room lights made LOITER blind sideways).
- **Height**: the VL53L1X goes to the Pixhawk as `DISTANCE_SENSOR`. The **lidar gate** (`lidar_gate.py`) rejects spikes (slots in the platform, table edges) using the camera height and the barometer as referees; when in doubt the barometer holds the height. Lidar gate and automatic height source are **off by default** (`lidargate`, `autoheight` commands).
- **EKF3 source sets** (`src/interfaces/MAVLink/ardupilot_flow_loiter.param`): set 1 = flow velocity + rangefinder height (active at boot); set 2 = flow + barometer. The typical flight takes off on the barometer (**BARO FLIGHT** button) and `auto_height_source.py` can switch to the lidar in LOITER/GUIDED.
- **Precision landing**: `PLND_TYPE 1` (companion computer). The Pi sends `LANDING_TARGET` with the pad position as soon as a camera measurement exists (max age 0.15 s); ArduPilot does its own tilt compensation.

Load the parameter file in QGroundControl (`ardupilot_flow_loiter_qgc.params`) or Mission Planner, then reboot the Pixhawk. The `flowcheck` command compares the live parameters with the file.

## 6. Guidance modes on the Pi

All of them send commands **only** while the Pixhawk is armed, flying and in the mode the pilot chose with the RC; leaving GUIDED disarms the sender at once. None of them changes the flight mode on its own.

| Mode | Command / button | What it does |
|---|---|---|
| **Position hold** (current method) | `poshold <cm>`, panel **HOLD** with up/down arrows | GUIDED. Sends a **position target** in the Pixhawk's EKF frame: north/east = the pad (`pad_locator.py`: camera offset + EKF position at frame time, filtered), down = the height above the pad. The Pixhawk's own position loop does the control, so the Pi's delay does not enter the loop. Follows a rising or falling platform (vertical-speed feed-forward). Pad lost: holds xy and climbs slowly up to 25 cm to find it again |
| **Soft descent** | `poshold down [cm]`, panel **SOFT LAND** | 3 cm/s relative to the pad, only while the pad error is under 8 cm, down to a floor of 45 cm; then holds until LAND |
| **Precision LAND** | panel **LAND** (or RC) | ArduPilot LAND with precision landing on the Pi's `LANDING_TARGET` |
| **Touchdown cut** | automatic, `touchcut` | In LAND, once the lidar sits at ground clearance and stops changing with the pad recently seen, the Pi force-disarms (prevents the drone skating off the table) |
| Landing law, velocity stages (earlier method) | `landshadow start/arm …`, `approach`, START MISSION | GUIDED body-frame velocities from `landing_law.py` (phases SEARCH → ALIGN → DESCEND → FINAL → TOUCHDOWN, PD control). Still available in the terminal; replaced by position hold because the velocity loop oscillated with the Pi's delay |

## 7. Flying a test

Standard sequence on the platform:

1. Power on; wait for the Pi to connect to the ground station. Run `flowcheck` (parameters, flow, rangefinder, failsafes).
2. Take off in **ALT_HOLD** with **BARO FLIGHT**, climb to about 1 m.
3. Fly over the pad and switch to **LOITER** on the RC.
4. Switch to **GUIDED**, press **HOLD** (default 60 cm) and adjust with the arrows.
5. **SOFT LAND** down to 45 cm, then **LAND** for the precision landing; the touchdown cut disarms on the pad.
6. Any problem: leave GUIDED with the RC mode switch (ch5). **ABORT** is on the panel.

Turning HOLD off asks for confirmation; flight buttons react only to mouse clicks (never to the space key).

## 8. CLI

The panel terminal sends commands to the Pi; `help` lists them all. The most used:

| Command | Use |
|---|---|
| `status`, `help` | Overall state, command list |
| `flowcheck`, `flowtest`, `flowwatch`, `flowrec [s]` | Optical flow checks, rotation test, live view, record the frames the flow sees |
| `poshold <cm> / +5 / -5 / down [cm] / off` | Position hold over the pad |
| `touchcut` | Touchdown cut status |
| `lidargate`, `autoheight`, `heightsrc`, `camlidar` | Height protection, EKF height source, camera-vs-lidar check |
| `visionlog [s]`, `arucowatch`, `markers`, `followunknown` | Vision recording and checks |
| `calibrate <gyro/level/baro>`, `baroflight`, `prearm` | Pixhawk calibrations and arming checks |
| `arm`, `disarm`, `force_disarm`, `mode`, `land` | Vehicle commands (guarded) |

## 9. Data and logs

Recorded automatically on the ground station, one folder per flight:

| Path | Contents |
|---|---|
| `experiments/flights/<date>/<HH-MM-SS>_<codename>/` | Flight CSV (telemetry, flow, lidar, link health), `_events.log` (modes, every Pixhawk parameter at arming, status texts, gate decisions), precision-landing / position-hold log `_plnd.csv` with its summary and figures (`.png`, `_xy.png`) |
| `experiments/vision/visionlog/<date>/` | Vision CSV of every armed flight: pad offset, height, attitude and the landing law output |
| `experiments/vision/pid/<date>/` | Compact control log while armed in GUIDED |

Tools: `tools/organize_flights.py` (moves old flat logs into per-flight folders), `python -m ground_station.utils.flight_plots <_plnd.csv>` (figures for any flight), `tools/landing_sim.py` (offline landing-law simulation to compare settings, not flight truth).

The logs are committed to git so the whole team can use them.

## 10. Current state and tuning (2026-12-02)

- Position hold and precision landing on the **static** pad work; the team is flying the **oscillating platform** with HOLD → SOFT LAND → LAND.
- Horizontal hold: `PSC_NE_VEL_I` 0.5 (0.75 swung more; 0.25 drifted), `PSC_NE_VEL_P` 1.8, `PSC_NE_VEL_D` 0.25.
- `PLND_XY_DIST_MAX` 0.12 (LAND would not descend with the pad 5–10 cm off during the HOLD swing).
- Soft descent floor 45 cm: below ~45 cm the hold swung ±10 cm and lost the pad, so LAND + precision landing does the last part.
- Each change is written in the commit message with the flight that motivated it (time and codename), and the flight data is in `experiments/`.

## 11. Known issues and constraints

- **Pi power**: an undervoltage (`vcgencmd get_throttled` = `0x50005`) was seen and likely caused in-flight telemetry freezes. Check `vcgencmd get_throttled` = `0x0` before flying; the Pi needs a ≥ 5 A BEC at 5.1–5.2 V with short, thick wires.
- **Yaw imbalance**: motors 1 + 2 run ~390 µs above 3 + 4 in hover, giving a ~11° yaw kick at take-off.
- **`debug_force_arm()`** writes `ARMING_CHECK`, `DISARM_DELAY`, `BRD_SAFETYENABLE` and `FS_THR_ENABLE` = 0 permanently. It is kept on purpose: run `flowcheck` before every real flight to catch `FS_THR_ENABLE = 0`.
- **One ground station at a time**: the Pi locks to the laptop that is connected.
- **Service files in the repo are out of date**: `tools/setup/raspberry_pi/drone.service` points to `start_onboard.sh` / `stop_onboard.sh`, which do not exist (the launchers are `src/launchers/start.sh` / `stop.sh`), and `setup_rasp.sh` looks for it in `tools/launcher/`. The service running on the drone is `uav-opl`; check it on the Pi before reinstalling.
- The Pi and the laptop have had different copies of the repo before: commit and pull before every session.

## 12. Working rules

1. **One change at a time**, then fly and compare against the previous flight.
2. **Log every flight.** The commit message says which flight motivated the change.
3. A pilot is always on the RC, ready to leave GUIDED. New code is tested on the bench with the propellers removed first.
4. Nothing on the Pi changes the flight mode on its own; the pilot chooses the modes.
5. Keep parameters in `ardupilot_flow_loiter.param` (and regenerate the QGC file) instead of only changing them on the Pixhawk.
6. Do not change `debug_force_arm()`.

## 13. Running the code

- **Pi:** see `tools/setup/raspberry_pi/README.md`. By hand: `source .venv/bin/activate && python3 src/main.py` (stop the service first with `sudo systemctl stop uav-opl`: only one program can open the camera).
- **Ground station:** `pip install -r requirements.txt -r ground_station/requirements.txt && pip install -e .`, then `./ground_station/launchers/run_linux.sh`.
- **Tests:** `pytest tests/control tests/vision`.
- **Pad printing:** `python3 tests/vision/make_pad.py` (tiles and marker sheets in `tests/vision/markers/`).
- **Vision bench tool:** `python3 tests/vision/aruco_live.py --config src/inputs/camera_driver/config.yaml` (web view on port 8000).
- **ArUco exploration notebook:** `docs/notebooks/ArUCO.ipynb`.
