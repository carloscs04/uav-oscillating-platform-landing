# UAV Oscillating Platform Landing

> A vision-guided quadcopter that tracks an oscillating platform and syncs its descent for a soft, precise landing.

![Python](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)
![ArduPilot](https://img.shields.io/badge/ArduCopter-4.7-0A6EB4)
![Raspberry Pi](https://img.shields.io/badge/Raspberry%20Pi-5-C51A4A?logo=raspberrypi&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![ESP32](https://img.shields.io/badge/ESP32-platform-E7352C?logo=espressif&logoColor=white)
![License](https://img.shields.io/badge/license-Apache%202.0-blue)

## Overview

An F450 quadcopter with a Pixhawk flight controller (ArduCopter) and a Raspberry Pi 5 companion computer lands autonomously on an ArUco landing pad mounted on a platform that oscillates up and down. A downward camera finds the pad markers and a VL53L1X lidar measures the height. The Pi holds the drone centred over the pad at a chosen height, follows the platform as it moves, brings it down softly and hands over to ArduPilot's precision landing for the touchdown.

A ground station on a laptop shows live telemetry and video over Wi-Fi, sends the flight commands and records every flight automatically. The platform is driven by three lead screws controlled by an ESP32 with its own web page.

**Status (December 2026):** position hold and precision landing work on the static pad; the team is flying and tuning the landings on the oscillating platform.

## Team

| Name | Student ID |
|---|---|
| Carlos Cuadras Santaella | A01747209 |
| Ana Patricia González Alcocer | A01285361 |
| Aleany Lizeth Pérez Chávez | A00836152 |

## How it works

```
 Camera (640x360 @ 30 fps) ─┐
                            ├─► ArUco pad detection ─► pad position ─► GUIDED position target ───────┐
 VL53L1X lidar (I2C) ───────┤                              └──────────► LANDING_TARGET (precision LAND)┤
                            └─► optical flow + height ─► OPTICAL_FLOW / DISTANCE_SENSOR ────────────┤
                                                                                                    ▼
 Ground station (laptop) ◄──── Wi-Fi telemetry, video, CLI ────► Raspberry Pi 5 ◄── MAVLink ──► Pixhawk (ArduCopter)
```

- **Position hold without GPS:** the Pi computes optical flow from the camera and sends it with the lidar height to the Pixhawk, so ArduCopter's EKF can hold position indoors.
- **Pad perception:** the pad has a large marker for the approach and a small one at the touchdown point. Every visible marker is fused into one touchdown point, tilt-compensated with the drone's attitude, with no jump when the camera moves from one marker to the other.
- **Position hold (HOLD):** in GUIDED the Pi sends the pad's position in the Pixhawk's own EKF frame as a position target, so the Pixhawk's position loop keeps the drone centred at the chosen height and follows the platform up and down.
- **Soft descent and precision landing:** SOFT LAND descends at 3 cm/s relative to the pad down to 45 cm; LAND then uses ArduPilot's precision landing with the `LANDING_TARGET` messages the Pi sends, and the Pi cuts the motors as soon as the drone sits on the pad.
- **Height protection:** a lidar gate uses the camera and the barometer to reject false readings from slots or edges of the platform.
- **Safety interlocks:** the Pi sends commands only while the Pixhawk is armed and in GUIDED, and it never changes the flight mode. Leaving GUIDED with the RC switch gives control back to the pilot at once.

A velocity-based landing law (phases SEARCH → ALIGN → DESCEND → FINAL → TOUCHDOWN) is still available from the terminal; it was replaced by position hold because the Pi's processing delay made the velocity loop oscillate.

## Hardware

| Component | Role |
|---|---|
| F450 frame | Airframe |
| Pixhawk 1 running ArduCopter 4.7 | Flight control, EKF3 state estimation |
| Raspberry Pi 5 (4 GB) | Companion computer: vision, landing law, MAVLink |
| USB camera, downward-facing | ArUco detection and optical flow |
| VL53L1X time-of-flight lidar (I2C) | Height above the pad |
| CP2102 USB-serial adapter | Pi ↔ Pixhawk TELEM2, 921600 baud |
| ArUco landing pad, 762 x 762 mm | Landing target |
| Oscillating platform: 3 lead screws + ESP32 | Moves the pad up and down ([firmware](firmware/esp32/ground_station/README.md)) |

Wiring and Pi setup notes: [Integration.md](Integration.md).

## Repository layout

```
├── src/                     Onboard code (Raspberry Pi)
│   ├── main.py              Entry point: starts every node and the Wi-Fi bridge
│   ├── inputs/              Camera driver (+ calibration) and VL53L1X driver
│   ├── interfaces/          MAVLink link to the Pixhawk, Wi-Fi bridge to the ground station
│   ├── logic/               Vision, position hold, landing law, height protection, master node and CLI
│   └── launchers/           start.sh / stop.sh (used by the systemd service)
├── ground_station/          Laptop panel: telemetry, video, mission buttons, flight logs and plots
├── tests/                   Unit, vision, control, SIL and HIL tests
├── tools/                   Setup scripts, Pi updater, simulation and debugging tools
├── firmware/esp32/          ESP32 firmware that moves the oscillating platform (web page + OTA)
├── experiments/             Recorded flights and vision logs (CSV, events, plots)
├── docs/                    Project context guide and ArUco exploration notebook
├── ros2_ws/                 ROS 2 Jazzy packages (earlier simulation setup)
```

## Getting started

### Raspberry Pi (onboard)

Follow [tools/setup/raspberry_pi/README.md](tools/setup/raspberry_pi/README.md). It clones the repo and creates the Python environment; on the drone `src/main.py` runs at boot as the `uav-opl` systemd service.

To run it by hand:

```bash
source .venv/bin/activate
python3 src/main.py
```

### Ground station (laptop)

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt -r ground_station/requirements.txt
pip install -e .
./ground_station/launchers/run_linux.sh          # Windows: ground_station\launchers\run_windows.bat
```

The panel finds the Pi over Wi-Fi. Flight actions (GUIDED, LOITER, HOLD, SOFT LAND, LAND, ABORT) are buttons on the panel; everything else is available in its CLI (`help` lists the commands).

### Oscillating platform (ESP32)

Open `firmware/esp32/ground_station/ground_station.ino` in the Arduino IDE with the **esp32** board package and the **ElegantOTA** library, copy `secrets.example.h` to `secrets.h` with your Wi-Fi networks, and upload. Details in its [README](firmware/esp32/ground_station/README.md).

## Flying a test

1. Take off in ALT_HOLD with **BARO FLIGHT** and climb to about 1 m.
2. Fly over the pad and switch to LOITER, then to GUIDED.
3. **HOLD** centres the drone over the pad (the arrows change the height).
4. **SOFT LAND** brings it down to 45 cm, then **LAND** finishes with precision landing.
5. Leave GUIDED with the RC switch at any moment to take over.

## Flight data

Every armed flight is recorded automatically on the ground station:

- `experiments/flights/<date>/<time>_<codename>/`: flight CSV (Pixhawk telemetry, optical flow, lidar, link health), events log (modes, Pixhawk parameters, status texts), position-hold / precision-landing log with its summary and figures.
- `experiments/vision/visionlog/<date>/`: vision CSV (pad offset, height, attitude and the landing-law output).
- `experiments/vision/pid/<date>/`: compact control log while in GUIDED.

## Documentation

- [docs/project_context.md](docs/project_context.md): full project guide (architecture, pad, estimation, guidance modes, flight procedure, CLI, logs, tuning, known issues).
- [Integration.md](Integration.md): Raspberry Pi and Pixhawk wiring and setup.
- [firmware/esp32/ground_station/README.md](firmware/esp32/ground_station/README.md): platform firmware.
- [docs/notebooks/ArUCO.ipynb](docs/notebooks/ArUCO.ipynb): ArUco exploration.

## Tests

```bash
pip install pytest
pytest tests/control tests/vision
```

## Safety

Always keep a pilot on the RC transmitter, ready to leave GUIDED. Test new code with the propellers removed first, and record every flight.

## License

Copyright 2026 Carlos Cuadras Santaella, Ana Patricia González Alcocer and Aleany Lizeth Pérez Chávez.

Licensed under the [Apache License 2.0](LICENSE).
