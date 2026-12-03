# UAV Oscillating Platform Landing

> A vision-guided quadcopter that tracks an oscillating platform and syncs its descent for a soft, precise landing.

![Python](https://img.shields.io/badge/python-3.12-3776AB?logo=python&logoColor=white)
![ArduPilot](https://img.shields.io/badge/ArduCopter-4.7-0A6EB4)
![Raspberry Pi](https://img.shields.io/badge/Raspberry%20Pi-5-C51A4A?logo=raspberrypi&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-ArUco-5C3EE8?logo=opencv&logoColor=white)
![License](https://img.shields.io/badge/license-Apache%202.0-blue)

## Overview

An F450 quadcopter with a Pixhawk flight controller (ArduCopter) and a Raspberry Pi 5 companion computer lands autonomously on an ArUco landing pad. A downward camera finds the pad markers, a VL53L1X lidar measures the height, and a landing law on the Pi turns the marker offset into velocity commands that the Pixhawk follows in GUIDED mode. The final goal is to land on a platform that oscillates, matching the descent to the platform's motion so the touchdown is soft.

A ground station on a laptop shows live telemetry and video over Wi-Fi, sends the mission commands, and records every flight automatically.

**Status:** landing on a static ArUco pad works in flight (touchdown reached in GUIDED); the team is now making it steadier. Landing on the oscillating platform is the next phase.

## Team

| Name | Student ID |
|---|---|
| Carlos Cuadras Santaella | A01747209 |
| Ana Patricia González Alcocer | A01285361 |
| Aleany Lizeth Pérez Chávez | A00836152 |

## How it works

```
 Camera (640x360 @ 30 fps) ─┐
                            ├─► ArUco pad detection ─► landing law (PD + phases) ─► GUIDED velocity ─┐
 VL53L1X lidar (I2C) ───────┤                                                                       │
                            └─► optical flow + height ─► OPTICAL_FLOW / DISTANCE_SENSOR ────────────┤
                                                                                                    ▼
 Ground station (laptop) ◄──── Wi-Fi telemetry, video, CLI ────► Raspberry Pi 5 ◄── MAVLink ──► Pixhawk (ArduCopter)
```

- **Position hold without GPS:** the Pi computes optical flow from the camera and sends it with the lidar height to the Pixhawk, so ArduCopter's EKF can hold position indoors.
- **Pad perception:** the landing pad has a large marker for the approach and a small one at the touchdown point. Readings are tilt-compensated with the drone's attitude.
- **Landing law:** phases SEARCH → ALIGN → DESCEND → FINAL → TOUCHDOWN, with a PD controller on the horizontal error. It only descends while the error is small, and descends blind in the last centimetres, when the pad fills the camera view.
- **Safety interlocks:** commands are sent only when the pilot has started the mission and the Pixhawk is armed and in GUIDED. Leaving GUIDED with the RC switch gives control back to the pilot at once.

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

Wiring and Pi setup notes: [Integration.md](Integration.md).

## Repository layout

```
├── src/                     Onboard code (Raspberry Pi)
│   ├── main.py              Entry point: starts every node and the Wi-Fi bridge
│   ├── inputs/              Camera driver (+ calibration) and VL53L1X driver
│   ├── interfaces/          MAVLink link to the Pixhawk, Wi-Fi bridge to the ground station
│   ├── logic/               Vision, landing law, GUIDED sender, master node and its CLI
│   └── launchers/           start.sh / stop.sh (used by the systemd service)
├── ground_station/          Laptop panel: telemetry, video, mission buttons, flight logs and plots
├── tests/                   Unit, vision, control, SIL and HIL tests
├── tools/                   Setup scripts, Pi updater, simulation and debugging tools
├── firmware/esp32/          ESP32 firmware that moves the oscillating platform (web page + OTA)
├── experiments/             Recorded flights and vision logs (CSV, events, plots)
├── docs/                    Design notes and hand-offs
├── ros2_ws/                 ROS 2 Jazzy packages (earlier simulation setup)
└── notebooks/               ArUco exploration
```

## Getting started

### Raspberry Pi (onboard)

Follow [tools/setup/raspberry_pi/README.md](tools/setup/raspberry_pi/README.md). It clones the repo, creates the Python environment and installs the `drone` systemd service, which runs `src/main.py` at boot.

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

## Flight data

Every armed flight is recorded automatically on the ground station:

- `experiments/flights/<date>/`: flight CSV (Pixhawk telemetry, optical flow, lidar, link health), an events log (modes, Pixhawk parameters, status texts) and plots.
- `experiments/vision/<date>/`: vision CSV (pad offset, height, attitude and every landing-law output).

## Tests

```bash
pip install pytest
pytest tests/unit tests/control tests/vision
```

## Safety

Always keep a pilot on the RC transmitter, ready to leave GUIDED. Test new code with the propellers removed first, and record every flight.

## License

Copyright 2026 Carlos Cuadras Santaella, Ana Patricia González Alcocer and Aleany Lizeth Pérez Chávez.

Licensed under the [Apache License 2.0](LICENSE).
