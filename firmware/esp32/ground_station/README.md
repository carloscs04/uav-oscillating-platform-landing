# ESP32 lead-screw ground station (oscillating platform)

Firmware for the ESP32 that drives the three lead screws of the oscillating platform. It moves the platform up and down in Z only (the platform never tilts) and is controlled from a web page served by the ESP32 itself.

- **Z routine:** homes the three nuts on their limit switches, lowers the platform and swings it up and down. At the end it returns home and checks for lost steps.
- **Move Z:** moves the platform an exact distance (cm) up or down from where it is.
- **Manual jog:** each motor moves only while its button is held, with a speed ramp.
- **Emergency stop:** STOP button on the page, or send `x` over Serial (115200 baud).
- **OTA updates:** upload new firmware over Wi-Fi at `http://<ESP32 IP>/update`.

Core 0 runs Wi-Fi, the web server and OTA; core 1 generates the step pulses, so Wi-Fi does not add jitter to the motors.

## What you need

| Item | Details |
|---|---|
| Board | ESP32 dev board (classic ESP32, e.g. ESP32 DevKit V1) |
| Arduino IDE board package | **esp32** by Espressif Systems (Boards Manager) |
| Library | **ElegantOTA** by Ayush Sharma (Library Manager) |
| Drivers | 3 stepper drivers on a CNC-style shield (slots X, Y, Z), full steps |
| Limit switches | 3, one per lead screw, wired to GND (pressed = LOW) |

If the Boards Manager does not list the ESP32, add this URL in *File → Preferences → Additional boards manager URLs*:
`https://espressif.github.io/arduino-esp32/package_esp32_index.json`

## Wi-Fi passwords

The network names and passwords are **not** in git. Before the first upload:

1. Copy `secrets.example.h` to `secrets.h` in this folder.
2. Write your networks in `secrets.h`. The ESP32 connects to whichever of the two is available.

`secrets.h` is listed in `.gitignore`, so it never reaches GitHub.

## Upload

1. Open `ground_station.ino` in the Arduino IDE (the folder must keep the name `ground_station`).
2. Select your ESP32 board and port, then upload over USB.
3. Open the Serial Monitor at 115200 baud: it prints the IP address once connected.
4. Open `http://<IP>/` in a browser on the same network.

After the first USB upload, later updates can go over Wi-Fi at `http://<IP>/update` (*Sketch → Export compiled binary*, then upload the `.bin`). Starting an OTA update stops the motors.

> The `/update` page has no password: anyone on the same network can flash the board. Use it only on a network you trust.

## Pins

| Function | Motor X | Motor Y | Motor Z |
|---|---|---|---|
| STEP | 26 | 25 | 33 |
| DIR | 13 | 32 | 4 |
| Limit switch | 27 | 14 | 22 |

Board LED: pin 2.

## Mechanics

200 steps per turn, no microstepping, 8 mm per turn (25 steps/mm), 260 mm useful travel. Distances on the page are millimetres of the **platform** in Z; the code converts them to nut travel with the arm geometry (`ARM_LENGTH_MM`, `HOME_OFFSET_MM`). Press **HOME only** once after every reset before using *Move Z*.
