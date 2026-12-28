# DRONE//CUBE

A quadcopter flight controller written from scratch, together with everything around it: a physics simulator, a 3D flight viewer with a pilot interface, a ground station, and firmware that can run the same flight code on a real STM32H7 board (hardware-in-the-loop).

![Flight page: pilot panel, pre-flight checklist and failsafe test](docs/screenshots/flight.png)

## What is in the box

| Part | Folder | What it does |
|------|--------|--------------|
| Flight code | `fc/vehicle/quad` | Attitude and rate loops, height and position hold, estimator, missions, failsafes. No allocation, no simulator code. |
| Simulator | `fc/sim/quadsim` | Rigid-body physics, motors, battery, wind, ground, sensors (IMU, barometer, GPS, compass). |
| Flight viewer | `fc/viewer` | `flight_viewer`: OpenGL scene and a Dear ImGui interface with pages for FLIGHT, VEHICLE, WORLD, SENSORS, PID, KALMAN, HITL and HELP. |
| Ground station | `fc/gcs` | `gcs`: MAVLink ground station (DATA, PLAN, SETUP, CONFIG, LINK). |
| Firmware | `fc/firmware` | STM32H753 builds of the same flight code, including the HITL build. |
| Tests | `fc/tests` | 97 tests run by `ctest`; 3 of them drive the viewer's interface with scripted clicks and need a display (they skip without one). |

## Build and run

Needs a C++17 compiler, CMake, GLFW and OpenGL. On Ubuntu:

```bash
sudo apt install cmake g++ make libglfw3-dev libgl1-mesa-dev xorg-dev
cmake -S fc -B fc/build -DCMAKE_BUILD_TYPE=Release
cmake --build fc/build -j"$(nproc)"
cd fc/build
./flight_viewer          # the viewer (run from this folder: it finds ../config/vehicle.cfg)
./gcs                    # the ground station (listens on UDP 14550)
ctest -j"$(nproc)"       # every test
```

Warnings are errors. GitHub Actions builds Debug and Release and runs all tests on every push (`.github/workflows/ci.yml`).

## The viewer

| | |
|---|---|
| ![PID page](docs/screenshots/pid.png) | ![Command palette](docs/screenshots/palette.png) |
| **PID**: live gains with step-test graphs, profiles, undo/redo | **Ctrl+K** command palette |
| ![Vehicle page](docs/screenshots/vehicle.png) | ![World page](docs/screenshots/world.png) |
| **VEHICLE**: pick or design a drone | **WORLD**: environment, objects, editor, gates, flight logs |

### Flying safely

* **Pre-flight checklist.** Arming (Arm button, Z key, palette) is refused until gyro and accelerometer, barometer, level, standing still, GPS fix, compass and battery are all green. The first failing line says why. *Bench mode* is an explicit switch for work on the ground.
* **Failsafes.** The flight code lands on a critical battery, flies home and lands when the ground station goes silent, and holds at the fence. The viewer feeds it the battery level and link age, shows each event as a red frame with a banner, a toast and a beep, and has a *Simulate link loss* switch so you can test it.
* **Battery** checks apply only when the vehicle has a battery switched on (`battery.cells` greater than 0 in `vehicle.cfg`).

### Working with it

* **Command palette** (`Ctrl+K`): type a few letters to go to a page, arm, take off, land, restart, change the accent colour and more.
* **Flight logs.** Every run longer than 2 seconds is saved when it ends (the newest 40 are kept). On WORLD, PLAY tab, pick one to replay it. Run statistics (max height, range, speed) are shown.
* **PID profiles.** Save, load and delete named sets of gains. A slider's amber bar shows it differs from the base; right-click puts that one back; Undo and Redo step through your edits.
* **Look.** Six accent colours, panel opacity, shadows and animations on the HELP page. Saved between runs.
* **Window.** Minimum size 1200 x 720. `F11` toggles fullscreen.

### Keys

| Key | Action |
|-----|--------|
| `J` `L` / `I` `K` / `U` `O` | roll / pitch / turn |
| `Z` / `X` | arm, then take off; throttle up / down |
| `Space` | restart the flight |
| `M` (hold) | slow motion |
| `Ctrl+K` | command palette |
| `F5`..`F8`, `Tab`, `,` `.` | move between pages |
| `F2` `F3` `F4` `F11` | HUD, scene, side rail, fullscreen |
| `Esc` | close the palette, otherwise quit |

### Where it keeps things

| What | Where |
|------|-------|
| Interface settings | `~/.config/drone_cube/ui.cfg` |
| PID profiles | `~/.config/drone_cube/profiles/NAME.pid` |
| Flight logs | `~/.local/share/drone_cube/logs/flight_*.csv` |
| Alarm sound | `~/.cache/drone_cube/alarm.wav` (played with `paplay`, `pw-play` or `aplay` if present; otherwise the alarm is visual only) |

The vehicle and sensor files in `fc/config` are never written by the viewer.

## Layout

```
fc/vehicle/quad   flight code            fc/viewer     flight_viewer
fc/sim/quadsim    simulator              fc/gcs        ground station
fc/hal            hardware abstraction   fc/link       MAVLink
fc/libs           shared helpers         fc/firmware   board builds
fc/config         vehicle, sensors, world, parts       fc/tests      tests
```

## Testing the viewer without a person

`VIEWER_SCRIPT=file.txt` runs a script of clicks, drags, key presses and typed text, one line per frame, and prints the viewer's state with `log` lines (see `fc/viewer/script.h`). The events go into Dear ImGui's own input queue, inside the program: nothing is sent to the desktop, so a test can never press keys in another window. `fc/tests/ui/*.txt` are scripts with `# expect` lines, run by `fc/tests/run_ui_test.py` as `ui_palette`, `ui_pid` and `ui_failsafe`. They use a private HOME, so your settings, profiles and logs are untouched. Without a display they skip; on a machine with no screen run `xvfb-run -a ctest -R ui_`.

Scripted screenshots: `VIEWER_SHOT=file.ppm` (save a picture and quit), `VIEWER_PAGE=n`, `VIEWER_SUB=n`, `VIEWER_SIZE=WxH`, `VIEWER_FRAMES=n`, `VIEWER_PALETTE=text`.
