# Drone

[![Last commit](https://img.shields.io/github/last-commit/k4rpenko/Drone?logo=github)](https://github.com/k4rpenko/Drone/commits/main)
![Platform](https://img.shields.io/badge/platform-Windows%20%28MSVC%20%7C%20MinGW%29-0078D6)
![Model](https://img.shields.io/badge/model-Bitcraze%20Crazyflie%202-1F2937)

![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus&logoColor=white)
![CMake](https://img.shields.io/badge/CMake-3.15%2B-064F8C?logo=cmake&logoColor=white)
![MuJoCo](https://img.shields.io/badge/MuJoCo-physics-E05D44)
![GLFW](https://img.shields.io/badge/GLFW-3.4-2496ED)
![OpenGL](https://img.shields.io/badge/OpenGL-3D-5586A4?logo=opengl&logoColor=white)
![Dear ImGui](https://img.shields.io/badge/Dear%20ImGui-1.91.8-3B82F6)
![Python](https://img.shields.io/badge/Python-3%20%28mujoco%29-3776AB?logo=python&logoColor=white)

Real-time **C++20** quadcopter physics simulation and flight controller built on **MuJoCo**, **GLFW**, **OpenGL**, and **Dear ImGui**. Simulates a **Bitcraze Crazyflie 2** with PD altitude stabilization, quaternion-based target yaw tracking, live telemetry controls, and a 3D heading ray overlay.

<p align="center">
  <img src="./Знімок%20екрана%202026-12-28%20002337.png" alt="Bitcraze Crazyflie 2 hovering in MuJoCo C++ with Dear ImGui telemetry panel and heading ray" width="100%" />
  <br />
  <sub>Live simulation: Bitcraze Crazyflie 2 stabilizing height, aligning its forward heading ray toward the red target obstacle, and reporting telemetry in the Dear ImGui panel.</sub>
</p>

## Features

- **MuJoCo 60 Hz Physics Loop** — runs the `bitcraze_crazyflie_2` MJCF model with adjustable simulation speed (`0.1×`–`2.0×`), pause/resume, and instant state reset.
- **PD Altitude Hover Controller** — stabilizes vertical height (`Drone::hoverAt`) around hover thrust (`0.26487`) using proportional position error and vertical velocity damping.
- **Quaternion Target Yaw Tracking** — computes the yaw error from the drone's quaternion toward the `obstacle` body (`DroneAction::ChangeDiraction`) with smooth angular-rate ramping and velocity feedback.
- **Live Dear ImGui HUD** — displays simulation time, height (`z`), vertical speed, yaw angular velocity, speed slider, and `Target Z` slider.
- **3D Heading Ray & Follow Camera** — renders the drone's forward X-axis vector directly into `mjvScene` and locks the orbital camera onto the quadcopter (`Camera::FocusCamera`).
- **Zero-Manual-SDK CMake Linking** — locates `mujoco.dll` and headers from the installed Python `mujoco` package, auto-generates `mujoco.def` via [`generate_mujoco_def.py`](generate_mujoco_def.py) and `mujoco.lib` for MSVC, and fetches GLFW `3.4` + Dear ImGui `v1.91.8` automatically via `FetchContent`.

## Architecture

```mermaid
flowchart LR
    Main["FirstRobots.cpp"] --> Scene["Scene<br/>GLFW · OpenGL · ImGui"]
    Scene -->|60 Hz step callback| Actions["DroneAction<br/>missionGoToBox · ChangeDiraction"]
    Actions --> Drone["Drone<br/>hoverAt · ctrl 0..3"]
    Scene -->|camera update| Cam["Camera<br/>FocusCamera"]
    Drone --> MJ[("MuJoCo Engine<br/>cf2.xml + scene.xml")]
    Scene -->|heading ray + HUD| Render["mjvScene + Dear ImGui"]
```

## Project Structure

```text
FirstRobots/
├── FirstRobots.cpp              # Entry point, simulation loop & ImGui telemetry callback
├── FirstRobots.h
├── CMakeLists.txt               # MuJoCo discovery, MSVC .lib generation, GLFW & ImGui FetchContent
├── CMakePresets.json            # Ninja/MSVC x64 & x86 Debug/Release presets
├── generate_mujoco_def.py       # Extracts PE exports from mujoco.dll to build mujoco.lib
├── scene/
│   ├── Scene.h                  # Window, camera, input callbacks & MuJoCo render wrapper
│   └── Scene.cpp
├── include/
│   ├── drone/
│   │   ├── Drone.h              # Actuator controls (thrust, roll, pitch, yaw) & hover controller
│   │   └── DroneActions.h       # High-level missions & target tracking
│   └── scene/
│       └── Camera.h
├── controlle/
│   ├── Drone.cpp
│   ├── DroneActions.cpp
│   └── scene/Camera.cpp
└── models/
    └── bitcraze_crazyflie_2/    # Crazyflie 2 MJCF model, meshes & scene.xml with target obstacle
```

## Controls

| Input | Action |
|---|---|
| `Space` / **Pause** button | Pause or resume simulation |
| `Backspace` / **Reset** button | Reset MuJoCo state to initial pose |
| `Esc` | Close simulation window |
| Left-click + drag | Orbit camera (`Shift` for horizontal rotation) |
| Right-click + drag | Pan camera (`Shift` for horizontal pan) |
| Scroll wheel / Middle-click + drag | Zoom camera |
| **Speed** slider (`0.1`–`2.0`) | Adjust real-time simulation speed |
| **Target Z** slider (`0.1`–`3.0 m`) | Adjust target hover altitude |

## Getting Started

### Prerequisites

- **C++20 compiler** (MSVC via Visual Studio 2022 or MinGW-w64)
- **CMake 3.15+** and **Ninja** (or Visual Studio generator)
- **Python 3** with the official `mujoco` package installed:

```powershell
python -m pip install mujoco
```

### Build & Run (Windows)

Using the included CMake preset (from a Developer PowerShell for VS / CLion):

```powershell
cmake --preset x64-release
cmake --build out/build/x64-release
.\out\build\x64-release\FirstRobots.exe
```

Or with a standard out-of-source CMake build:

```powershell
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

> [!NOTE]
> Post-build steps automatically copy `mujoco.dll` and the `models/` directory next to `FirstRobots.exe`.

## Flight Control Mapping

| Control Index | Axis | Notes |
|---|---|---|
| `d->ctrl[0]` | Thrust | Hover equilibrium ≈ `0.26487`, climb `0.27`–`0.30` |
| `d->ctrl[1]` | Roll | Lateral tilt (`0.0` for level flight) |
| `d->ctrl[2]` | Pitch | Forward/backward tilt (`0.0` for level flight) |
| `d->ctrl[3]` | Yaw | Angular rate / torque around vertical Z axis |
