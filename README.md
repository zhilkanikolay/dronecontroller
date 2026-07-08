# DroneController

DroneController is a C++20 end-to-end autopilot controller for ArduPilot SITL using MAVSDK.

It launches SITL, connects as a MAVSDK ground station, executes a mission state machine (arm, takeoff, waypoint navigation, manual RC override phase), then lands and exits.

## Features

- C++20 codebase with CMake build system
- MAVSDK integration for vehicle control
- Mission state machine orchestration in `FlightController`
- Waypoint navigation and helper geodesic utilities
- PID-based RC override control loop
- SITL subprocess lifecycle management with cleanup

## Repository Structure

- `CMakeLists.txt` - build configuration
- `src/main.cpp` - entry point
- `src/FlightController.cpp` / `src/FlightController.h` - mission orchestration and SITL management
- `src/Telemetry.cpp` / `src/Telemetry.h` - telemetry tracking
- `src/Navigation.cpp` / `src/Navigation.h` - waypoint management
- `src/PID.cpp` / `src/PID.h` - PID controller implementation
- `src/RCOverride.cpp` / `src/RCOverride.h` - MAVLink RC override handling
- `src/Utils.cpp` / `src/Utils.h` - navigation/math helpers
- `src/Config.h` - runtime and tuning constants
- `logs/` - SITL and runtime logs

## Prerequisites

- macOS or Linux
- CMake 3.10+
- C++20 compiler
- MAVSDK development package installed and discoverable by CMake
- ArduPilot repository available locally (for SITL)
- Python 3 for `sim_vehicle.py`

### Install MAVSDK (macOS/Homebrew)

```bash
brew install mavsdk
```

## Configuration

Before running, review paths and settings in `src/Config.h`:

- `SIM_VEHICLE_PATH`
- `VEHICLE_DIR`
- `CONNECTION_URL`
- waypoint and PID constants

The current defaults use absolute local paths, so they may need to be changed for another machine.

## Build

From the repository root:

```bash
cmake -S . -B build
cmake --build build -j
```

## Run

```bash
./build/drone_controller
```

The program prints mission progress to stdout and writes SITL logs to `logs/sitl.log`.

## Troubleshooting

- CMake cannot find MAVSDK:
  - verify MAVSDK is installed
  - re-run CMake configure after installation
- SITL does not start:
  - verify `SIM_VEHICLE_PATH` and `VEHICLE_DIR` in `src/Config.h`
  - confirm Python 3 is available in `PATH`
- MAVSDK connection timeout:
  - check that SITL output endpoint matches `CONNECTION_URL`
  - inspect `logs/sitl.log` for startup failures

## Notes

This project is currently tuned for local SITL development and testing. If you plan to run on another machine or CI, parameterize environment-specific paths in `src/Config.h`.
