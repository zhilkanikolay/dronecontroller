# Implementation Plan: DroneController

This document describes the plan for implementing the C++ `DroneController` application which acts as a standalone flight controller communicating with ArduPilot SITL via MAVSDK C++.

---

## 1. Architectural Design & Class Structure

Consistent with `doc/technical_specifications/first_step.md`, the project will be structured into modular components:

```
DroneController/
├── src/
│   ├── main.cpp                 # Entry point, CLI parser, main state orchestrator
│   ├── FlightController.cpp     # Orchestrates states, manages SITL process, connects MAVSDK
│   ├── Telemetry.cpp            # Thread-safe telemetry tracker using MAVSDK subscriptions
│   ├── Navigation.cpp           # Waypoint manager (coordinates, distance/bearing calculation)
│   ├── PID.cpp                  # PID control loops for Yaw, Pitch, Throttle
│   ├── RCOverride.cpp           # Controls the vehicle in STABILIZE mode via RC channel override
│   └── Utils.cpp                # Geodesic helper utilities (Haversine distance, bearing)
├── include/
│   ├── FlightController.h
│   ├── Telemetry.h
│   ├── Navigation.h
│   ├── PID.h
│   ├── RCOverride.h
│   ├── Utils.h
│   └── Config.h                 # Simulation parameters, connection strings, and gains
├── CMakeLists.txt               # Build system (C++20, MAVSDK)
└── README.md
```

### Components Detailed Design

1. **`Utils`**
   - Implements `calculate_distance` using the Haversine formula (2D horizontal distance in meters).
   - Implements `calculate_bearing` to calculate the target bearing between two GPS coordinates in degrees (0 - 360).
   - Uses `GPSPosition` struct holding `latitude_deg`, `longitude_deg`, and `absolute_altitude_m`.

2. **`PID`**
   - Core PID implementation tracking proportional, integral, and derivative errors.
   - Outputs bounded outputs using clamp limits.
   - Resettable integral term when transitioning modes.

3. **`TelemetryTracker`**
   - Subscribes to MAVSDK telemetry hooks (`subscribe_position`, `subscribe_heading`, `subscribe_velocity_ned`, `subscribe_armed`, `subscribe_in_air`, `subscribe_flight_mode`).
   - Safeguards telemetry access using `std::mutex` for thread-safe polling from the synchronous main loop.

4. **`Navigation`**
   - Keeps a queue/list of `GPSPosition` target waypoints.
   - Checks if a waypoint has been reached using a tolerance radius (e.g., 2.0 meters).
   - Supports advancing to the next waypoint.

5. **`RCOverride`**
   - Wraps MAVSDK's `MavlinkPassthrough` plugin.
   - Sends `RC_CHANNELS_OVERRIDE` messages at regular intervals (~10Hz) to override pitch, roll, throttle, and yaw.
   - Support for resetting overrides by sending 0 or 65535 to hand back control to the autopilot/user.

6. **`FlightController`**
   - **Subprocess Management**: In the constructor, forks and executes ArduPilot SITL (`sim_vehicle.py` with `-v ArduCopter -f quad -N` to skip rebuilding and start instantly). Cleans up child processes upon exit by sending `SIGINT`/`SIGTERM` to the SITL process group.
   - **State Machine**: Orchestrates the mission synchronously through states:
     1. `STARTING_SITL`: Launches and waits for SITL boot (5-8 seconds).
     2. `CONNECTING`: Initializes `Mavsdk` (GroundStation) and discovers the autopilot system.
     3. `ARMING`: Ensures health checks are OK, then arms the drone.
     4. `TAKEOFF`: Commands automated takeoff to a hover altitude (e.g., 10m).
     5. `WAYPOINT_NAV_AUTO`: Navigates to the first few waypoints using standard MAVSDK actions.
     6. `WAYPOINT_NAV_RC_OVERRIDE`: Switches to `STABILIZE` flight mode. Executes a manual override navigation loop to the next set of waypoints using PID control:
        - **Yaw PID**: Controls yaw rate based on bearing error to face the target waypoint.
        - **Pitch PID**: Controls forward speed based on distance error to fly towards the waypoint.
        - **Throttle PID**: Controls throttle PWM to maintain the target altitude (e.g., 10 meters).
     7. `LANDING`: Returns to launch or lands at the current position.
     8. `FINISHED`: Disarms and exits.

---

## 2. Compilation & Dependencies

- **C++ Standard**: C++20 (required by MAVSDK v3).
- **Libraries**:
  - `MAVSDK::mavsdk` (Homebrew installation: `3.17.1`)
  - Standard headers: `<chrono>`, `<thread>`, `<vector>`, `<mutex>`, `<iostream>`, `<cmath>`, `<unistd.h>`, `<sys/types.h>`, `<sys/wait.h>`.

---

## 3. Verification & Validation Strategy

To verify our changes, we will:
1. Build the binary using CMake with the Apple Clang compiler.
2. Run an end-to-end integration test of the entire sequence:
   - Run our compiled `drone_controller` executable.
   - It will launch ArduPilot SITL internally.
   - The drone will take off, fly to target waypoints (verifying both the automatic MAVSDK flight modes and our manual RC override PID navigation controller), and then land safely.
   - Our test will verify each state change and ensure the drone reaches its coordinates within a tolerance of 2-3 meters.
