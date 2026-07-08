1. Project Structure

DroneController/

├── src/
│   ├── main.cpp
│   ├── FlightController.cpp
│   ├── Navigation.cpp
│   ├── RCOverride.cpp
│   ├── PID.cpp
│   ├── Telemetry.cpp
│   └── Utils.cpp
│
├── include/
│
├── tests/
│
├── config/
│
├── logs/
│
├── CMakeLists.txt
│
└── README.md


2. An educational project on professional architecture:
                DroneController

        +-------------------------+
        |        main.cpp         |
        +-----------+-------------+
                    |
      +-------------+--------------+
      |                            |
Telemetry                 FlightController
      |                            |
      |                    State Machine
      |                            |
Navigation <------ PID ---------- RC Override
      |
Waypoint Manager

3. A C++ project that can:
    - launch ArduPilot SITL;
    - connect via MAVLink;
    - receive GPS, heading, altitude, and speed;
    - take off automatically;
    - hover;
    - fly from point A to point B;
    - navigate in Stabilize mode using only RC_CHANNELS_OVERRIDE;
    - land;
    - function as a standalone controller on top of ArduPilot SITL. 