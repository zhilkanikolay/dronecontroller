#pragma once

namespace Config {
    // Connection Settings
    const char* const CONNECTION_URL = "udpin://0.0.0.0:14540";

    // SITL Configuration
    const char* const SIM_VEHICLE_PATH = "/Users/mykolazhylka/dev/cpp/ardupilot/Tools/autotest/sim_vehicle.py";
    const char* const VEHICLE_TYPE = "ArduCopter";
    const char* const VEHICLE_FRAME = "quad";
    const char* const VEHICLE_DIR = "/Users/mykolazhylka/dev/cpp/ardupilot/ArduCopter";

    // Navigation Settings
    constexpr double HOVER_ALTITUDE_M = 2.0;
    constexpr double WAYPOINT_ACCEPTANCE_RADIUS_M = 3.0; // Accept waypoint within 3 meters

    // PID Gains for STABILIZE RC overrides (Outputs are relative to 1500 PWM)
    
    // Altitude PID (controls throttle channel 3)
    // Positive altitude error (setpoint > current) -> increase throttle (>1500)
    constexpr double ALT_KP = 80.0;
    constexpr double ALT_KI = 2.0;
    constexpr double ALT_KD = 15.0;
    constexpr double ALT_MIN = -250.0; // min throttle (1250 PWM)
    constexpr double ALT_MAX = 250.0;  // max throttle (1750 PWM)

    // Heading PID (controls yaw channel 4)
    // Positive heading error (bearing > heading) -> yaw right (>1500)
    constexpr double YAW_KP = 2.5;
    constexpr double YAW_KI = 0.05;
    constexpr double YAW_KD = 0.1;
    constexpr double YAW_MIN = -150.0; // yaw left (1350 PWM)
    constexpr double YAW_MAX = 150.0;  // yaw right (1650 PWM)

    // Speed/Distance PID (controls pitch channel 2)
    // Positive distance error -> pitch forward (lower PWM, e.g. <1500)
    // Therefore output should be negative for forward movement
    constexpr double PITCH_KP = -12.0;
    constexpr double PITCH_KI = -0.1;
    constexpr double PITCH_KD = -2.0;
    constexpr double PITCH_MIN = -120.0; // pitch nose-down (1380 PWM, forward speed)
    constexpr double PITCH_MAX = 120.0;  // pitch nose-up (1620 PWM, backward speed)
}
