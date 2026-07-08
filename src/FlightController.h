#pragma once
#include <memory>
#include <sys/types.h>
#include "Navigation.h"
#include "PID.h"

namespace mavsdk {
class Mavsdk;
class System;
class Action;
}

class TelemetryTracker;
class RCOverride;

enum class FlightState {
    STARTING_SITL,
    CONNECTING,
    ARMING,
    TAKEOFF,
    WAYPOINT_NAV_AUTO,
    WAYPOINT_NAV_RC_OVERRIDE,
    LANDING,
    DISARMING,
    FINISHED
};

class FlightController {
public:
    FlightController();
    ~FlightController();

    void run();

private:
    void start_sitl();
    void stop_sitl();
    bool connect_mavsdk();
    bool arm_vehicle();
    bool takeoff_vehicle();
    void run_waypoint_nav_auto();
    void run_waypoint_nav_rc_override();
    bool land_vehicle();

    // Subprocess and communication variables
    pid_t sitl_pid_{-1};
    std::unique_ptr<mavsdk::Mavsdk> mavsdk_;
    std::shared_ptr<mavsdk::System> system_;
    std::unique_ptr<mavsdk::Action> action_;
    std::unique_ptr<TelemetryTracker> telemetry_tracker_;
    std::unique_ptr<RCOverride> rc_override_;

    // Navigation and control systems
    Navigation nav_;
    PID pid_alt_;
    PID pid_yaw_;
    PID pid_pitch_;

    FlightState state_{FlightState::STARTING_SITL};
};
