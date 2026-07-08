#pragma once
#include <mavsdk/plugins/telemetry/telemetry.h>
#include <mutex>
#include <memory>
#include "Utils.h"

class TelemetryTracker {
public:
    explicit TelemetryTracker(std::shared_ptr<mavsdk::System> system);
    ~TelemetryTracker() = default;

    Utils::GPSPosition get_gps_position() const;
    double get_heading_deg() const;
    double get_relative_altitude_m() const;
    double get_ground_speed_m_s() const;
    bool is_armed() const;
    bool is_in_air() const;
    std::string get_flight_mode() const;
    bool is_position_ok() const;

private:
    mavsdk::Telemetry telemetry_;

    mutable std::mutex mutex_;
    Utils::GPSPosition gps_position_{0.0, 0.0, 0.0};
    double heading_deg_{0.0};
    double relative_altitude_m_{0.0};
    double ground_speed_m_s_{0.0};
    bool is_armed_{false};
    bool is_in_air_{false};
    std::string flight_mode_{"UNKNOWN"};
    bool is_global_position_ok_{false};
    bool is_home_position_ok_{false};
};
