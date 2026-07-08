#include "Telemetry.h"
#include <cmath>
#include <iostream>

TelemetryTracker::TelemetryTracker(std::shared_ptr<mavsdk::System> system)
    : telemetry_(system) {

    telemetry_.subscribe_position([this](mavsdk::Telemetry::Position position) {
        std::lock_guard<std::mutex> lock(mutex_);
        gps_position_ = {position.latitude_deg, position.longitude_deg, position.absolute_altitude_m};
        relative_altitude_m_ = position.relative_altitude_m;
    });

    telemetry_.subscribe_heading([this](mavsdk::Telemetry::Heading heading) {
        std::lock_guard<std::mutex> lock(mutex_);
        heading_deg_ = heading.heading_deg;
    });

    telemetry_.subscribe_velocity_ned([this](mavsdk::Telemetry::VelocityNed velocity) {
        std::lock_guard<std::mutex> lock(mutex_);
        ground_speed_m_s_ = std::sqrt(velocity.north_m_s * velocity.north_m_s + velocity.east_m_s * velocity.east_m_s);
    });

    telemetry_.subscribe_armed([this](bool is_armed) {
        std::lock_guard<std::mutex> lock(mutex_);
        is_armed_ = is_armed;
    });

    telemetry_.subscribe_in_air([this](bool is_in_air) {
        std::lock_guard<std::mutex> lock(mutex_);
        is_in_air_ = is_in_air;
    });

    telemetry_.subscribe_flight_mode([this](mavsdk::Telemetry::FlightMode mode) {
        std::lock_guard<std::mutex> lock(mutex_);
        switch (mode) {
            case mavsdk::Telemetry::FlightMode::Unknown: flight_mode_ = "UNKNOWN"; break;
            case mavsdk::Telemetry::FlightMode::Ready: flight_mode_ = "READY"; break;
            case mavsdk::Telemetry::FlightMode::Takeoff: flight_mode_ = "TAKEOFF"; break;
            case mavsdk::Telemetry::FlightMode::Hold: flight_mode_ = "HOLD"; break;
            case mavsdk::Telemetry::FlightMode::Land: flight_mode_ = "LAND"; break;
            case mavsdk::Telemetry::FlightMode::ReturnToLaunch: flight_mode_ = "RTL"; break;
            case mavsdk::Telemetry::FlightMode::Stabilized: flight_mode_ = "STABILIZE"; break;
            case mavsdk::Telemetry::FlightMode::Offboard: flight_mode_ = "OFFBOARD"; break;
            default: flight_mode_ = "OTHER"; break;
        }
    });

    telemetry_.subscribe_health([this](mavsdk::Telemetry::Health health) {
        std::lock_guard<std::mutex> lock(mutex_);
        is_global_position_ok_ = health.is_global_position_ok;
        is_home_position_ok_ = health.is_home_position_ok;
    });
}

Utils::GPSPosition TelemetryTracker::get_gps_position() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return gps_position_;
}

double TelemetryTracker::get_heading_deg() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return heading_deg_;
}

double TelemetryTracker::get_relative_altitude_m() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return relative_altitude_m_;
}

double TelemetryTracker::get_ground_speed_m_s() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ground_speed_m_s_;
}

bool TelemetryTracker::is_armed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_armed_;
}

bool TelemetryTracker::is_in_air() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_in_air_;
}

std::string TelemetryTracker::get_flight_mode() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return flight_mode_;
}

bool TelemetryTracker::is_position_ok() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return is_global_position_ok_ && is_home_position_ok_;
}
