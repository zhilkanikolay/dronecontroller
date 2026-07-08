#pragma once
#include <vector>
#include "Utils.h"

class Navigation {
public:
    Navigation() = default;
    ~Navigation() = default;

    void add_waypoint(const Utils::GPSPosition& wp);
    void clear_waypoints();

    bool has_waypoints() const;
    Utils::GPSPosition get_current_waypoint() const;
    bool is_waypoint_reached(const Utils::GPSPosition& current_pos, double acceptance_radius_m) const;
    void advance_waypoint();
    size_t get_current_waypoint_index() const;
    size_t get_total_waypoints() const;

private:
    std::vector<Utils::GPSPosition> waypoints_;
    size_t current_wp_idx_{0};
};
