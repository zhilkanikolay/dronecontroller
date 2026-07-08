#include "Navigation.h"
#include <stdexcept>

void Navigation::add_waypoint(const Utils::GPSPosition& wp) {
    waypoints_.push_back(wp);
}

void Navigation::clear_waypoints() {
    waypoints_.clear();
    current_wp_idx_ = 0;
}

bool Navigation::has_waypoints() const {
    return !waypoints_.empty() && current_wp_idx_ < waypoints_.size();
}

Utils::GPSPosition Navigation::get_current_waypoint() const {
    if (!has_waypoints()) {
        throw std::runtime_error("No waypoints available");
    }
    return waypoints_[current_wp_idx_];
}

bool Navigation::is_waypoint_reached(const Utils::GPSPosition& current_pos, double acceptance_radius_m) const {
    if (!has_waypoints()) return false;
    double dist = Utils::calculate_distance(current_pos, get_current_waypoint());
    return dist <= acceptance_radius_m;
}

void Navigation::advance_waypoint() {
    if (has_waypoints()) {
        current_wp_idx_++;
    }
}

size_t Navigation::get_current_waypoint_index() const {
    return current_wp_idx_;
}

size_t Navigation::get_total_waypoints() const {
    return waypoints_.size();
}
