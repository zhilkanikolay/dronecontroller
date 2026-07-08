#pragma once
#include <cmath>

namespace Utils {
    constexpr double EARTH_RADIUS_M = 6371000.0;
    constexpr double DEG_TO_RAD = M_PI / 180.0;
    constexpr double RAD_TO_DEG = 180.0 / M_PI;

    struct GPSPosition {
        double latitude_deg{0.0};
        double longitude_deg{0.0};
        double absolute_altitude_m{0.0};
    };

    double calculate_distance(const GPSPosition& pos1, const GPSPosition& pos2);
    double calculate_bearing(const GPSPosition& pos1, const GPSPosition& pos2);
    GPSPosition add_offset(const GPSPosition& pos, double north_offset_m, double east_offset_m);
}
