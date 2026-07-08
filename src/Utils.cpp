#include "Utils.h"

namespace Utils {
    double calculate_distance(const GPSPosition& pos1, const GPSPosition& pos2) {
        double dLat = (pos2.latitude_deg - pos1.latitude_deg) * DEG_TO_RAD;
        double dLon = (pos2.longitude_deg - pos1.longitude_deg) * DEG_TO_RAD;
        double lat1 = pos1.latitude_deg * DEG_TO_RAD;
        double lat2 = pos2.latitude_deg * DEG_TO_RAD;

        double a = std::sin(dLat / 2.0) * std::sin(dLat / 2.0) +
                   std::sin(dLon / 2.0) * std::sin(dLon / 2.0) * std::cos(lat1) * std::cos(lat2);
        double c = 2.0 * std::atan2(std::sqrt(a), std::sqrt(1.0 - a));
        return EARTH_RADIUS_M * c;
    }

    double calculate_bearing(const GPSPosition& pos1, const GPSPosition& pos2) {
        double lat1 = pos1.latitude_deg * DEG_TO_RAD;
        double lat2 = pos2.latitude_deg * DEG_TO_RAD;
        double dLon = (pos2.longitude_deg - pos1.longitude_deg) * DEG_TO_RAD;

        double y = std::sin(dLon) * std::cos(lat2);
        double x = std::cos(lat1) * std::sin(lat2) -
                   std::sin(lat1) * std::cos(lat2) * std::cos(dLon);
        double bearing = std::atan2(y, x) * RAD_TO_DEG;
        if (bearing < 0) {
            bearing += 360.0;
        }
        return bearing;
    }

    GPSPosition add_offset(const GPSPosition& pos, double north_offset_m, double east_offset_m) {
        GPSPosition new_pos;
        new_pos.latitude_deg = pos.latitude_deg + (north_offset_m / 111111.0);
        new_pos.longitude_deg = pos.longitude_deg + (east_offset_m / (111111.0 * std::cos(pos.latitude_deg * DEG_TO_RAD)));
        new_pos.absolute_altitude_m = pos.absolute_altitude_m;
        return new_pos;
    }
}
