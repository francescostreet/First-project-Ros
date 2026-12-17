#pragma once

#include <cmath>
#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>

// Both GPS consumers use the same local tangent plane and outage convention.
class GpsProjection {
    struct Point { double x, y, z; };
    double latr, lonr;
    Point reference;

    static Point toECEF(double lat, double lon, double alt) {
        const double a = 6378137.0, b = 6356752.0;
        const double e_sq = 1.0 - (b * b) / (a * a);
        const double N = a / std::sqrt(1 - e_sq * std::pow(std::sin(lat), 2));
        return {(N + alt) * std::cos(lat) * std::cos(lon),
                (N + alt) * std::cos(lat) * std::sin(lon),
                (N * (1 - e_sq) + alt) * std::sin(lat)};
    }

public:
    GpsProjection() {
        ros::NodeHandle params("~");
        double alt;
        params.param("lat_r", latr, 45.618932386592405);
        params.param("lon_r", lonr, 9.281178887031235);
        params.param("alt_r", alt, 229.04906147731415);
        latr *= M_PI / 180;
        lonr *= M_PI / 180;
        reference = toECEF(latr, lonr, alt);
    }

    bool project(const sensor_msgs::NavSatFix& fix, double& east, double& north) const {
        if (fix.status.status < 0 || fix.longitude == 0 || !std::isfinite(fix.altitude)
            || !(std::abs(fix.latitude) <= 90 && std::abs(fix.longitude) <= 180))
            return false;

        Point p = toECEF(fix.latitude * M_PI / 180, fix.longitude * M_PI / 180, fix.altitude);
        const double dx = p.x - reference.x, dy = p.y - reference.y, dz = p.z - reference.z;
        east = -std::sin(lonr) * dx + std::cos(lonr) * dy;
        north = -std::sin(latr) * (std::cos(lonr) * dx + std::sin(lonr) * dy)
                + std::cos(latr) * dz;
        return std::isfinite(east) && std::isfinite(north);
    }
};
