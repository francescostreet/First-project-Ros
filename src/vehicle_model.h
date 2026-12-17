#pragma once

#include <cmath>

struct Pose2D {
    double x, y, yaw;
};

// Planar bicycle model, with the current input held over the preceding interval.
inline double advance(Pose2D& pose, double dt, double speed, double wheel_deg,
                      double steering_zero_deg, double steering_ratio) {
    const double alpha = (wheel_deg - steering_zero_deg) / steering_ratio * std::acos(-1.) / 180;
    const double omega = speed * std::tan(alpha) / 1.765;
    const double end = pose.yaw + omega * dt;
    if (std::abs(omega) > 0.01) {
        const double radius = speed / omega;
        pose.x += radius * (std::sin(end) - std::sin(pose.yaw));
        pose.y += radius * (std::cos(pose.yaw) - std::cos(end));
    } else {
        const double midpoint = pose.yaw + omega * dt / 2;
        pose.x += speed * dt * std::cos(midpoint);
        pose.y += speed * dt * std::sin(midpoint);
    }
    pose.yaw = end;
    return omega;
}
