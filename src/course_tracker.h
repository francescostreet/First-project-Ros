#pragma once

#include <deque>
#include "vehicle_model.h"

// Estimate a heading correction from matching GPS and vehicle displacement intervals.
// Only rotate future vehicle increments. Never replace position with a GPS fix.
class CourseTracker {
    struct Sample { double time, x, y; };
    std::deque<Sample> history, pending;
    Sample anchor_gps{}, anchor_raw{};
    bool anchored = false;
    double last_fix = -1, correction = 0;
    Pose2D aided{};

    void match() {
        while (!pending.empty() && !history.empty() && pending.front().time <= history.back().time) {
            const Sample fix = pending.front();
            pending.pop_front();
            if (fix.time < history.front().time) continue;
            while (history.size() > 1 && history[1].time <= fix.time) history.pop_front();
            Sample raw = history.front();
            if (raw.time < fix.time) {
                const Sample& next = history[1];
                const double fraction = (fix.time - raw.time) / (next.time - raw.time);
                raw.x += fraction * (next.x - raw.x);
                raw.y += fraction * (next.y - raw.y);
            }

            // Reset the course baseline across missing 10 Hz fixes, retaining heading.
            if (fix.time - last_fix > 0.18) anchored = false;
            last_fix = fix.time;
            if (anchored) {
                const double gx = fix.x - anchor_gps.x, gy = fix.y - anchor_gps.y;
                const double dx = raw.x - anchor_raw.x, dy = raw.y - anchor_raw.y;
                if (std::hypot(gx, gy) < 1.0 || std::hypot(dx, dy) < 1.0) continue;
                correction = std::atan2(gy, gx) - std::atan2(dy, dx);
            }
            anchor_gps = fix;
            anchor_raw = raw;
            anchored = true;
        }
    }

public:
    void gps(double time, double east, double north) {
        if (!std::isfinite(time) || !std::isfinite(east) || !std::isfinite(north)
            || time <= last_fix || (!pending.empty() && time <= pending.back().time)) return;
        pending.push_back({time, east, north});
        if (pending.size() > 20) pending.pop_front();
        match();
    }

    Pose2D update(double time, const Pose2D& raw) {
        if (!history.empty()) {
            const double dx = raw.x - history.back().x, dy = raw.y - history.back().y;
            aided.x += std::cos(correction) * dx - std::sin(correction) * dy;
            aided.y += std::sin(correction) * dx + std::cos(correction) * dy;
        }
        history.push_back({time, raw.x, raw.y});
        if (history.size() > 40) history.pop_front();
        match();
        aided.yaw = raw.yaw + correction;
        return aided;
    }
};
