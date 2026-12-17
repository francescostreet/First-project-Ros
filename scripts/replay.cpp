// Offline driver for the same C++ integration and course correction as odometer.
#include <cstdio>
#include "../src/course_tracker.h"

int main() {
    Pose2D raw{};
    CourseTracker tracker;
    if (std::scanf("%lf", &raw.yaw) != 1) return 1;
    double last = -1, time, x, y;
    int gps;
    while (std::scanf("%lf %d %lf %lf", &time, &gps, &x, &y) == 4) {
        if (gps) {
            tracker.gps(time, x, y);
            continue;
        }
        if (time <= last) return 2;
        advance(raw, last < 0 ? 0 : time - last, y / 3.6, x, 0., 32.);
        last = time;
        const Pose2D aided = tracker.update(time, raw);
        std::printf("%.12f %.12f %.12f %.12f %.12f\n",
                    raw.x, raw.y, aided.x, aided.y, aided.yaw);
    }
    return std::feof(stdin) ? 0 : 1;
}
