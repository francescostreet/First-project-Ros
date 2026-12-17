#include <boost/bind/bind.hpp>
#include <geometry_msgs/PointStamped.h>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>
#include "first_project/sector_times.h"
#include "gps_projection.h"

class SectorTimes {
    ros::NodeHandle nh;
    ros::Publisher sector_pub;
    message_filters::Subscriber<geometry_msgs::PointStamped> speed_sub;
    message_filters::Subscriber<sensor_msgs::NavSatFix> gps_sub;
    typedef message_filters::sync_policies::ApproximateTime<
        geometry_msgs::PointStamped, sensor_msgs::NavSatFix> SyncPolicy;
    message_filters::Synchronizer<SyncPolicy> sync;
    GpsProjection projection;

    double starts[3];
    int current_sector = 0;
    double distance = 0, prev_x = 0, prev_y = 0;
    ros::Time prev_time;

public:
    SectorTimes()
        : speed_sub(nh, "/speedsteer", 50),
          gps_sub(nh, "/swiftnav/front/gps_pose", 50),
          sync(SyncPolicy(12), speed_sub, gps_sub) {
        ros::NodeHandle params("~");
        params.param("start_time", starts[0], 1574431772.153121948);
        params.param("sector1_end", starts[1], 1574431910.043894);
        params.param("sector2_end", starts[2], 1574432019.849450);
        if (!(starts[0] < starts[1] && starts[1] < starts[2])) {
            ROS_FATAL("Expected start_time < sector1_end < sector2_end");
            ros::shutdown();
            return;
        }
        sector_pub = nh.advertise<first_project::sector_times>("/sector_times", 50);
        using namespace boost::placeholders;
        sync.registerCallback(boost::bind(&SectorTimes::Callback, this, _1, _2));
    }

    // Speed provides a synchronization stamp only. Distance comes from front GPS.
    void Callback(const geometry_msgs::PointStamped::ConstPtr&,
                  const sensor_msgs::NavSatFix::ConstPtr& gps_msg) {
        const ros::Time stamp = gps_msg->header.stamp;
        const double t = stamp.toSec();
        double x, y;
        if (t < starts[0] || (current_sector && stamp <= prev_time)
            || !projection.project(*gps_msg, x, y)) return;

        const int sector = t <= starts[1] ? 1 : (t <= starts[2] ? 2 : 3);
        if (sector != current_sector) distance = 0;
        // Credit each segment to its ending fix, including chords across outages.
        if (current_sector) distance += std::hypot(x - prev_x, y - prev_y);
        current_sector = sector;
        prev_x = x;
        prev_y = y;
        prev_time = stamp;

        const double elapsed = t - starts[sector - 1];
        if (elapsed <= 0) return;
        first_project::sector_times msg;
        msg.current_sector = sector;
        msg.current_sector_time = elapsed;
        msg.current_sector_mean_speed = distance / elapsed;
        sector_pub.publish(msg);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "sector_times");
    SectorTimes st;
    ros::spin();
    return 0;
}
