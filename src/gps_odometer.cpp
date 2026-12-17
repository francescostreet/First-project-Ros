#include <nav_msgs/Odometry.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>
#include "gps_projection.h"

class GpsOdometer {
    ros::NodeHandle nh;
    ros::Subscriber gps_sub;
    ros::Publisher gps_pub;
    tf::TransformBroadcaster gps_odom_br;
    GpsProjection projection;
    double last_x = 0, last_y = 0, theta = 0;
    ros::Time last_time;
    bool have_stamp = false, have_position = false;

public:
    GpsOdometer() {
        gps_sub = nh.subscribe("/swiftnav/front/gps_pose", 50, &GpsOdometer::gpsCallback, this);
        gps_pub = nh.advertise<nav_msgs::Odometry>("/gps_odom", 50);
    }

    void gpsCallback(const sensor_msgs::NavSatFix::ConstPtr& msg) {
        const ros::Time now = msg->header.stamp;
        if (have_stamp && now <= last_time) return;
        last_time = now;
        have_stamp = true;

        double x, y;
        if (!projection.project(*msg, x, y)) {
            have_position = false;
            return;
        }
        // Hold the previous course on recovery or for sub-centimetre motion.
        if (have_position && std::hypot(x - last_x, y - last_y) >= 0.01)
            theta = std::atan2(y - last_y, x - last_x);
        last_x = x;
        last_y = y;
        have_position = true;

        tf::Quaternion q;
        q.setRPY(0, 0, theta);
        tf::Transform transform(q, tf::Vector3(x, y, 0));
        gps_odom_br.sendTransform(tf::StampedTransform(transform, now, "gps_odom", "gps_vehicle"));

        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "gps_odom";
        odom_msg.child_frame_id = "gps_vehicle";
        odom_msg.pose.pose.position.x = x;
        odom_msg.pose.pose.position.y = y;
        tf::quaternionTFToMsg(q, odom_msg.pose.pose.orientation);
        gps_pub.publish(odom_msg);
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "gps_odometer");
    GpsOdometer node;
    ros::spin();
    return 0;
}
