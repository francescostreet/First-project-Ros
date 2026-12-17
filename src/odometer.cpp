#include <cmath>
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <tf/transform_broadcaster.h>
#include <tf/transform_datatypes.h>

#include "course_tracker.h"

class PubSubNode {
    ros::NodeHandle nh_;
    ros::Subscriber odometer_sub, gps_sub;
    tf::TransformBroadcaster odometer_br;
    ros::Publisher odometer_pub, course_pub;

    double steering_ratio;
    double steering_zero_deg;
    Pose2D raw{};
    CourseTracker tracker;
    ros::Time last_time;
    bool initialized = false;

public:
    PubSubNode() {
        ros::NodeHandle params("~");
        params.param("initial_yaw", raw.yaw, 1.479325097372);
        params.param("steering_zero_deg", steering_zero_deg, 0.0);
        params.param("steering_ratio", steering_ratio, 32.0);
        if (!std::isfinite(steering_ratio) || steering_ratio <= 0 ||
            !std::isfinite(steering_zero_deg) || !std::isfinite(raw.yaw)) {
            ROS_FATAL("Expected finite steering and yaw parameters and a positive steering_ratio");
            ros::shutdown();
            return;
        }
        odometer_sub = nh_.subscribe("/speedsteer", 1000, &PubSubNode::odometerCallback, this);
        odometer_pub = nh_.advertise<nav_msgs::Odometry>("/odom", 1000);
        gps_sub = nh_.subscribe("/gps_odom", 50, &PubSubNode::gpsCallback, this);
        course_pub = nh_.advertise<nav_msgs::Odometry>("/course_odom", 100);
    }

    void gpsCallback(const nav_msgs::Odometry::ConstPtr& msg) {
        const auto& p = msg->pose.pose.position;
        tracker.gps(msg->header.stamp.toSec(), p.x, p.y);
    }

    void odometerCallback(const geometry_msgs::PointStamped::ConstPtr& msg) {
        const ros::Time now = msg->header.stamp;
        if ((initialized && now <= last_time) || !std::isfinite(msg->point.x)
            || !std::isfinite(msg->point.y)) return;

        const double dt = initialized ? (now - last_time).toSec() : 0.0;
        last_time = now;
        initialized = true;

        const double speed = msg->point.y / 3.6;
        const double omega = advance(raw, dt, speed, msg->point.x, steering_zero_deg, steering_ratio);
        const Pose2D aided = tracker.update(now.toSec(), raw);
        publish(odometer_pub, "vehicle", raw, now, speed, omega);
        publish(course_pub, "course_vehicle", aided, now, speed, omega);
    }

    void publish(const ros::Publisher& pub, const char* child, const Pose2D& pose,
                 const ros::Time& now, double speed, double omega) {
        tf::Quaternion q;
        q.setRPY(0, 0, pose.yaw);
        tf::Transform transform(q, tf::Vector3(pose.x, pose.y, 0));
        odometer_br.sendTransform(tf::StampedTransform(transform, now, "odom", child));

        nav_msgs::Odometry odom_msg;
        odom_msg.header.stamp = now;
        odom_msg.header.frame_id = "odom";
        odom_msg.child_frame_id = child;
        odom_msg.pose.pose.position.x = pose.x;
        odom_msg.pose.pose.position.y = pose.y;
        tf::quaternionTFToMsg(q, odom_msg.pose.pose.orientation);
        odom_msg.twist.twist.linear.x = speed;
        odom_msg.twist.twist.angular.z = omega;
        pub.publish(odom_msg);
    }
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "odometer");
    PubSubNode node;
    ros::spin();
    return 0;
}
