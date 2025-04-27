// node to get the time of when the car switches from one sector to another

#include <ros/ros.h>
#include <sensor_msgs/NavSatFix.h>
#include <sstream>
#include <std_msgs/Time.h>

class GetTimes {

    private:
    ros::NodeHandle n;
    ros::Subscriber sub;
    ros::Publisher pub;
    ros::Subscriber sub2;

    int sector= -1;
    double prev_lat= 0;

    public:

    GetTimes() {

        sub= n.subscribe("/swiftnav/front/gps_pose", 50, &GetTimes::callback, this);
        pub= n.advertise<std_msgs::Time>("getter", 1);
        sub2= n.subscribe("/getter", 50, &GetTimes::getcb, this);
    }

    void getcb (const std_msgs::Time &time_msg) {

        ROS_INFO("Time: %f", time_msg.data.toSec());

    }

    void callback(const sensor_msgs::NavSatFix::ConstPtr &msg) {

        double lat= msg->latitude;
        double lon= msg->longitude;
    
        if ((lat >= 45.630124 && prev_lat <= 45.630124)  || (lat >= 45.623551 && prev_lat <= 45.623551) || (lat >= 45.616376 && prev_lat <= 45.616376))
        {
            sector+= 1;
            ROS_INFO("Time istant of end of sector %d is at lon: %lf\n", sector, lon);

            // publish time
            std_msgs::Time time_msg;
            time_msg.data = msg->header.stamp;
            pub.publish(time_msg);

            // print time
            getcb(time_msg);
            
        }
        prev_lat= lat;
    }
};

int main(int argc, char **argv){

	ros::init(argc, argv, "get_times"); 
	GetTimes node;
    ros::spin();

return 0;
}