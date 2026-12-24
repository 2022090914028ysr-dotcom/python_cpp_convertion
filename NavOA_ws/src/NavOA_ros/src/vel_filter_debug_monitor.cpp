// Behavior matches scripts/vel_filter_debug_monitor.py.
// Launch sets the node name. The Python anonymous=True suffix applies only
// when the process is started without an explicit __name.

#include <ros/ros.h>
#include <std_msgs/String.h>

#include <string>

namespace {

void on_debug(const std_msgs::String::ConstPtr& msg) {
    ROS_INFO_THROTTLE(0.5, "[vel_filter_debug] %s", msg->data.c_str());
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "vel_filter_debug_monitor");
    ros::NodeHandle private_nh("~");
    std::string debug_topic = "/vel_filter/debug";
    private_nh.param("debug_topic", debug_topic, debug_topic);
    ros::NodeHandle nh;
    ros::Subscriber sub = nh.subscribe(debug_topic, 10, on_debug);
    ROS_INFO("vel_filter_debug_monitor listening on %s", debug_topic.c_str());
    ros::spin();
    return 0;
}
