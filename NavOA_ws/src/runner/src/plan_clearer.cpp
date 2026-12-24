// plan_clearer.cpp
//
// move_base keeps its last /move_base/GlobalPlanner/plan after a goal is
// cancelled or finishes, so RViz (and the app, via the bridge mirror) keep
// drawing the stale path. This node watches /move_base/status and, on the
// transition from "goal active" to "no goal active", publishes an empty
// nav_msgs/Path to clear the display.

#include <actionlib_msgs/GoalStatusArray.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>

namespace {

bool goal_in_flight(const actionlib_msgs::GoalStatusArray& statuses) {
    for (const actionlib_msgs::GoalStatus& status : statuses.status_list) {
        switch (status.status) {
            case actionlib_msgs::GoalStatus::PENDING:
            case actionlib_msgs::GoalStatus::ACTIVE:
            case actionlib_msgs::GoalStatus::PREEMPTING:
            case actionlib_msgs::GoalStatus::RECALLING:
                return true;
            default:
                break;
        }
    }
    return false;
}

class PlanClearer {
public:
    PlanClearer() {
        ros::NodeHandle private_node("~");
        std::string plan_topic = "/move_base/GlobalPlanner/plan";
        std::string status_topic = "/move_base/status";
        private_node.param("plan_topic", plan_topic, plan_topic);
        private_node.param("status_topic", status_topic, status_topic);

        plan_pub_ = node_.advertise<nav_msgs::Path>(plan_topic, 1);
        status_sub_ = node_.subscribe(status_topic, 10, &PlanClearer::on_status, this);
        ROS_INFO("[plan_clearer] watching %s, clearing %s on goal completion",
                 status_topic.c_str(), plan_topic.c_str());
    }

private:
    void on_status(const actionlib_msgs::GoalStatusArray::ConstPtr& msg) {
        if (goal_in_flight(*msg)) {
            was_active_ = true;
            return;
        }
        if (was_active_) {
            was_active_ = false;
            nav_msgs::Path empty;
            empty.header.frame_id = "map";
            empty.header.stamp = ros::Time::now();
            plan_pub_.publish(empty);
            ROS_DEBUG("[plan_clearer] published empty plan");
        }
    }

    ros::NodeHandle node_;
    ros::Publisher plan_pub_;
    ros::Subscriber status_sub_;
    bool was_active_ = false;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "plan_clearer");
    PlanClearer node;
    ros::spin();
    return 0;
}
