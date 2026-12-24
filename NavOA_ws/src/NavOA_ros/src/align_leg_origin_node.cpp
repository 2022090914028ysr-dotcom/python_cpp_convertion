#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>

#include <string>

namespace {

class AlignLegOrigin {
 public:
  AlignLegOrigin(ros::NodeHandle& nh, ros::NodeHandle& private_nh) {
    double delay_s = 3.0;
    private_nh.param("delay_s", delay_s, delay_s);
    private_nh.param("set_pose_topic", set_pose_topic_, std::string("/fusion_estimator_node/set_pose"));
    private_nh.param("leg_topic", leg_topic_, std::string("SMX/Odom"));
    private_nh.param("rf2o_topic", rf2o_topic_, std::string("/odom_rf2o"));
    private_nh.param("dropout_timeout", dropout_timeout_, 1.0);
    pose_pub_ = nh.advertise<geometry_msgs::PoseWithCovarianceStamped>(set_pose_topic_, 1, true);
    rf2o_sub_ = nh.subscribe(rf2o_topic_, 50, &AlignLegOrigin::on_rf2o, this);
    leg_sub_ = nh.subscribe(leg_topic_, 50, &AlignLegOrigin::on_leg, this);
    startup_ = nh.createTimer(ros::Duration(delay_s), &AlignLegOrigin::on_startup, this, true);
    monitor_ = nh.createTimer(ros::Duration(0.2), &AlignLegOrigin::on_monitor, this);
  }

 private:
  void publish_pose(const geometry_msgs::Pose& pose) {
    geometry_msgs::PoseWithCovarianceStamped msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "odom";
    msg.pose.pose = pose;
    pose_pub_.publish(msg);
  }

  bool rf2o_fresh() const {
    if (!have_rf2o_) {
      return false;
    }
    return (ros::Time::now() - rf2o_stamp_).toSec() < dropout_timeout_;
  }

  void on_startup(const ros::TimerEvent&) {
    if (rf2o_fresh()) {
      publish_pose(rf2o_pose_);
      ROS_INFO("Leg odometry aligned to rf2o pose at startup on %s", set_pose_topic_.c_str());
      return;
    }
    geometry_msgs::Pose identity;
    identity.orientation.w = 1.0;
    publish_pose(identity);
    ROS_WARN("rf2o pose unavailable/stale at startup — zeroing leg to identity");
  }

  void on_rf2o(const nav_msgs::Odometry::ConstPtr& msg) {
    rf2o_pose_ = msg->pose.pose;
    rf2o_stamp_ = ros::Time::now();
    have_rf2o_ = true;
  }

  void on_leg(const nav_msgs::Odometry::ConstPtr&) {
    const ros::Time now = ros::Time::now();
    if (have_leg_ && leg_dropped_) {
      if (have_rf2o_ && rf2o_fresh()) {
        publish_pose(rf2o_pose_);
        ROS_INFO("Leg odometry reconnected — re-aligning to rf2o pose");
      } else {
        ROS_WARN("Leg reconnected but rf2o pose is unavailable/stale — skipping re-align");
      }
      leg_dropped_ = false;
    }
    last_leg_time_ = now;
    have_leg_ = true;
  }

  void on_monitor(const ros::TimerEvent&) {
    if (!have_leg_ || leg_dropped_) {
      return;
    }
    const double gap = (ros::Time::now() - last_leg_time_).toSec();
    if (gap > dropout_timeout_) {
      leg_dropped_ = true;
    }
  }

  ros::Publisher pose_pub_;
  ros::Subscriber rf2o_sub_;
  ros::Subscriber leg_sub_;
  ros::Timer startup_;
  ros::Timer monitor_;
  std::string set_pose_topic_;
  std::string leg_topic_;
  std::string rf2o_topic_;
  double dropout_timeout_ = 1.0;
  geometry_msgs::Pose rf2o_pose_;
  ros::Time rf2o_stamp_;
  ros::Time last_leg_time_;
  bool have_rf2o_ = false;
  bool have_leg_ = false;
  bool leg_dropped_ = false;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "align_leg_origin");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  AlignLegOrigin node(nh, private_nh);
  ros::spin();
  return 0;
}
