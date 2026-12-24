#include "legacy_process_controller.h"

#include <geometry_msgs/TransformStamped.h>
#include <ros/ros.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

bool moved(const geometry_msgs::Transform& a, const geometry_msgs::Transform& b) {
  const double dx = std::fabs(a.translation.x - b.translation.x);
  const double dy = std::fabs(a.translation.y - b.translation.y);
  const double dz = std::fabs(a.translation.z - b.translation.z);
  const auto& aq = a.rotation;
  const auto& bq = b.rotation;
  const double dq = std::fabs(aq.x - bq.x) + std::fabs(aq.y - bq.y) + std::fabs(aq.z - bq.z) +
                    std::fabs(aq.w - bq.w);
  return dx > 0.02 || dy > 0.02 || dz > 0.02 || dq > 0.02;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "map_odom_freezer");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");
  std::string parent = "map";
  std::string child = "odom";
  std::string node_name = "/cartographer_node";
  double freeze_after = 30.0;
  double stability = 5.0;
  private_nh.param("parent_frame", parent, parent);
  private_nh.param("child_frame", child, child);
  private_nh.param("cartographer_node_name", node_name, node_name);
  private_nh.param("freeze_after_secs", freeze_after, freeze_after);
  private_nh.param("stability_secs", stability, stability);
  auto processes = make_legacy_process_controller(private_nh);
  ROS_INFO("[map_odom_freezer] 将在 %.1fs 后冻结 TF %s -> %s，随后关闭 %s", freeze_after,
           parent.c_str(), child.c_str(), node_name.c_str());

  tf2_ros::Buffer buffer(ros::Duration(10.0));
  tf2_ros::TransformListener listener(buffer);
  auto lookup_retry = [&](double timeout) {
    const double deadline = ros::WallTime::now().toSec() + timeout;
    std::string last_error;
    while (ros::ok() && ros::WallTime::now().toSec() < deadline) {
      try {
        return buffer.lookupTransform(parent, child, ros::Time(0), ros::Duration(0.5));
      } catch (const tf2::TransformException& ex) {
        last_error = ex.what();
        ros::Duration(0.1).sleep();
      }
    }
    if (!last_error.empty()) {
      throw std::runtime_error(last_error);
    }
    throw std::runtime_error("Timeout waiting for transform " + parent + " -> " + child);
  };

  geometry_msgs::TransformStamped trans;
  try {
    trans = lookup_retry(freeze_after + 10.0);
  } catch (const std::exception& ex) {
    ROS_ERROR("[map_odom_freezer] 初始未能获得 TF %s -> %s: %s", parent.c_str(), child.c_str(),
              ex.what());
    return 0;
  }
  (void)trans;

  const ros::Time freeze_start = ros::Time::now();
  while (ros::ok() && (ros::Time::now() - freeze_start).toSec() < freeze_after) {
    ros::Duration(0.1).sleep();
  }
  if (!ros::ok()) {
    return 0;
  }

  geometry_msgs::TransformStamped chosen;
  try {
    geometry_msgs::TransformStamped first = lookup_retry(2.0);
    ros::Time window_start = ros::Time::now();
    while (ros::ok() && (ros::Time::now() - window_start).toSec() < stability) {
      const geometry_msgs::TransformStamped current = lookup_retry(1.0);
      if (moved(current.transform, first.transform)) {
        first = current;
        window_start = ros::Time::now();
      }
      ros::Duration(0.05).sleep();
    }
    chosen = first;
  } catch (const std::exception& ex) {
    ROS_WARN("[map_odom_freezer] 稳定性检测失败，使用当前 TF: %s", ex.what());
    chosen = buffer.lookupTransform(parent, child, ros::Time(0), ros::Duration(0.5));
  }

  geometry_msgs::TransformStamped frozen;
  frozen.header.stamp = ros::Time::now();
  frozen.header.frame_id = chosen.header.frame_id;
  frozen.child_frame_id = chosen.child_frame_id;
  frozen.transform = chosen.transform;
  tf2_ros::StaticTransformBroadcaster broadcaster;
  broadcaster.sendTransform(frozen);
  ROS_INFO("[map_odom_freezer] 已发布静态 TF %s -> %s", parent.c_str(), child.c_str());
  ros::Duration(0.5).sleep();

  try {
    processes->kill_node(node_name);
    ROS_INFO("[map_odom_freezer] 已请求关闭节点 %s", node_name.c_str());
  } catch (const std::exception& ex) {
    ROS_WARN("Failed to kill node %s via rosnode: %s", node_name.c_str(), ex.what());
    ROS_WARN("[map_odom_freezer] 未能自动关闭 %s，请手动处理", node_name.c_str());
  }
  ROS_INFO("[map_odom_freezer] 完成，保持节点存活以维持 /tf_static 发布");
  ros::spin();
  return 0;
}
