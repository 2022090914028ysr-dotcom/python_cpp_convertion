/*
Thin ROS adapter around navoa::core::Controller. GPL-3.0-or-later.

Compile only. Do not start this process against the production ROS master,
and do not remap its velocity topic onto /cmd_vel_tem or /cmd_vel.

/NavOA_plan is this cycle's last-round optimized trajectory.
/dune_point_markers and /nrmp_point_markers use that same round's points.
Reference /NavOA_ref_state stays the reference trajectory.
The dynamic_reconfigure service is ~set_parameters on the private node handle.
*/
#include "navoa_config.hpp"
#include "navoa_core.hpp"
#include "navoa_planner.hpp"

#include <NavOA_ros/RefSpeedConfig.h>
#include <dynamic_reconfigure/server.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int32MultiArray.h>
#include <tf/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <array>
#include <boost/bind.hpp>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_pi(double angle) {
    const double turn = 2.0 * kPi;
    double wrapped = std::fmod(angle + kPi, turn);
    if (wrapped < 0.0) wrapped += turn;
    return wrapped - kPi;
}

navoa::config::PlanConfig load_plan(ros::NodeHandle& private_node) {
    navoa::config::Overlay overlay;
    overlay.config_file = private_node.param<std::string>("config_file", "");
    if (private_node.hasParam("ref_speed")) {
        overlay.has_ref_speed = true;
        private_node.getParam("ref_speed", overlay.ref_speed);
    }
    overlay.use_rknn = private_node.param("use_rknn", false);
    overlay.dune_rknn = private_node.param<std::string>("dune_rknn", "");
    overlay.dune_checkpoint = private_node.param<std::string>("dune_checkpoint", "");
    overlay.rknn_target = private_node.param<std::string>("rknn_target", "");
    overlay.rknn_core = private_node.param<std::string>("rknn_core", "auto");
    const navoa::config::ResolveResult resolved = navoa::config::resolve_config_file(overlay);
    if (!resolved.ok) {
        ROS_FATAL("[NavOA] %s", resolved.error.c_str());
        throw std::runtime_error(resolved.error);
    }
    return resolved.plan;
}

navoa::planner::Config to_planner(const navoa::config::PlanConfig& plan) {
    navoa::planner::Config config;
    config.horizon = plan.horizon;
    config.dt = plan.dt;
    config.ref_speed = plan.ref_speed;
    config.interval = plan.interval;
    config.arrive_threshold = plan.arrive_threshold;
    config.close_threshold = plan.close_threshold;
    config.arrive_index_threshold = plan.arrive_index_threshold;
    config.ind_range = plan.ind_range;
    config.max_tracking_distance = plan.max_tracking_distance;
    config.loop = plan.loop;
    config.collision_threshold = plan.collision_threshold;
    config.pan.horizon = plan.horizon;
    config.pan.dt = static_cast<float>(plan.dt);
    config.pan.iter_num = plan.iter_num;
    config.pan.dune_max_num = plan.dune_max_num;
    config.pan.nrmp_max_num = plan.nrmp_max_num;
    config.pan.iter_threshold = static_cast<float>(plan.iter_threshold);
    config.pan.q_s = static_cast<float>(plan.q_s);
    config.pan.p_u = static_cast<float>(plan.p_u);
    config.pan.eta = static_cast<float>(plan.eta);
    config.pan.d_min = static_cast<float>(plan.d_min);
    config.pan.d_max = static_cast<float>(plan.d_max);
    config.pan.bk = plan.bk;
    config.pan.ro_obs = plan.ro_obs;
    config.pan.speed_bound[0] = plan.max_speed[0];
    config.pan.speed_bound[1] = plan.max_speed[1];
    config.pan.acce_bound[0] = plan.acce_bound[0];
    config.pan.acce_bound[1] = plan.acce_bound[1];
    config.pan.G = plan.G;
    config.pan.h = plan.h;
    config.pan.model_path = plan.model_path;
    return config;
}

class RosPlanner final : public navoa::core::PlanningBackend {
public:
    explicit RosPlanner(const navoa::planner::Config& config) : planner_(config) {}
    void reset() override { planner_.reset(); }
    void set_reference_speed(double speed) override { planner_.set_reference_speed(speed); }
    void update_initial_path_from_goal(const double start[3], const double goal[3]) override {
        planner_.update_initial_path_from_goal(start, goal);
    }
    void update_initial_path_from_waypoints(const std::vector<navoa::core::PathPoint>& waypoints) override {
        std::vector<std::array<double, 3>> points;
        points.reserve(waypoints.size());
        for (const auto& point : waypoints) points.push_back({point.x, point.y, point.yaw});
        planner_.update_initial_path_from_waypoints(points);
    }
    void set_initial_path(const std::vector<navoa::core::PathPoint>& path) override {
        std::vector<navoa::planner::Point> points;
        points.reserve(path.size());
        for (const auto& point : path) points.push_back({point.x, point.y, point.yaw, point.gear});
        planner_.set_initial_path(points);
    }
    bool has_path() const override { return !planner_.path_points().empty(); }
    std::vector<double> path_xy_yaw_gear() const override { return planner_.path_points(); }
    navoa::core::PlanResult forward(const double state[3], const navoa::core::Cloud& cloud) override {
        static int dbg_cloud = 0;
        if (dbg_cloud++ % 50 == 0) {
            fprintf(stderr, "[rosplan] cloud none=%d count=%d\n", cloud.none ? 1 : 0, cloud.count);
        }
        navoa::pan::Obstacle obstacle;
        if (!cloud.none && cloud.count > 0) {
            obstacle.kind = navoa::pan::ObstacleKind::Points;
            obstacle.point_count = cloud.count;
            obstacle.points = cloud.xy;
        }
        const auto result = planner_.forward(state, obstacle);
        navoa::core::PlanResult planned;
        planned.command_valid = result.command_valid;
        planned.arrive = result.arrive;
        planned.stop = result.stop;
        planned.v = result.v;
        planned.w = result.w;
        planned.ref_s = result.ref_s;
        planned.plan_ready = result.plan_ready;
        planned.opt_s = result.opt_s;
        planned.obstacles_present = result.obstacles_present;
        planned.dune_xy = result.dune_xy;
        planned.nrmp_xy = result.nrmp_xy;
        return planned;
    }

private:
    navoa::planner::Planner planner_;
};

class Node {
public:
    Node(ros::NodeHandle& node, ros::NodeHandle& private_node)
        : private_node_(private_node),
          node_(node),
          listener_(node),
          planner_(to_planner(load_plan(private_node))),
          control_(planner_, make_core(private_node, load_plan(private_node))) {
        map_frame_ = private_node.param<std::string>("map_frame", "odom");
        base_frame_ = private_node.param<std::string>("base_frame", "base_link");
        lidar_frame_ = private_node.param<std::string>("lidar_frame", "laser_frame");
        const std::string scan_range = private_node.param<std::string>("scan_range", "0.0, 5.0");
        const std::string scan_angles = private_node.param<std::string>("scan_angle_range", "-3.14 3.14");
        std::sscanf(scan_range.c_str(), "%lf%*[^0-9.-]%lf", &scan_range_min_, &scan_range_max_);
        std::sscanf(scan_angles.c_str(), "%lf%*[^0-9.-]%lf", &angle_min_, &angle_max_);
        downsample_ = std::max(1, private_node.param("scan_downsample", 1));
        use_depth_ = private_node.param("use_depth_obstacles", false);
        depth_timeout_ = private_node.param("depth_obstacle_timeout", 1.5);
        depth_topic_ = private_node.param<std::string>("depth_obstacle_topic", "/obstacle_points");
        rate_hz_ = private_node.param("control_rate", 50.0);
        button_topic_ = private_node.param<std::string>("goal_timeout_button_topic", "/app_controller/button");
        button_id_ = private_node.param("goal_timeout_button_id", 9);
        button_event_ = private_node.param("goal_timeout_button_event_type", 1);
        button_release_event_ = private_node.param("goal_timeout_button_release_event_type", 0);
        include_direction_ = private_node.param("include_initial_path_direction", false);
        const auto plan = load_plan(private_node);
        length_ = plan.length;
        width_ = plan.width;
        marker_z_ = private_node.param("marker_z", 1.0);
        marker_size_ = private_node.param("marker_size", 0.05);
        const std::string external_topic = private_node.param<std::string>("external_control_topic", "/external_cmd_vel");
        const std::string enable_topic =
            private_node.param<std::string>("external_control_enable_topic", "/external_control_enable");

        velocity_pub_ = node.advertise<geometry_msgs::Twist>("/NavOA_cmd_vel", 10);
        path_pub_ = node.advertise<nav_msgs::Path>("/NavOA_initial_path", 10);
        ref_pub_ = node.advertise<nav_msgs::Path>("/NavOA_ref_state", 10);
        plan_pub_ = node.advertise<nav_msgs::Path>("/NavOA_plan", 10);
        dune_pub_ = node.advertise<visualization_msgs::MarkerArray>("/dune_point_markers", 10);
        nrmp_pub_ = node.advertise<visualization_msgs::MarkerArray>("/nrmp_point_markers", 10);
        marker_pub_ = node.advertise<visualization_msgs::Marker>("/robot_marker", 10);
        speed_pub_ = node.advertise<std_msgs::Float32>("/NavOA/ref_speed", 1);
        button_pub_ = node.advertise<std_msgs::Int32MultiArray>(button_topic_, 1);
        external_sub_ = node.subscribe(external_topic, 10, &Node::external_cmd, this);
        enable_sub_ = node.subscribe(enable_topic, 10, &Node::external_enable, this);
        scan_sub_ = node.subscribe("/scan", 10, &Node::scan, this);
        path_sub_ = node.subscribe("/initial_path", 10, &Node::path, this);
        waypoint_sub_ = node.subscribe("/NavOA_waypoints", 10, &Node::waypoints, this);
        goal_sub_ = node.subscribe("/NavOA_goal", 10, &Node::goal, this);
        if (use_depth_) depth_sub_ = node.subscribe(depth_topic_, 1, &Node::depth, this);

        reconfigure_mutex_ = std::make_unique<boost::recursive_mutex>();
        reconfigure_ = std::make_unique<dynamic_reconfigure::Server<NavOA_ros::RefSpeedConfig>>(*reconfigure_mutex_, private_node_);
        dynamic_reconfigure::Server<NavOA_ros::RefSpeedConfig>::CallbackType callback =
            boost::bind(&Node::on_reconfigure, this, boost::placeholders::_1, boost::placeholders::_2);
        reconfigure_->setCallback(callback);
        std_msgs::Float32 speed;
        speed.data = static_cast<float>(applied_ref_speed_);
        speed_pub_.publish(speed);
    }

    void spin() {
        ros::Rate rate(rate_hz_ > 0.0 ? rate_hz_ : 10.0);
        while (ros::ok()) {
            ros::spinOnce();
            const ros::Time now = ros::Time::now();
            navoa::core::TickInput input;
            input.now_sec = now.toSec();
            input.depth_fresh = depth_fresh(now);
            tf::StampedTransform transform;
            try {
                listener_.lookupTransform(map_frame_, base_frame_, ros::Time(0), transform);
                input.state_tf_ok = true;
                input.x = transform.getOrigin().x();
                input.y = transform.getOrigin().y();
                input.yaw = tf::getYaw(transform.getRotation());
            } catch (const tf::TransformException&) {
                input.state_tf_ok = false;
            }
            const navoa::core::Decision decision = control_.tick(input);
            static std::string last_branch;
            if (decision.branch != last_branch) {
                fprintf(stderr, "[navoa] branch: %s v=%.3f w=%.3f\n",
                        decision.branch.c_str(), decision.linear_x, decision.angular_z);
                last_branch = decision.branch;
            }
            apply_button(decision.button);
            if (decision.include_initial_path) publish_path(now);
            if (decision.publish_plan) publish_plan(now, decision.opt_s);
            if (decision.publish_ref_state) publish_ref(now, decision.ref_s);
            if (decision.publish_point_markers) publish_point_markers(now, decision);
            if (decision.publish_robot_marker) publish_marker(now, decision);
            if (decision.publish) {
                geometry_msgs::Twist twist;
                twist.linear.x = decision.linear_x;
                twist.angular.z = decision.angular_z;
                /* Controller already replaces a non-finite command with zero.
                   This is the last check before the velocity topic. */
                if (!std::isfinite(twist.linear.x) || !std::isfinite(twist.angular.z)) {
                    twist.linear.x = 0.0;
                    twist.angular.z = 0.0;
                }
                velocity_pub_.publish(twist);
                rate.sleep();
            } else if (!input.state_tf_ok) {
                /* Production continues without sleeping, so callbacks still run. */
            } else {
                rate.sleep();
            }
        }
    }

private:
    static navoa::core::CoreConfig make_core(ros::NodeHandle& private_node, const navoa::config::PlanConfig& plan) {
        navoa::core::CoreConfig config;
        config.require_explicit_goal = private_node.param("require_explicit_goal", false);
        config.goal_tolerance = private_node.param("goal_tolerance", 0.20);
        config.external_timeout_sec = private_node.param("external_control_timeout", 1.0);
        config.heading_enabled = private_node.param("heading_align_enabled", true);
        config.heading_enter = std::fabs(private_node.param("heading_align_enter_angle", 1.0));
        config.heading_exit = std::fabs(private_node.param("heading_align_exit_angle", 0.25));
        config.heading_min_distance = std::max(0.0, private_node.param("heading_align_min_distance", 0.30));
        config.heading_kp = std::max(0.0, private_node.param("heading_align_kp", 1.2));
        config.heading_angular_speed = std::fabs(private_node.param("heading_align_angular_speed", 0.45));
        config.heading_angular_accel = std::max(0.0, private_node.param("heading_align_angular_accel", 2.0));
        config.return_to_previous_goal = private_node.param("return_to_previous_goal_enabled", true);
        config.return_timeout_sec = private_node.param("return_to_previous_goal_timeout", 5.0);
        config.goal_button_enabled = private_node.param("goal_timeout_button_enabled", false);
        config.refresh_initial_path = private_node.param("refresh_initial_path", false);
        config.include_initial_path_direction = private_node.param("include_initial_path_direction", false);
        config.use_depth_obstacles = private_node.param("use_depth_obstacles", false);
        config.ref_speed = plan.ref_speed;
        config.button_id = private_node.param("goal_timeout_button_id", 9);
        config.button_press_event = private_node.param("goal_timeout_button_event_type", 1);
        config.button_release_event = private_node.param("goal_timeout_button_release_event_type", 0);
        config.button_release_delay = private_node.param("goal_timeout_button_release_delay", 0.10);
        config.button_send_release = private_node.param("goal_timeout_button_send_release", true);
        config.robot_length = plan.length;
        config.robot_width = plan.width;
        config.marker_z = private_node.param("marker_z", 1.0);
        return config;
    }

    void on_reconfigure(NavOA_ros::RefSpeedConfig& config, uint32_t) {
        applied_ref_speed_ = config.ref_speed;
        planner_.set_reference_speed(config.ref_speed);
        std_msgs::Float32 message;
        message.data = static_cast<float>(config.ref_speed);
        speed_pub_.publish(message);
    }

    void external_cmd(const geometry_msgs::Twist::ConstPtr& message) {
        control_.on_external_cmd(message->linear.x, message->angular.z, ros::Time::now().toSec());
    }
    void external_enable(const std_msgs::Bool::ConstPtr& message) {
        control_.on_external_enable(message->data, ros::Time::now().toSec());
    }
    void goal(const geometry_msgs::PoseStamped::ConstPtr& message) {
        control_.on_goal(message->pose.position.x, message->pose.position.y, yaw_of(message->pose.orientation));
        apply_button(control_.take_button_command());
    }
    void path(const nav_msgs::Path::ConstPtr& message) {
        std::vector<navoa::core::PathPoint> points;
        double previous_yaw = 0.0;
        bool has_yaw = false;
        for (size_t i = 0; i < message->poses.size(); ++i) {
            const auto& position = message->poses[i].pose.position;
            double yaw = 0.0;
            if (include_direction_) {
                yaw = yaw_of(message->poses[i].pose.orientation);
            } else if (i + 1 < message->poses.size()) {
                const auto& next = message->poses[i + 1].pose.position;
                yaw = std::atan2(next.y - position.y, next.x - position.x);
                previous_yaw = yaw;
                has_yaw = true;
            } else if (has_yaw) {
                yaw = previous_yaw;
            }
            points.push_back({position.x, position.y, yaw, 1.0});
        }
        control_.on_path(points);
    }
    void waypoints(const nav_msgs::Path::ConstPtr& message) {
        std::vector<navoa::core::PathPoint> points;
        for (const auto& pose : message->poses) {
            points.push_back({pose.pose.position.x, pose.pose.position.y, yaw_of(pose.pose.orientation), 1.0});
        }
        control_.on_waypoints(points);
        apply_button(control_.take_button_command());
    }
    void scan(const sensor_msgs::LaserScan::ConstPtr& message) {
        static int scan_dbg = 0;
        if (scan_dbg < 10) {
            fprintf(stderr, "[navoa] scan cb #%d: has_state=%d ranges=%d\n",
                    scan_dbg, control_.has_robot_state(), static_cast<int>(message->ranges.size()));
            scan_dbg++;
        }
        if (!control_.has_robot_state()) {
            ROS_WARN_THROTTLE(2.0, "[navoa] scan dropped: no robot state yet");
            return;
        }
        const int count = static_cast<int>(message->ranges.size());
        if (count <= 0) {
            control_.on_scan_cloud(true, true, {});
            return;
        }
        std::vector<double> angles(static_cast<size_t>(count));
        const double span = message->angle_max - message->angle_min;
        for (int i = 0; i < count; ++i) {
            angles[static_cast<size_t>(i)] =
                message->angle_min + span * (count == 1 ? 0.0 : static_cast<double>(i) / (count - 1));
        }
        int kept = 0;
        for (int i = 0; i < count; ++i) {
            if (i % downsample_ != 0) continue;
            const float range = message->ranges[static_cast<size_t>(i)];
            const double angle = angles[static_cast<size_t>(i)];
            if (!(range >= scan_range_min_ && range <= scan_range_max_)) continue;
            if (!(angle > angle_min_ && angle < angle_max_)) continue;
            ++kept;
        }
        if (kept == 0) {
            ROS_WARN_THROTTLE(2.0, "[navoa] scan dropped: kept=0 (range %.2f..%.2f, angle %.2f..%.2f)",
                              scan_range_min_, scan_range_max_, angle_min_, angle_max_);
            control_.on_scan_cloud(true, true, {});
            return;
        }
        static int dbg_kept = 0;
        if (dbg_kept < 10) {
            fprintf(stderr,
                    "[navoa] kept=%d cfg_range=%.2f..%.2f cfg_angle=%.2f..%.2f "
                    "scan_range=%.2f..%.2f scan_angle=%.2f..%.2f\n",
                    kept, scan_range_min_, scan_range_max_, angle_min_, angle_max_,
                    message->range_min, message->range_max, message->angle_min,
                    message->angle_max);
            dbg_kept++;
        }
        std::vector<navoa::core::Xyz> raw;
        raw.reserve(static_cast<size_t>(kept));
        for (int i = 0; i < count; ++i) {
            if (i % downsample_ != 0) continue;
            const float range = message->ranges[static_cast<size_t>(i)];
            const double angle = angles[static_cast<size_t>(i)];
            if (!(range >= scan_range_min_ && range <= scan_range_max_)) continue;
            if (!(angle > angle_min_ && angle < angle_max_)) continue;
            raw.push_back(navoa::core::Xyz{static_cast<float>(range * std::cos(angle)),
                                           static_cast<float>(range * std::sin(angle)), 0.0f});
        }
        tf::StampedTransform transform;
        try {
            listener_.lookupTransform(map_frame_, lidar_frame_, ros::Time(0), transform);
        } catch (const tf::TransformException& e) {
            ROS_WARN_THROTTLE(2.0, "[navoa] scan dropped: TF %s -> %s failed: %s",
                              map_frame_.c_str(), lidar_frame_.c_str(), e.what());
            control_.on_scan_cloud(false, false, {});
            return;
        }
        /* Apply the full 3-D TF (full quaternion, not just 2-D yaw) so the lidar's
           roll (upside-down mounting) is preserved. The previous tf::getYaw() path
           dropped it and flipped NavOA's obstacle cloud front/back relative to TF. */
        const double quaternion[4] = {transform.getRotation().x(), transform.getRotation().y(),
                                      transform.getRotation().z(), transform.getRotation().w()};
        const double translation[3] = {transform.getOrigin().x(), transform.getOrigin().y(),
                                       transform.getOrigin().z()};
        const std::vector<navoa::core::Xyz> world =
            navoa::core::transform_points(raw, quaternion, translation);
        navoa::core::Cloud cloud;
        cloud.none = false;
        cloud.count = kept;
        cloud.xy.resize(static_cast<size_t>(2 * kept));
        for (int i = 0; i < kept; ++i) {
            cloud.xy[static_cast<size_t>(i)] = world[static_cast<size_t>(i)].x;
            cloud.xy[static_cast<size_t>(kept + i)] = world[static_cast<size_t>(i)].y;
        }
        ROS_INFO_THROTTLE(2.0, "[navoa] scan ok: kept=%d points", kept);
        control_.on_scan_cloud(true, false, cloud);
    }
    void depth(const sensor_msgs::PointCloud2::ConstPtr& message) {
        const double now = ros::Time::now().toSec();
        const double stamp = message->header.stamp.toSec();
        if (!navoa::core::depth_message_current(now, stamp, depth_timeout_)) return;
        tf::StampedTransform transform;
        try {
            listener_.waitForTransform(map_frame_, message->header.frame_id, message->header.stamp, ros::Duration(0.2));
            listener_.lookupTransform(map_frame_, message->header.frame_id, message->header.stamp, transform);
        } catch (const tf::TransformException& exception) {
            ROS_WARN_THROTTLE(5.0, "[NavOA] Depth transform failed: %s", exception.what());
            return;
        }
        std::vector<navoa::core::Xyz> raw;
        try {
            sensor_msgs::PointCloud2ConstIterator<float> ix(*message, "x");
            sensor_msgs::PointCloud2ConstIterator<float> iy(*message, "y");
            sensor_msgs::PointCloud2ConstIterator<float> iz(*message, "z");
            for (; ix != ix.end(); ++ix, ++iy, ++iz) {
                if (!std::isfinite(*ix) || !std::isfinite(*iy) || !std::isfinite(*iz)) continue;
                raw.push_back({*ix, *iy, *iz});
            }
        } catch (const std::runtime_error&) {
            return;
        }
        const double quaternion[4] = {transform.getRotation().x(), transform.getRotation().y(),
                                      transform.getRotation().z(), transform.getRotation().w()};
        const double translation[3] = {transform.getOrigin().x(), transform.getOrigin().y(), transform.getOrigin().z()};
        const std::vector<navoa::core::Xyz> world = navoa::core::transform_points(raw, quaternion, translation);
        control_.on_depth_cloud(navoa::core::voxel_unique_xy(world, 0.05));
        depth_received_ = true;
        depth_stamp_ = message->header.stamp;
    }

    bool depth_fresh(const ros::Time& now) const {
        if (!use_depth_) return true;
        if (!depth_received_) return false;
        return navoa::core::depth_message_current(now.toSec(), depth_stamp_.toSec(), depth_timeout_);
    }
    void publish_ref(const ros::Time& now, const std::vector<float>& ref_s) {
        if (ref_s.size() < 3 || ref_s.size() % 3 != 0) return;
        const int count = static_cast<int>(ref_s.size() / 3);
        nav_msgs::Path path;
        path.header.stamp = now;
        path.header.frame_id = map_frame_;
        for (int i = 0; i < count; ++i) {
            geometry_msgs::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = ref_s[static_cast<size_t>(i)];
            pose.pose.position.y = ref_s[static_cast<size_t>(count + i)];
            const double yaw = ref_s[static_cast<size_t>(2 * count + i)];
            pose.pose.orientation.z = std::sin(yaw / 2.0);
            pose.pose.orientation.w = std::cos(yaw / 2.0);
            path.poses.push_back(pose);
        }
        ref_pub_.publish(path);
    }
    void publish_plan(const ros::Time& now, const std::vector<float>& opt_s) {
        if (opt_s.size() < 3 || opt_s.size() % 3 != 0) return;
        const int count = static_cast<int>(opt_s.size() / 3);
        nav_msgs::Path path;
        path.header.stamp = now;
        path.header.frame_id = map_frame_;
        path.header.seq = 0;
        for (int i = 0; i < count; ++i) {
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = map_frame_;
            pose.header.seq = static_cast<uint32_t>(i);
            pose.header.stamp = ros::Time();
            pose.pose.position.x = opt_s[static_cast<size_t>(i)];
            pose.pose.position.y = opt_s[static_cast<size_t>(count + i)];
            const double yaw = opt_s[static_cast<size_t>(2 * count + i)];
            pose.pose.orientation.z = std::sin(yaw / 2.0);
            pose.pose.orientation.w = std::cos(yaw / 2.0);
            path.poses.push_back(pose);
        }
        plan_pub_.publish(path);
    }
    void publish_point_markers(const ros::Time& now, const navoa::core::Decision& decision) {
        publish_obstacle_markers(dune_pub_, now, decision.dune_xy, 160.0 / 255.0, 32.0 / 255.0, 240.0 / 255.0);
        publish_obstacle_markers(nrmp_pub_, now, decision.nrmp_xy, 1.0, 128.0 / 255.0, 0.0);
    }
    void publish_obstacle_markers(ros::Publisher& publisher, const ros::Time& now, const std::vector<float>& xy,
                                  double red, double green, double blue) {
        visualization_msgs::MarkerArray array;
        if (xy.size() >= 2 && xy.size() % 2 == 0) {
            const int count = static_cast<int>(xy.size() / 2);
            array.markers.reserve(static_cast<size_t>(count));
            for (int index = 0; index < count; ++index) {
                visualization_msgs::Marker marker;
                marker.header.frame_id = map_frame_;
                marker.header.seq = 0;
                marker.header.stamp = now;
                marker.ns = "";
                marker.id = index;
                marker.type = visualization_msgs::Marker::CUBE;
                marker.action = visualization_msgs::Marker::ADD;
                marker.pose.position.x = xy[static_cast<size_t>(index)];
                marker.pose.position.y = xy[static_cast<size_t>(count + index)];
                marker.pose.position.z = 0.3;
                marker.scale.x = marker_size_;
                marker.scale.y = marker_size_;
                marker.scale.z = marker_size_;
                marker.color.a = 1.0;
                marker.color.r = static_cast<float>(red);
                marker.color.g = static_cast<float>(green);
                marker.color.b = static_cast<float>(blue);
                array.markers.push_back(marker);
            }
        }
        publisher.publish(array);
    }
    void publish_marker(const ros::Time& now, const navoa::core::Decision& decision) {
        const navoa::core::RobotMarker body =
            navoa::core::make_robot_marker(decision.marker_x, decision.marker_y, decision.marker_yaw, length_, width_, marker_z_);
        visualization_msgs::Marker marker;
        marker.header.stamp = now;
        marker.header.frame_id = map_frame_;
        marker.ns = "navoa";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::CUBE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = body.x;
        marker.pose.position.y = body.y;
        marker.pose.position.z = body.z;
        marker.pose.orientation.z = std::sin(body.yaw / 2.0);
        marker.pose.orientation.w = std::cos(body.yaw / 2.0);
        marker.scale.x = body.scale_x;
        marker.scale.y = body.scale_y;
        marker.scale.z = body.scale_z;
        marker.color.a = 1.0;
        marker.color.g = 1.0;
        marker_pub_.publish(marker);
    }
    void apply_button(const navoa::core::ButtonCommand& command) {
        if (!command.press && !command.cancel_release && !command.arm_release) return;
        if (command.cancel_release && button_timer_.isValid()) button_timer_.stop();
        if (command.press) publish_button(command.id, command.press_event);
        if (command.arm_release) {
            button_id_ = command.id;
            button_release_event_ = command.release_event;
            button_timer_ = node_.createTimer(ros::Duration(std::max(0.0, command.release_delay)), &Node::on_button_release,
                                              this, true);
        }
    }
    void on_button_release(const ros::TimerEvent&) { publish_button(button_id_, button_release_event_); }
    void publish_path(const ros::Time& now) {
        nav_msgs::Path path;
        path.header.stamp = now;
        path.header.frame_id = map_frame_;
        const std::vector<double> flat = planner_.path_xy_yaw_gear();
        for (size_t i = 0; i + 3 < flat.size(); i += 4) {
            geometry_msgs::PoseStamped pose;
            pose.header = path.header;
            pose.pose.position.x = flat[i];
            pose.pose.position.y = flat[i + 1];
            pose.pose.orientation.z = std::sin(flat[i + 2] / 2.0);
            pose.pose.orientation.w = std::cos(flat[i + 2] / 2.0);
            path.poses.push_back(pose);
        }
        path_pub_.publish(path);
    }
    void publish_button(int id, int event) {
        std_msgs::Int32MultiArray message;
        message.data = {id, event};
        button_pub_.publish(message);
    }
    static double yaw_of(const geometry_msgs::Quaternion& quaternion) {
        return wrap_pi(std::atan2(2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                                   1.0 - 2.0 * (quaternion.z * quaternion.z + quaternion.y * quaternion.y)));
    }

    ros::NodeHandle private_node_;
    ros::NodeHandle node_;
    tf::TransformListener listener_;
    RosPlanner planner_;
    navoa::core::Controller control_;
    std::unique_ptr<boost::recursive_mutex> reconfigure_mutex_;
    std::unique_ptr<dynamic_reconfigure::Server<NavOA_ros::RefSpeedConfig>> reconfigure_;
    ros::Publisher velocity_pub_;
    ros::Publisher path_pub_;
    ros::Publisher ref_pub_;
    ros::Publisher plan_pub_;
    ros::Publisher dune_pub_;
    ros::Publisher nrmp_pub_;
    ros::Publisher marker_pub_;
    ros::Publisher speed_pub_;
    ros::Publisher button_pub_;
    ros::Subscriber external_sub_;
    ros::Subscriber enable_sub_;
    ros::Subscriber scan_sub_;
    ros::Subscriber path_sub_;
    ros::Subscriber waypoint_sub_;
    ros::Subscriber goal_sub_;
    ros::Subscriber depth_sub_;
    ros::Timer button_timer_;
    std::string map_frame_;
    std::string base_frame_;
    std::string lidar_frame_;
    std::string depth_topic_;
    std::string button_topic_;
    int button_id_ = 9;
    int button_event_ = 1;
    int button_release_event_ = 0;
    bool include_direction_ = false;
    double length_ = 0.55;
    double width_ = 0.45;
    double marker_z_ = 1.0;
    double marker_size_ = 0.05;
    double applied_ref_speed_ = 0.0;
    double scan_range_min_ = 0.0;
    double scan_range_max_ = 5.0;
    double angle_min_ = -kPi;
    double angle_max_ = kPi;
    int downsample_ = 1;
    bool use_depth_ = false;
    double depth_timeout_ = 1.5;
    double rate_hz_ = 10.0;
    bool depth_received_ = false;
    ros::Time depth_stamp_;
};

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "NavOA_node");
    ros::NodeHandle node;
    ros::NodeHandle private_node("~");
    try {
        Node adapter(node, private_node);
        adapter.spin();
    } catch (const std::exception& exception) {
        ROS_FATAL("[NavOA] %s", exception.what());
        return 1;
    }
    return 0;
}
