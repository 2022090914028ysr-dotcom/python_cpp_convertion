// ROS adapter for the accepted frontier_core and exploration_logic libraries.
// Topics, queues, latch flags, and parameter defaults follow
// scripts/exploration_node.py. /move_base_simple/goal is a PoseStamped
// publisher, not a move_base action client. Cancel uses an empty GoalID.

#include "marl_mapping/exploration_logic.hpp"

#include <actionlib_msgs/GoalID.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/String.h>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cmath>
#include <csignal>
#include <ctime>
#include <mutex>
#include <string>
#include <sys/stat.h>
#include <vector>

namespace {

class ExplorationNode {
public:
    ExplorationNode() : tf_listener_(tf_buffer_) {
        ros::NodeHandle nh;
        ros::NodeHandle private_nh("~");
        loadParams(private_nh);
        advertise(nh);
        subscribe(nh);
        if (logic_.params().save_data) makeDataDir();
        explore_timer_ = nh.createTimer(ros::Duration(std::max(0.0, idle_wait_)),
                                        &ExplorationNode::onExplore, this);
        if (logic_.params().progress_enabled) {
            progress_timer_ = nh.createTimer(ros::Duration(progress_period_),
                                            &ExplorationNode::onProgress, this);
        }
    }

    void run() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            logic_.begin_map_wait(ros::Time::now().toSec());
            executeLocked();
            updateCancelFlag();
        }
        ROS_INFO("[Explore] Waiting for map ...");
        while (ros::ok()) {
            bool ready = false;
            bool known = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                ready = logic_.map_wait_should_start(ros::Time::now().toSec());
                known = hasKnownCell();
            }
            if (ready) {
                if (!known) ROS_WARN("[Explore] Map wait timeout");
                break;
            }
            ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.5));
        }
        if (!ros::ok()) {
            saveMap();
            return;
        }

        {
            std::lock_guard<std::mutex> lock(mutex_);
            logic_.begin_nav_wait(ros::Time::now().toSec());
            executeLocked();
            updateCancelFlag();
        }
        ROS_INFO("[Explore] START -> %s", goal_topic_.c_str());
        ROS_INFO("[Explore] Waiting 3s for nav stack init...");
        const ros::Time ready =
            ros::Time::now() + ros::Duration(logic_.params().nav_stack_wait);
        while (ros::ok() && ros::Time::now() < ready) {
            ros::getGlobalCallbackQueue()->callAvailable(ros::WallDuration(0.05));
        }
        if (!ros::ok()) {
            saveMap();
            return;
        }
        {
            std::lock_guard<std::mutex> lock(mutex_);
            logic_.finish_nav_wait(ros::Time::now().toSec());
            executeLocked();
            updateCancelFlag();
        }
        ros::spin();
        saveMap();
    }

    void cancelIfActive() {
        if (cancel_on_shutdown_.exchange(false)) {
            cancel_pub_.publish(actionlib_msgs::GoalID());
            ROS_INFO("[Explore] Cancelled active move_base goal(s) via %s",
                     cancel_topic_.c_str());
        }
    }

private:
    void loadParams(ros::NodeHandle& nh) {
        exploration_logic::Params params;
        auto asDouble = [&nh](const std::string& name, double fallback) {
            XmlRpc::XmlRpcValue value;
            if (!nh.getParam(name, value)) return fallback;
            if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
                return static_cast<double>(static_cast<int>(value));
            }
            if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
                return static_cast<double>(value);
            }
            return fallback;
        };
        auto asInt = [&asDouble](const std::string& name, int fallback) {
            return static_cast<int>(std::lround(asDouble(name, static_cast<double>(fallback))));
        };
        auto asBool = [&nh](const std::string& name, bool fallback) {
            XmlRpc::XmlRpcValue value;
            if (!nh.getParam(name, value)) return fallback;
            if (value.getType() == XmlRpc::XmlRpcValue::TypeBoolean) {
                return static_cast<bool>(value);
            }
            if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
                return static_cast<int>(value) != 0;
            }
            return fallback;
        };
        map_frame_ = nh.param<std::string>("map_frame", "map");
        base_frame_ = nh.param<std::string>("base_frame", "base_link");
        map_topic_ = nh.param<std::string>("map_topic", "/map");
        odom_topic_ = nh.param<std::string>("odom_topic", "/odom_rf2o");
        goal_topic_ = nh.param<std::string>("goal_topic", "/move_base_simple/goal");
        cancel_topic_ = nh.param<std::string>("cancel_topic", "/move_base/cancel");
        plan_topic_ = nh.param<std::string>("plan_topic", "/move_base/GlobalPlanner/plan");
        costmap_topic_ =
            nh.param<std::string>("costmap_topic", "/move_base/global_costmap/costmap");
        clicked_topic_ = nh.param<std::string>("clicked_point_topic", "/clicked_point");
        progress_topic_ = nh.param<std::string>("progress_topic", "/exploration/progress");
        params.map_frame = map_frame_;
        params.goal_tolerance = asDouble("goal_tolerance", 0.3);
        params.goal_timeout = asDouble("goal_timeout", 60.0);
        idle_wait_ = asDouble("idle_wait", 1.0);
        params.post_reach_wait = asDouble("post_reach_wait", 2.5);
        params.plan_watch_enabled = asBool("plan_watch_enabled", true);
        params.max_steps = asInt("max_steps", 500);
        params.min_frontier_size = asInt("min_frontier_size", 5);
        params.exploration_method = nh.param<std::string>("exploration_method", "nearest");
        inflation_ = asInt("inflation_cells", 6);
        params.progress_enabled = asBool("progress_enabled", true);
        progress_period_ = std::max(0.5, asDouble("progress_update_interval", 5.0));
        params.progress_bar_width = std::max(10, asInt("progress_bar_width", 30));
        params.progress_eta_window = std::max(20.0, asDouble("progress_eta_window", 120.0));
        params.exploration_target_ratio =
            std::min(1.0, std::max(0.01, asDouble("exploration_target_ratio", 0.95)));
        vis_enabled_ = asBool("visualization", true);
        params.save_data = asBool("save_data", true);
        data_dir_ = expandUser(nh.param<std::string>("data_dir", "~/exploration_data"));
        pad_ = asInt("map_padding_cells", 0);
        params.local_radius = asInt("local_radius", 60);
        params.regional_explore = asBool("regional_explore", true);
        params.enable_loop_closure = asBool("enable_loop_closure", true);
        params.loop_closure_min_distance = asDouble("loop_closure_min_distance", 80.0);
        params.loop_closure_max_revisits = asInt("loop_closure_max_revisits", 5);
        params.loop_closure_trigger_delay = asDouble("loop_closure_trigger_delay", 20.0);
        params.frontier_update_interval = asDouble("frontier_update_interval", 5.0);
        params.goal_check_radius = asDouble("goal_check_radius", 30.0);
        params.enable_region_filter = asBool("enable_region_filter", false);
        region_radius_ = asDouble("region_default_radius", 3.0);
        params.region_shape_mode =
            nh.param<std::string>("region_shape_mode", "convex_hull");
        region_close_threshold_ = asDouble("region_close_threshold", 2.0);
        // Hardcoded in ExplorationNode.__init__, not ROS parameters.
        params.plan_empty_threshold = 3;
        params.max_frontier_resets = 3;
        params.snap_radius = 40;
        params.max_stuck_duration = 120.0;
        params.nav_stack_wait = 3.0;
        params.map_wait_timeout = 60.0;
        logic_ = exploration_logic::ExplorationLogic(params);
    }

    bool hasKnownCell() const {
        if (!have_classified_) return false;
        for (const auto cell : last_map_.explored) {
            if (cell > 0) return true;
        }
        return false;
    }

    void advertise(ros::NodeHandle& nh) {
        goal_pub_ = nh.advertise<geometry_msgs::PoseStamped>(goal_topic_, 1, false);
        cancel_pub_ = nh.advertise<actionlib_msgs::GoalID>(cancel_topic_, 1, false);
        progress_pub_ = nh.advertise<std_msgs::String>(progress_topic_, 1, true);
        frontier_pub_ =
            nh.advertise<visualization_msgs::MarkerArray>("/exploration/frontiers", 1, false);
        goal_marker_pub_ =
            nh.advertise<visualization_msgs::Marker>("/exploration/goal_marker", 1, false);
        region_pub_ =
            nh.advertise<visualization_msgs::Marker>("/exploration/region", 1, true);
        expanded_pub_ =
            nh.advertise<nav_msgs::OccupancyGrid>("/exploration/expanded_map", 1, true);
    }

    void subscribe(ros::NodeHandle& nh) {
        map_sub_ = nh.subscribe(map_topic_, 1, &ExplorationNode::onMap, this);
        odom_sub_ = nh.subscribe(odom_topic_, 1, &ExplorationNode::onOdom, this);
        plan_sub_ = nh.subscribe(plan_topic_, 1, &ExplorationNode::onPlan, this);
        costmap_sub_ = nh.subscribe(costmap_topic_, 1, &ExplorationNode::onCostmap, this);
        clicked_sub_ = nh.subscribe(clicked_topic_, 5, &ExplorationNode::onClicked, this);
    }

    void onMap(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::size_t count = static_cast<std::size_t>(msg->info.width) *
                                  static_cast<std::size_t>(msg->info.height);
        if (msg->data.size() != count) {
            ROS_ERROR(
                "[Explore] map data length %zu != %d x %d; keeping the previous map",
                msg->data.size(), msg->info.width, msg->info.height);
            return;
        }
        raw_.assign(msg->data.begin(), msg->data.end());
        raw_info_.width = msg->info.width;
        raw_info_.height = msg->info.height;
        raw_info_.resolution = msg->info.resolution;
        raw_info_.origin_x = msg->info.origin.position.x;
        raw_info_.origin_y = msg->info.origin.position.y;
        raw_info_.origin_z = msg->info.origin.position.z;
        raw_header_ = msg->header;
        have_raw_ = true;
        if (!rebuildLocked()) return;
        ROS_INFO_THROTTLE(30.0, "[Explore] Map: %dx%d res=%.3f origin=(%.1f,%.1f) %.1f%%",
                          last_map_.info.width, last_map_.info.height, last_map_.info.resolution,
                          last_map_.info.origin_x, last_map_.info.origin_y,
                          last_map_.explored_ratio * 100.0);
    }

    void onOdom(const nav_msgs::Odometry::ConstPtr& msg) {
        // Stored only. Goal decisions use the map->base_link TF, as in
        // _get_robot_pose_map. Odometry is not a fallback.
        std::lock_guard<std::mutex> lock(mutex_);
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        odom_seen_ = true;
    }

    void onPlan(const nav_msgs::Path::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        logic_.on_plan(static_cast<int>(msg->poses.size()));
        updateCancelFlag();
    }

    void onCostmap(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        const int width = msg->info.width;
        const int height = msg->info.height;
        if (msg->data.size() != static_cast<std::size_t>(width) * static_cast<std::size_t>(height)) {
            ROS_WARN_THROTTLE(10.0, "[Explore] costmap parse error: size mismatch");
            return;
        }
        cost_data_.assign(msg->data.begin(), msg->data.end());
        cost_width_ = width;
        cost_height_ = height;
        cost_res_ = msg->info.resolution;
        cost_origin_x_ = msg->info.origin.position.x;
        cost_origin_y_ = msg->info.origin.position.y;
        cost_frame_ = msg->header.frame_id;
        const auto& q = msg->info.origin.orientation;
        cost_yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                               1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        have_cost_ = true;
        if (have_raw_) rebuildLocked();
    }

    void onClicked(const geometry_msgs::PointStamped::ConstPtr& msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!logic_.params().enable_region_filter) return;
        double wx = msg->point.x;
        double wy = msg->point.y;
        if (!msg->header.frame_id.empty() && msg->header.frame_id != map_frame_) {
            try {
                const auto trans = tf_buffer_.lookupTransform(
                    map_frame_, msg->header.frame_id, msg->header.stamp, ros::Duration(1.0));
                // Translation only, matching _clicked_point_callback.
                wx += trans.transform.translation.x;
                wy += trans.transform.translation.y;
            } catch (const tf2::TransformException& error) {
                ROS_WARN("[Explore] TF error on clicked point: %s", error.what());
                return;
            }
        }
        region_points_.push_back(frontier_core::WorldPoint{wx, wy});
        ROS_INFO("[Explore] Region point #%zu added: world(%.2f, %.2f)",
                 region_points_.size(), wx, wy);
        if (have_raw_) rebuildLocked();
        publishRegionMarker();
    }

    void onExplore(const ros::TimerEvent&) {
        const double now = ros::Time::now().toSec();
        bool exploring = false;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            exploring = logic_.exploring();
        }
        bool have_pose = false;
        frontier_core::WorldPoint pose;
        if (exploring) {
            try {
                const auto trans = tf_buffer_.lookupTransform(
                    map_frame_, base_frame_, ros::Time(0), ros::Duration(2.0));
                pose.x = trans.transform.translation.x;
                pose.y = trans.transform.translation.y;
                have_pose = true;
            } catch (const tf2::TransformException& error) {
                ROS_WARN_THROTTLE(10.0, "[Explore] TF lookup failed: %s", error.what());
            }
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (exploring) logic_.set_pose(have_pose, pose);
        logic_.clear_actions();
        logic_.tick(now);
        executeLocked();
        updateCancelFlag();
    }

    void onProgress(const ros::TimerEvent&) {
        std::lock_guard<std::mutex> lock(mutex_);
        logic_.clear_actions();
        logic_.on_progress_timer(ros::Time::now().toSec());
        executeLocked();
        updateCancelFlag();
    }

    bool rebuildLocked() {
        frontier_core::CostmapInput cost;
        const frontier_core::CostmapInput* cost_ptr = nullptr;
        if (have_cost_ && cost_width_ > 0 && cost_height_ > 0 &&
            cost_data_.size() ==
                static_cast<std::size_t>(cost_width_) * static_cast<std::size_t>(cost_height_)) {
            cost.width = cost_width_;
            cost.height = cost_height_;
            cost.resolution = cost_res_;
            cost.origin_x = cost_origin_x_;
            cost.origin_y = cost_origin_y_;
            cost.yaw = cost_yaw_;
            cost.frame = cost_frame_;
            cost.data = cost_data_;
            cost_ptr = &cost;
        }
        frontier_core::RegionInput region;
        const frontier_core::RegionInput* region_ptr = nullptr;
        if (logic_.params().enable_region_filter) {
            region.enabled = true;
            region.shape_mode = logic_.params().region_shape_mode;
            region.close_threshold = region_close_threshold_;
            region.points = region_points_;
            region_ptr = &region;
        }
        frontier_core::ClassifiedMap map;
        std::string error;
        if (!frontier_core::prepare_map(raw_.data(), raw_.size(), raw_info_, pad_, inflation_,
                                        map_frame_, cost_ptr, region_ptr, map, error)) {
            ROS_ERROR("[Explore] rejecting map: %s", error.c_str());
            return false;
        }
        logic_.reproject_metadata(map.info);
        logic_.set_map(map);
        last_map_ = std::move(map);
        have_classified_ = true;
        if (pad_ > 0) publishExpanded();
        return true;
    }

    void publishExpanded() {
        const int width = raw_info_.width + 2 * pad_;
        const int height = raw_info_.height + 2 * pad_;
        nav_msgs::OccupancyGrid expanded;
        expanded.header = raw_header_;
        expanded.info.resolution = raw_info_.resolution;
        expanded.info.width = width;
        expanded.info.height = height;
        expanded.info.origin.position.x = raw_info_.origin_x - pad_ * raw_info_.resolution;
        expanded.info.origin.position.y = raw_info_.origin_y - pad_ * raw_info_.resolution;
        expanded.info.origin.position.z = raw_info_.origin_z;
        expanded.info.origin.orientation.w = 1.0;
        expanded.data.assign(static_cast<std::size_t>(width * height), -1);
        for (int row = 0; row < raw_info_.height; ++row) {
            for (int col = 0; col < raw_info_.width; ++col) {
                expanded.data[static_cast<std::size_t>((row + pad_) * width + (col + pad_))] =
                    raw_[static_cast<std::size_t>(row * raw_info_.width + col)];
            }
        }
        expanded_pub_.publish(expanded);
    }

    void executeLocked() {
        for (const auto& action : logic_.actions()) {
            if (action.kind == exploration_logic::ActionKind::PublishGoal) {
                if (vis_enabled_) publishFrontierMarkers();
                geometry_msgs::PoseStamped goal;
                goal.header.frame_id = action.text.empty() ? map_frame_ : action.text;
                goal.header.stamp = ros::Time::now();
                goal.pose.position.x = action.world.x;
                goal.pose.position.y = action.world.y;
                goal.pose.orientation.w = action.orientation_w;
                goal_pub_.publish(goal);
                ROS_INFO("[Explore] step=%d -> world(%.2f,%.2f) [%dx%d map]",
                         logic_.step_count(), action.world.x, action.world.y,
                         last_map_.info.width, last_map_.info.height);
                if (vis_enabled_) publishGoalMarker(action.cell.x, action.cell.y);
            } else if (action.kind == exploration_logic::ActionKind::CancelGoal) {
                cancel_pub_.publish(actionlib_msgs::GoalID());
                ROS_INFO("[Explore] Cancelled active move_base goal(s) via %s",
                         cancel_topic_.c_str());
            } else if (action.kind == exploration_logic::ActionKind::PublishProgress) {
                std_msgs::String text;
                text.data = action.text;
                progress_pub_.publish(text);
                ROS_INFO("%s", action.text.c_str());
            } else if (action.kind == exploration_logic::ActionKind::SaveMap) {
                saveMap();
            }
        }
    }

    void publishFrontierMarkers() {
        if (!have_classified_) return;
        const auto frontiers = frontier_core::detect_frontiers(
            last_map_.obstacle, last_map_.explored, last_map_.info.width, last_map_.info.height,
            logic_.params().min_frontier_size,
            last_map_.free_mask.empty() ? nullptr : &last_map_.free_mask);
        visualization_msgs::MarkerArray array;
        const ros::Time stamp = ros::Time::now();
        for (std::size_t i = 0; i < frontiers.size(); ++i) {
            const auto world = frontier_core::cell_to_world(
                last_map_.info, frontiers[i].cx, frontiers[i].cy);
            visualization_msgs::Marker marker;
            marker.header.frame_id = map_frame_;
            marker.header.stamp = stamp;
            marker.ns = "frontiers";
            marker.id = static_cast<int>(i);
            marker.type = visualization_msgs::Marker::SPHERE;
            marker.action = visualization_msgs::Marker::ADD;
            marker.pose.position.x = world.x;
            marker.pose.position.y = world.y;
            const double scale = 0.08 + frontiers[i].area * 0.008;
            marker.scale.x = scale;
            marker.scale.y = scale;
            marker.scale.z = scale;
            marker.color.a = 0.7f;
            marker.color.g = 1.0f;
            array.markers.push_back(marker);
        }
        for (std::size_t i = frontiers.size(); i < frontiers.size() + 50; ++i) {
            visualization_msgs::Marker marker;
            marker.header.frame_id = map_frame_;
            marker.header.stamp = stamp;
            marker.ns = "frontiers";
            marker.id = static_cast<int>(i);
            marker.action = visualization_msgs::Marker::DELETE;
            array.markers.push_back(marker);
        }
        frontier_pub_.publish(array);
    }

    void publishGoalMarker(int gx, int gy) {
        const auto world = frontier_core::cell_to_world(last_map_.info, gx, gy);
        visualization_msgs::Marker marker;
        marker.header.frame_id = map_frame_;
        marker.header.stamp = ros::Time::now();
        marker.ns = "explore_goal";
        marker.id = 0;
        marker.type = visualization_msgs::Marker::SPHERE;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.position.x = world.x;
        marker.pose.position.y = world.y;
        marker.pose.position.z = 0.35;
        marker.scale.x = 0.25;
        marker.scale.y = 0.25;
        marker.scale.z = 0.25;
        marker.color.a = 1.0f;
        marker.color.r = 1.0f;
        goal_marker_pub_.publish(marker);
    }

    void publishRegionMarker() {
        if (!logic_.params().enable_region_filter) return;
        visualization_msgs::Marker marker;
        marker.header.frame_id = map_frame_;
        marker.header.stamp = ros::Time::now();
        marker.ns = "exploration_region";
        marker.id = 0;
        marker.action = visualization_msgs::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.08;
        marker.color.a = 0.6f;
        marker.color.b = 1.0f;
        if (region_points_.empty()) {
            marker.action = visualization_msgs::Marker::DELETE;
            region_pub_.publish(marker);
            return;
        }
        marker.type = visualization_msgs::Marker::LINE_STRIP;
        if (region_points_.size() == 1) {
            const double cx = region_points_[0].x;
            const double cy = region_points_[0].y;
            constexpr int segments = 32;
            for (int i = 0; i <= segments; ++i) {
                constexpr double kPi = 3.14159265358979323846;
                const double angle = 2.0 * kPi * static_cast<double>(i) / segments;
                geometry_msgs::Point point;
                point.x = cx + region_radius_ * std::cos(angle);
                point.y = cy + region_radius_ * std::sin(angle);
                point.z = 0.15;
                marker.points.push_back(point);
            }
        } else if (region_points_.size() == 2) {
            const double x1 = region_points_[0].x;
            const double y1 = region_points_[0].y;
            const double x2 = region_points_[1].x;
            const double y2 = region_points_[1].y;
            const double corners[5][2] = {{x1, y1}, {x2, y1}, {x2, y2}, {x1, y2}, {x1, y1}};
            for (const auto& corner : corners) {
                geometry_msgs::Point point;
                point.x = corner[0];
                point.y = corner[1];
                point.z = 0.15;
                marker.points.push_back(point);
            }
        } else if (logic_.params().region_shape_mode == "polygon") {
            for (const auto& source : region_points_) {
                geometry_msgs::Point point;
                point.x = source.x;
                point.y = source.y;
                point.z = 0.15;
                marker.points.push_back(point);
            }
            if (!marker.points.empty()) marker.points.push_back(marker.points.front());
        } else {
            std::vector<cv::Point> scaled;
            scaled.reserve(region_points_.size());
            for (const auto& source : region_points_) {
                scaled.emplace_back(static_cast<int>(source.x * 10000.0),
                                    static_cast<int>(source.y * 10000.0));
            }
            std::vector<cv::Point> hull;
            cv::convexHull(scaled, hull);
            for (const auto& source : hull) {
                geometry_msgs::Point point;
                point.x = source.x / 10000.0;
                point.y = source.y / 10000.0;
                point.z = 0.15;
                marker.points.push_back(point);
            }
            if (!marker.points.empty()) marker.points.push_back(marker.points.front());
        }
        region_pub_.publish(marker);
    }

    void saveMap() {
        if (!logic_.params().save_data || !have_classified_ || data_dir_.empty()) return;
        const int width = last_map_.info.width;
        const int height = last_map_.info.height;
        if (width <= 0 || height <= 0) return;
        cv::Mat image(height, width, CV_8UC3, cv::Scalar(128, 128, 128));
        cv::Mat unknown(height, width, CV_8U, cv::Scalar(0));
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                const std::size_t index = static_cast<std::size_t>(row * width + col);
                auto& pixel = image.at<cv::Vec3b>(row, col);
                if (last_map_.explored[index] > 0 && last_map_.obstacle[index] == 0) {
                    pixel = cv::Vec3b(255, 255, 255);
                }
                if (last_map_.obstacle[index] > 0) pixel = cv::Vec3b(0, 0, 0);
                if (last_map_.explored[index] == 0) unknown.at<uint8_t>(row, col) = 1;
            }
        }
        cv::Mat dilated;
        cv::dilate(unknown, dilated, cv::Mat::ones(3, 3, CV_8U));
        for (int row = 0; row < height; ++row) {
            for (int col = 0; col < width; ++col) {
                const std::size_t index = static_cast<std::size_t>(row * width + col);
                if (!last_map_.free_mask.empty() && last_map_.free_mask[index] > 0 &&
                    dilated.at<uint8_t>(row, col) > 0) {
                    image.at<cv::Vec3b>(row, col) = cv::Vec3b(0, 255, 0);
                }
            }
        }
        cv::Mat bgr;
        cv::cvtColor(image, bgr, cv::COLOR_RGB2BGR);
        cv::imwrite(data_dir_ + "/final_map.png", bgr);
        ROS_INFO("[Explore] Map saved -> %s", data_dir_.c_str());
    }

    void updateCancelFlag() {
        cancel_on_shutdown_.store(logic_.exploring() || logic_.has_goal());
    }

    static std::string expandUser(std::string path) {
        if (!path.empty() && path[0] == '~') {
            const char* home = std::getenv("HOME");
            if (home != nullptr) path = std::string(home) + path.substr(1);
        }
        return path;
    }

    void makeDataDir() {
        std::time_t now = std::time(nullptr);
        std::tm local_time{};
        localtime_r(&now, &local_time);
        char stamp[32];
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local_time);
        data_dir_ += "/";
        data_dir_ += stamp;
        std::string partial;
        for (std::size_t i = 0; i < data_dir_.size(); ++i) {
            partial.push_back(data_dir_[i]);
            if (data_dir_[i] == '/' || i + 1 == data_dir_.size()) {
                if (partial.size() > 1) mkdir(partial.c_str(), 0755);
            }
        }
    }

    exploration_logic::ExplorationLogic logic_;
    std::mutex mutex_;
    std::atomic<bool> cancel_on_shutdown_{false};

    std::string map_frame_ = "map";
    std::string base_frame_ = "base_link";
    std::string map_topic_ = "/map";
    std::string odom_topic_ = "/odom_rf2o";
    std::string goal_topic_ = "/move_base_simple/goal";
    std::string cancel_topic_ = "/move_base/cancel";
    std::string plan_topic_;
    std::string costmap_topic_;
    std::string clicked_topic_;
    std::string progress_topic_;
    std::string data_dir_;
    double idle_wait_ = 1.0;
    double progress_period_ = 5.0;
    double region_radius_ = 3.0;
    double region_close_threshold_ = 2.0;
    int inflation_ = 6;
    int pad_ = 0;
    bool vis_enabled_ = true;

    bool have_raw_ = false;
    std::vector<int8_t> raw_;
    frontier_core::MapInfo raw_info_;
    std_msgs::Header raw_header_;
    bool have_cost_ = false;
    std::vector<int8_t> cost_data_;
    int cost_width_ = 0;
    int cost_height_ = 0;
    double cost_res_ = 0.0;
    double cost_origin_x_ = 0.0;
    double cost_origin_y_ = 0.0;
    double cost_yaw_ = 0.0;
    std::string cost_frame_;
    std::vector<frontier_core::WorldPoint> region_points_;
    frontier_core::ClassifiedMap last_map_;
    bool have_classified_ = false;
    bool odom_seen_ = false;
    double odom_x_ = 0.0;
    double odom_y_ = 0.0;

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    ros::Publisher goal_pub_;
    ros::Publisher cancel_pub_;
    ros::Publisher progress_pub_;
    ros::Publisher frontier_pub_;
    ros::Publisher goal_marker_pub_;
    ros::Publisher region_pub_;
    ros::Publisher expanded_pub_;
    ros::Subscriber map_sub_;
    ros::Subscriber odom_sub_;
    ros::Subscriber plan_sub_;
    ros::Subscriber costmap_sub_;
    ros::Subscriber clicked_sub_;
    ros::Timer explore_timer_;
    ros::Timer progress_timer_;
};

ExplorationNode* g_node = nullptr;

void handleSignal(int) {
    if (g_node != nullptr) g_node->cancelIfActive();
    ros::shutdown();
}

}  // namespace

int main(int argc, char** argv) {
    ros::init(argc, argv, "autonomous_exploration", ros::init_options::NoSigintHandler);
    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);
    ExplorationNode node;
    g_node = &node;
    node.run();
    g_node = nullptr;
    return 0;
}
