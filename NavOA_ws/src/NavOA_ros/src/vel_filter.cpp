// C++ port of scripts/vel_filter.py
// Node name: cmd_vel_modifier_node (anonymous)
//
// Safety velocity filter sitting between the upstream controller and /cmd_vel:
//  - laser-scan forward safety with hysteresis latching
//  - ultrasonic virtual bumper (front/left/right) with active evasion
//  - optional camscan bias / virtual bumper (glass / transparent obstacles)
//  - output clamps, max-angular pivot, deadband
//  - command timeout: publishes a single zero command once the input expires
//
// Behavior (thresholds, mode names, debug/status strings) matches vel_filter.py.

#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/LaserScan.h>
#include <std_msgs/Float32.h>
#include <std_msgs/String.h>

#include <cmath>
#include <limits>
#include <map>
#include <string>

class VelocityFilter
{
public:
  VelocityFilter() : nh_("~"), pnh_("~")
  {
    cmd_in_topic_ = pnh_.param<std::string>("cmd_in_topic", "/cmd_vel_tem");
    cmd_out_topic_ = pnh_.param<std::string>("cmd_out_topic", "/cmd_vel");

    cmd_timeout_ = pnh_.param("cmd_timeout", 0.5);
    publish_rate_ = pnh_.param("publish_rate", 20.0);
    debug_topic_ = pnh_.param<std::string>("debug_topic", "/vel_filter/debug");

    allow_reverse_ = pnh_.param("allow_reverse", true);
    
    front_center_angle_ = pnh_.param("front_center_angle", 0.0);
    front_half_angle_ = pnh_.param("front_half_angle", 0.52);

    max_forward_speed_ = pnh_.param("max_forward_speed", 0.0);

    // Linear-x gate: deadzone below linear_deadband, then a minimum-speed boost
    // at linear_min_speed up to linear_full_speed, above which it passes through.
    linear_deadband_ = pnh_.param("linear_deadband", 0.05);
    linear_min_speed_ = pnh_.param("linear_min_speed", 0.16);
    linear_full_speed_ = pnh_.param("linear_full_speed", 0.15);

    // Angular-z gate: two-level turn. Below turn_deadband -> turn_low_angular_z,
    // at or above it -> turn_high_angular_z. Exact zero stays zero.
    turn_deadband_ = pnh_.param("turn_deadband", 0.3);
    turn_low_angular_z_ = pnh_.param("turn_low_angular_z", 0.5);
    turn_high_angular_z_ = pnh_.param("turn_high_angular_z", 0.8);

    enable_auto_reverse_ = pnh_.param("enable_auto_reverse", false);
    front_reverse_trigger_distance_ = pnh_.param("front_reverse_trigger_distance", 0.25);
    front_reverse_duration_ = pnh_.param("front_reverse_duration", 1.0);
    front_reverse_pause_duration_ = pnh_.param("front_reverse_pause_duration", 0.5);
    front_reverse_speed_ = pnh_.param("front_reverse_speed", -0.5);
    // 前向倒车触发源开关: "ultrasonic" (/ultrasonic/front) 或
    // "scan2_xdist" (/scan2_xdist, 任一波束值低于阈值即触发)
    front_reverse_source_ = pnh_.param<std::string>("front_reverse_source", "ultrasonic");
    front_reverse_scan_topic_ = pnh_.param<std::string>("front_reverse_scan_topic", "/scan2_xdist");
    front_reverse_scan_trigger_distance_ =
        pnh_.param("front_reverse_scan_trigger_distance", 0.33);
    front_reverse_scan_timeout_ =
        ros::Duration(pnh_.param("front_reverse_scan_timeout", 1.0));
    // 前向倒车触发源: 三颗前向 TOF 红外测距的最小值 (/tof/front, 米)。
    front_reverse_tof_topic_ = pnh_.param<std::string>("front_reverse_tof_topic", "/tof/front");
    front_reverse_tof_trigger_distance_ =
        pnh_.param("front_reverse_tof_trigger_distance", 0.30);
    front_reverse_tof_timeout_ =
        ros::Duration(pnh_.param("front_reverse_tof_timeout", 1.0));

    min_scan_range_ = pnh_.param("min_scan_range", 0.0);

    enable_ultrasonic_bumper_ = pnh_.param("enable_ultrasonic_bumper", true);
    ultrasonic_stop_distance_ = pnh_.param("ultrasonic_stop_distance", 0.25);
    ultrasonic_slow_distance_ = pnh_.param("ultrasonic_slow_distance", 0.45);
    ultrasonic_side_stop_distance_ = pnh_.param("ultrasonic_side_stop_distance", 0.20);
    ultrasonic_blend_distance_ = pnh_.param("ultrasonic_blend_distance", 0.13);
    ultrasonic_evade_lateral_speed_ = pnh_.param("ultrasonic_evade_lateral_speed", 0.10);
    ultrasonic_linear_evade_ = pnh_.param("ultrasonic_linear_evade", true);
    ultrasonic_timeout_ = ros::Duration(pnh_.param("ultrasonic_timeout", 1.0));

    // 左右避障距离源: TOF 替换超声波 (/tof/left, /tof/right; Float32, 米)。
    tof_left_topic_ = pnh_.param<std::string>("tof_left_topic", "/tof/left");
    tof_right_topic_ = pnh_.param<std::string>("tof_right_topic", "/tof/right");
    // 左右 TOF 独立失效窗口 (与 ultrasonic_timeout 分开, 秒)。
    tof_timeout_ = ros::Duration(pnh_.param("tof_timeout", 1.0));

    enable_camscan_bias_ = pnh_.param("enable_camscan_bias", true);
    camscan_topic_ = pnh_.param<std::string>("camscan_topic", "/camscan");
    camscan_front_threshold_ = pnh_.param("camscan_front_threshold", 0.4);
    camscan_bias_gain_ = pnh_.param("camscan_bias_gain", 0.5);

    enable_camscan_bumper_ = pnh_.param("enable_camscan_bumper", false);
    camscan_stop_distance_ = pnh_.param("camscan_stop_distance", 0.30);
    camscan_slow_distance_ = pnh_.param("camscan_slow_distance", 0.50);
    raw_scan_topic_ = pnh_.param<std::string>("raw_scan_topic", "/scan");
    camscan_timeout_ = ros::Duration(pnh_.param("camscan_timeout", 1.0));

    us_dist_["front"] = std::numeric_limits<double>::infinity();
    us_last_time_["front"] = ros::Time(0);

    _camscan_front_dist_ = std::numeric_limits<double>::infinity();
    _raw_scan_front_dist_ = std::numeric_limits<double>::infinity();
    _xdist_front_dist_ = std::numeric_limits<double>::infinity();
    _xdist_last_time_ = ros::Time(0);
    _tof_front_dist_ = std::numeric_limits<double>::infinity();
    _tof_last_time_ = ros::Time(0);
    _tof_left_dist_ = std::numeric_limits<double>::infinity();
    _tof_right_dist_ = std::numeric_limits<double>::infinity();
    _tof_left_last_time_ = ros::Time(0);
    _tof_right_last_time_ = ros::Time(0);

    _last_cmd_time_ = ros::Time(0);
    _has_valid_cmd_ = false;
    _timeout_published_ = false;
    _last_mode_ = "idle";
    _front_rev_state_ = FRONT_REV_IDLE;
    _front_rev_until_ = ros::Time(0);

    cmd_sub_ = nh_.subscribe(cmd_in_topic_, 10, &VelocityFilter::callback, this);

    if (enable_ultrasonic_bumper_)
    {
      us_front_sub_ = nh_.subscribe("/ultrasonic/front", 10, &VelocityFilter::us_front_cb, this);
      tof_left_sub_ = nh_.subscribe(tof_left_topic_, 10, &VelocityFilter::tof_left_cb, this);
      tof_right_sub_ = nh_.subscribe(tof_right_topic_, 10, &VelocityFilter::tof_right_cb, this);
    }

    if (front_reverse_source_ == "scan2_xdist")
    {
      xdist_sub_ = nh_.subscribe(front_reverse_scan_topic_, 10,
                                 &VelocityFilter::xdist_scan_callback, this);
    }
    if (front_reverse_source_ == "tof")
    {
      tof_front_sub_ = nh_.subscribe(front_reverse_tof_topic_, 10,
                                     &VelocityFilter::tof_front_cb, this);
    }

    if (enable_camscan_bias_ || enable_camscan_bumper_)
    {
      camscan_sub_ = nh_.subscribe(camscan_topic_, 10, &VelocityFilter::camscan_callback, this);
    }
    if (enable_camscan_bias_)
    {
      raw_scan_sub_ = nh_.subscribe(raw_scan_topic_, 10, &VelocityFilter::raw_scan_callback, this);
    }

    pub_ = nh_.advertise<geometry_msgs::Twist>(cmd_out_topic_, 10);
    debug_pub_ = nh_.advertise<std_msgs::String>(debug_topic_, 10);
    status_pub_ = nh_.advertise<std_msgs::String>("/vel_filter/status", 10);
    timer_ = nh_.createTimer(
        ros::Duration(1.0 / std::max(publish_rate_, 1.0)), &VelocityFilter::publish_timer, this);

    ROS_INFO("vel_filter running: %s -> %s (timeout=%.2fs, rate=%.1fHz, front_center=%.2frad)",
             cmd_in_topic_.c_str(), cmd_out_topic_.c_str(), cmd_timeout_, publish_rate_,
             front_center_angle_);
  }

private:
  // -------------------------------------------------------------------------
  static double angle_diff(double angle, double center)
  {
    return std::atan2(std::sin(angle - center), std::cos(angle - center));
  }

  // Linear-x gate: deadzone below linear_deadband, then a minimum-speed boost at
  // linear_min_speed up to linear_full_speed, above which the command passes
  // through unchanged. Sign is preserved throughout.
  void shape_linear_x(geometry_msgs::Twist& twist)
  {
    const double mag = std::fabs(twist.linear.x);
    if (mag < linear_deadband_)
    {
      twist.linear.x = 0.0;
    }
    else if (mag < linear_full_speed_)
    {
      twist.linear.x = std::copysign(linear_min_speed_, twist.linear.x);
    }
  }

  // Angular-z gate: two-level turn. Below turn_deadband -> turn_low_angular_z,
  // at or above it -> turn_high_angular_z. Exact zero stays zero.
  void shape_angular_z(geometry_msgs::Twist& twist)
  {
    const double mag = std::fabs(twist.angular.z);
    if (mag < 1e-9)
    {
      twist.angular.z = 0.0;
      return;
    }
    const double rate = (mag < turn_deadband_) ? turn_low_angular_z_ : turn_high_angular_z_;
    twist.angular.z = std::copysign(rate, twist.angular.z);
  }

  void publish_debug(const geometry_msgs::Twist& in, const geometry_msgs::Twist& out)
  {
    char buf[256];
    snprintf(buf, sizeof(buf),
             "mode=%s in_vx=%.3f in_w=%.3f out_vx=%.3f out_w=%.3f",
             _last_mode_.c_str(), in.linear.x, in.angular.z, out.linear.x, out.angular.z);
    std_msgs::String msg;
    msg.data = buf;
    debug_pub_.publish(msg);
  }

  void publish_status(const geometry_msgs::Twist& twist, const std::string& source)
  {
    double vx = twist.linear.x;
    double vy = twist.linear.y;
    double wz = twist.angular.z;

    std::string trend;
    if (vx > 0.01)
    {
      if (wz > 0.05)
        trend = "forward_left";
      else if (wz < -0.05)
        trend = "forward_right";
      else if (vy > 0.005)
        trend = "strafe_left";
      else if (vy < -0.005)
        trend = "strafe_right";
      else
        trend = "forward";
    }
    else if (vx < -0.01)
      trend = "reverse";
    else if (std::fabs(vy) > 0.005)
      trend = (vy > 0) ? "strafe_left" : "strafe_right";
    else if (std::fabs(wz) > 0.01)
      trend = (wz > 0) ? "turn_left" : "turn_right";
    else
      trend = "stop";

    std::string src = source.rfind("us_", 0) == 0 ? "ultrasonic" : "navoa";
    char buf[128];
    snprintf(buf, sizeof(buf), "source=%s mode=%s trend=%s vx=%.3f vy=%.3f wz=%.3f",
             src.c_str(), source.c_str(), trend.c_str(), vx, vy, wz);
    std_msgs::String msg;
    msg.data = buf;
    status_pub_.publish(msg);
  }

  void publish_timer(const ros::TimerEvent&)
  {
    ros::Time now = ros::Time::now();
    if (_last_cmd_time_ != ros::Time(0) &&
        (now - _last_cmd_time_).toSec() <= cmd_timeout_)
    {
      pub_.publish(_latest_output_);
      _timeout_published_ = false;
    }
    else if (_has_valid_cmd_ && !_timeout_published_)
    {
      ROS_INFO_ONCE("[vel_filter] cmd_vel timeout expired; publishing single zero command.");
      pub_.publish(geometry_msgs::Twist());
      _timeout_published_ = true;
      _has_valid_cmd_ = false;
    }
  }

  // ---- bumper distance callbacks (virtual bumper) --------------------------
  // 前向仍为超声波 (/ultrasonic/front); 左右已切换到 TOF (/tof/left|right)。
  void us_front_cb(const std_msgs::Float32ConstPtr& msg)
  {
    us_dist_["front"] = msg->data;
    us_last_time_["front"] = ros::Time::now();
  }
  void tof_left_cb(const std_msgs::Float32ConstPtr& msg)
  {
    _tof_left_dist_ = msg->data;
    _tof_left_last_time_ = ros::Time::now();
  }
  void tof_right_cb(const std_msgs::Float32ConstPtr& msg)
  {
    _tof_right_dist_ = msg->data;
    _tof_right_last_time_ = ros::Time::now();
  }

  double us_get_valid(const std::string& name)
  {
    ros::Time now = ros::Time::now();
    if ((now - us_last_time_[name]) < ultrasonic_timeout_)
    {
      double d = us_dist_[name];
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  // ---- /scan2_xdist callback (front-reverse trigger source) ----------------
  // 波束值为各点到 y 轴的垂直距离; 取最小有效值, 任一值低于阈值即视为前方危险。
  void xdist_scan_callback(const sensor_msgs::LaserScanConstPtr& msg)
  {
    double min_r = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      double r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max && r < min_r)
        min_r = r;
    }
    _xdist_front_dist_ = min_r;
    _xdist_last_time_ = ros::Time::now();
  }

  double xdist_front_valid()
  {
    if ((ros::Time::now() - _xdist_last_time_) < front_reverse_scan_timeout_)
    {
      double d = _xdist_front_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  // ---- /tof/front callback (front-reverse trigger source) ------------------
  // Float32 already carries the min valid forward TOF distance in metres.
  void tof_front_cb(const std_msgs::Float32ConstPtr& msg)
  {
    _tof_front_dist_ = msg->data;
    _tof_last_time_ = ros::Time::now();
  }

  double tof_front_valid()
  {
    if ((ros::Time::now() - _tof_last_time_) < front_reverse_tof_timeout_)
    {
      double d = _tof_front_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  // ---- /tof/left, /tof/right callbacks (side virtual bumper) ----------------
  double tof_left_valid()
  {
    if ((ros::Time::now() - _tof_left_last_time_) < tof_timeout_)
    {
      double d = _tof_left_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  double tof_right_valid()
  {
    if ((ros::Time::now() - _tof_right_last_time_) < tof_timeout_)
    {
      double d = _tof_right_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  // ---- camscan callback (glass / transparent obstacle detection) ----------
  void camscan_callback(const sensor_msgs::LaserScanConstPtr& msg)
  {
    if (msg->ranges.empty() || msg->angle_increment == 0.0)
    {
      _camscan_front_dist_ = std::numeric_limits<double>::infinity();
      return;
    }
    double min_valid = std::max((msg->range_min > 0.0 ? msg->range_min : 0.0), min_scan_range_);
    double min_r = std::numeric_limits<double>::infinity();
    double angle = msg->angle_min;
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      double r = msg->ranges[i];
      if (std::isfinite(r) && r >= min_valid)
      {
        double rel = angle_diff(angle, front_center_angle_);
        if (-front_half_angle_ <= rel && rel <= front_half_angle_ && r < min_r)
          min_r = r;
      }
      angle += msg->angle_increment;
    }
    _camscan_front_dist_ = min_r;
    _camscan_last_time_ = ros::Time::now();
  }

  double camscan_front_valid()
  {
    if ((ros::Time::now() - _camscan_last_time_) < camscan_timeout_)
    {
      double d = _camscan_front_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  void raw_scan_callback(const sensor_msgs::LaserScanConstPtr& msg)
  {
    if (msg->ranges.empty() || msg->angle_increment == 0.0)
    {
      _raw_scan_front_dist_ = std::numeric_limits<double>::infinity();
      return;
    }
    double min_valid = std::max((msg->range_min > 0.0 ? msg->range_min : 0.0), min_scan_range_);
    double min_r = std::numeric_limits<double>::infinity();
    double angle = msg->angle_min;
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
      double r = msg->ranges[i];
      if (std::isfinite(r) && r >= min_valid)
      {
        double rel = angle_diff(angle, front_center_angle_);
        if (-front_half_angle_ <= rel && rel <= front_half_angle_ && r < min_r)
          min_r = r;
      }
      angle += msg->angle_increment;
    }
    _raw_scan_front_dist_ = min_r;
    _raw_scan_last_time_ = ros::Time::now();
  }

  double raw_scan_front_valid()
  {
    // Matches the Python: validity window reuses camscan_timeout.
    if ((ros::Time::now() - _raw_scan_last_time_) < camscan_timeout_)
    {
      double d = _raw_scan_front_dist_;
      if (std::isfinite(d) && d > 0.0)
        return d;
    }
    return std::numeric_limits<double>::infinity();
  }

  void apply_camscan_bias(geometry_msgs::Twist& twist)
  {
    if (!enable_camscan_bias_)
      return;

    double cam_front = camscan_front_valid();
    if (!std::isfinite(cam_front) || cam_front >= camscan_front_threshold_)
      return;

    double raw_front = raw_scan_front_valid();
    if (std::isfinite(raw_front) && raw_front < camscan_front_threshold_)
      return;

    double rot_bias = 0.0;
    if (twist.angular.z > 0.03)
      rot_bias = 1.0;
    else if (twist.angular.z < -0.03)
      rot_bias = -1.0;

    double us_bias = 0.0;
    if (enable_ultrasonic_bumper_)
    {
      double d_left = tof_left_valid();
      double d_right = tof_right_valid();
      bool left_ok = std::isfinite(d_left);
      bool right_ok = std::isfinite(d_right);
      if (left_ok && right_ok)
      {
        double diff = d_right - d_left;
        us_bias = (std::fabs(diff) > 0.03) ? ((diff > 0) ? 1.0 : -1.0) : 0.0;
      }
      else if (left_ok)
        us_bias = -1.0;
      else if (right_ok)
        us_bias = 1.0;
    }

    double bias = rot_bias + us_bias;
    if (std::fabs(bias) < 0.01)
      return;

    double vy_add = std::copysign(camscan_bias_gain_, bias);
    twist.linear.y += vy_add;
    twist.angular.z = 0.0;
  }

  double compute_linear_evade_speed(double distance)
  {
    if (!ultrasonic_linear_evade_)
      return std::fabs(ultrasonic_evade_lateral_speed_);
    double threshold = ultrasonic_side_stop_distance_;
    if (threshold <= 0.0 || distance >= threshold)
      return 0.0;
    double scale = (threshold - distance) / threshold;
    return std::fabs(ultrasonic_evade_lateral_speed_) * std::max(0.0, std::min(1.0, scale));
  }

  // Front-triggered timed reverse: when the trigger-source distance drops
  // below its threshold, reverse at front_reverse_speed_ for
  // front_reverse_duration_ seconds, then hold still for
  // front_reverse_pause_duration_ seconds before normal filtering resumes.
  // 触发源由 front_reverse_source_ 选择: 超声波前方距离 或 /scan2_xdist 最小值。
  void apply_front_timed_reverse(geometry_msgs::Twist& twist, std::string& mode,
                                 double d_front_us)
  {
    if (!enable_auto_reverse_ || !allow_reverse_)
      return;

    double d_trigger;
    double trigger_threshold;
    std::string rev_mode;
    if (front_reverse_source_ == "tof")
    {
      d_trigger = tof_front_valid();
      trigger_threshold = front_reverse_tof_trigger_distance_;
      rev_mode = "tof_timed_reverse";
    }
    else if (front_reverse_source_ == "scan2_xdist")
    {
      d_trigger = xdist_front_valid();
      trigger_threshold = front_reverse_scan_trigger_distance_;
      rev_mode = "xdist_timed_reverse";
    }
    else
    {
      d_trigger = d_front_us;
      trigger_threshold = front_reverse_trigger_distance_;
      rev_mode = "us_timed_reverse";
    }

    ros::Time now = ros::Time::now();
    if (_front_rev_state_ == FRONT_REV_IDLE)
    {
      if (std::isfinite(d_trigger) && d_trigger < trigger_threshold)
      {
        _front_rev_state_ = FRONT_REV_REVERSING;
        _front_rev_until_ = now + ros::Duration(front_reverse_duration_);
      }
    }
    if (_front_rev_state_ == FRONT_REV_REVERSING && now >= _front_rev_until_)
    {
      _front_rev_state_ = FRONT_REV_PAUSE;
      _front_rev_until_ = now + ros::Duration(front_reverse_pause_duration_);
    }
    else if (_front_rev_state_ == FRONT_REV_PAUSE && now >= _front_rev_until_)
    {
      _front_rev_state_ = FRONT_REV_IDLE;
    }

    if (_front_rev_state_ == FRONT_REV_REVERSING)
    {
      twist.linear.x = -std::fabs(front_reverse_speed_);
      twist.linear.y = 0.0;
      twist.angular.z = 0.0;
      mode = rev_mode;
    }
    else if (_front_rev_state_ == FRONT_REV_PAUSE)
    {
      twist.linear.x = 0.0;
      twist.linear.y = 0.0;
      twist.angular.z = 0.0;
      mode = rev_mode + "_pause";
    }
  }

  // Ultrasonic + camscan virtual bumper with active evasion.
  void apply_ultrasonic_bumper(geometry_msgs::Twist& twist, std::string& mode)
  {
    mode = "pass_through";
    if (!enable_ultrasonic_bumper_ && !enable_camscan_bumper_ &&
        front_reverse_source_ != "scan2_xdist" && front_reverse_source_ != "tof")
      return;

    double d_front = us_get_valid("front");
    double d_left = tof_left_valid();
    double d_right = tof_right_valid();

    // ---- front timed reverse (highest priority) ----
    apply_front_timed_reverse(twist, mode, d_front);
    if (mode != "pass_through")
      return;

    bool cam_front_only = false;
    if (enable_camscan_bumper_)
    {
      double d_cam_front = camscan_front_valid();
      if (std::isfinite(d_cam_front))
      {
        if (std::isfinite(d_front))
          d_front = std::min(d_front, d_cam_front);
        else
          d_front = d_cam_front;
        if (d_cam_front < camscan_stop_distance_ &&
            (!std::isfinite(us_get_valid("front")) ||
             us_get_valid("front") >= ultrasonic_stop_distance_))
          cam_front_only = true;
      }
    }

    double eff_stop_dist = ultrasonic_stop_distance_;
    double eff_slow_dist = ultrasonic_slow_distance_;
    if (enable_camscan_bumper_)
    {
      eff_stop_dist = std::min(eff_stop_dist, camscan_stop_distance_);
      eff_slow_dist = std::max(eff_slow_dist, camscan_slow_distance_);
    }

    bool front_blocked = std::isfinite(d_front) && d_front < eff_stop_dist;
    bool left_blocked = std::isfinite(d_left) && d_left < ultrasonic_side_stop_distance_;
    bool right_blocked = std::isfinite(d_right) && d_right < ultrasonic_side_stop_distance_;

    // ---- no trigger: maybe just slow-down ----
    if (!(front_blocked || left_blocked || right_blocked))
    {
      if (std::isfinite(d_front) && d_front < eff_slow_dist)
      {
        if (twist.linear.x > 0.0)
        {
          double denom = eff_slow_dist - eff_stop_dist;
          double scale = (denom > 0.0) ? (d_front - eff_stop_dist) / denom : 0.0;
          scale = std::max(0.0, std::min(1.0, scale));
          twist.linear.x *= scale;
          mode = "us_slow_forward";
          return;
        }
      }
      mode = "pass_through";
      return;
    }

    // ---- determine evasive action ----
    // Front blocks normally drive the timed reverse state machine above; this
    // branch is only reached when auto reverse is disabled (or reverse is not
    // allowed), or when only the camscan sees a close front obstacle.
    if (front_blocked)
    {
      twist.linear.x = 0.0;
      twist.angular.z = 0.0;
      mode = cam_front_only ? "cam_front_stop" : "us_front_stop";
    }
    else if (left_blocked && right_blocked)
    {
      double speed_left = compute_linear_evade_speed(d_left);
      double speed_right = compute_linear_evade_speed(d_right);
      twist.linear.y = speed_left - speed_right;
      double closest_side = std::min(d_left, d_right);
      if (closest_side < ultrasonic_blend_distance_)
      {
        double scale = closest_side / std::max(ultrasonic_blend_distance_, 0.01);
        twist.linear.x *= std::max(0.0, scale);
      }
      mode = "us_narrow_pass";
    }
    else if (left_blocked)
    {
      double speed = compute_linear_evade_speed(d_left);
      twist.linear.y = speed;
      if (d_left < ultrasonic_blend_distance_)
      {
        double scale = d_left / std::max(ultrasonic_blend_distance_, 0.01);
        twist.linear.x *= std::max(0.0, scale);
      }
      mode = "us_evade_left";
    }
    else if (right_blocked)
    {
      double speed = compute_linear_evade_speed(d_right);
      twist.linear.y = -speed;
      if (d_right < ultrasonic_blend_distance_)
      {
        double scale = d_right / std::max(ultrasonic_blend_distance_, 0.01);
        twist.linear.x *= std::max(0.0, scale);
      }
      mode = "us_evade_right";
    }
  }

  // -------------------------------------------------------------------------
  void callback(const geometry_msgs::TwistConstPtr& msg)
  {
    _last_cmd_time_ = ros::Time::now();
    _has_valid_cmd_ = true;

    geometry_msgs::Twist modified = *msg;
    _last_mode_ = "pass_through";

    // ---- ultrasonic virtual bumper (highest priority) ----
    if (enable_ultrasonic_bumper_ || front_reverse_source_ == "scan2_xdist" ||
        front_reverse_source_ == "tof")
    {
      std::string us_mode;
      apply_ultrasonic_bumper(modified, us_mode);
      if (us_mode != "pass_through")
      {
        shape_linear_x(modified);
        shape_angular_z(modified);
        if (max_forward_speed_ > 0.0 && modified.linear.x > max_forward_speed_)
          modified.linear.x = max_forward_speed_;

        _latest_output_ = modified;
        _last_mode_ = us_mode;
        publish_debug(*msg, modified);
        publish_status(modified, _last_mode_);
        return;
      }
    }

    // ---- camscan bias: camscan sees front obstacle but lidar doesn't ----
    apply_camscan_bias(modified);

    shape_linear_x(modified);
    shape_angular_z(modified);

    if (max_forward_speed_ > 0.0 && modified.linear.x > max_forward_speed_)
      modified.linear.x = max_forward_speed_;
    
      _latest_output_ = modified;
    _last_mode_ = "pass_through";
    publish_debug(*msg, modified);
    publish_status(modified, _last_mode_);
  }

  // ---- config ----
  ros::NodeHandle nh_, pnh_;
  std::string cmd_in_topic_, cmd_out_topic_, debug_topic_;
  double cmd_timeout_, publish_rate_;
  bool allow_reverse_;
  double front_center_angle_, front_half_angle_;
  double max_forward_speed_;
  double linear_deadband_, linear_min_speed_, linear_full_speed_;
  double turn_deadband_, turn_low_angular_z_, turn_high_angular_z_;
  bool enable_auto_reverse_;
  double front_reverse_trigger_distance_, front_reverse_duration_;
  double front_reverse_pause_duration_, front_reverse_speed_;
  std::string front_reverse_source_, front_reverse_scan_topic_;
  double front_reverse_scan_trigger_distance_;
  ros::Duration front_reverse_scan_timeout_;
  std::string front_reverse_tof_topic_;
  double front_reverse_tof_trigger_distance_;
  ros::Duration front_reverse_tof_timeout_;
  double min_scan_range_;
  bool enable_ultrasonic_bumper_;
  double ultrasonic_stop_distance_, ultrasonic_slow_distance_, ultrasonic_side_stop_distance_;
  double ultrasonic_blend_distance_, ultrasonic_evade_lateral_speed_;
  bool ultrasonic_linear_evade_;
  ros::Duration ultrasonic_timeout_;
  std::string tof_left_topic_, tof_right_topic_;
  ros::Duration tof_timeout_;
  bool enable_camscan_bias_, enable_camscan_bumper_;
  std::string camscan_topic_, raw_scan_topic_;
  double camscan_front_threshold_, camscan_bias_gain_, camscan_stop_distance_, camscan_slow_distance_;
  ros::Duration camscan_timeout_;

  // ---- state ----
  std::map<std::string, double> us_dist_;
  std::map<std::string, ros::Time> us_last_time_;
  double _camscan_front_dist_, _raw_scan_front_dist_, _xdist_front_dist_, _tof_front_dist_;
  ros::Time _camscan_last_time_, _raw_scan_last_time_, _xdist_last_time_, _tof_last_time_;
  double _tof_left_dist_, _tof_right_dist_;
  ros::Time _tof_left_last_time_, _tof_right_last_time_;
  ros::Time _last_cmd_time_;
  geometry_msgs::Twist _latest_output_;
  bool _has_valid_cmd_, _timeout_published_;
  std::string _last_mode_;

  enum FrontReverseState
  {
    FRONT_REV_IDLE,
    FRONT_REV_REVERSING,
    FRONT_REV_PAUSE
  };
  FrontReverseState _front_rev_state_;
  ros::Time _front_rev_until_;

  // ---- ros handles ----
  ros::Subscriber cmd_sub_, us_front_sub_, tof_left_sub_, tof_right_sub_;
  ros::Subscriber camscan_sub_, raw_scan_sub_, xdist_sub_, tof_front_sub_;
  ros::Publisher pub_, debug_pub_, status_pub_;
  ros::Timer timer_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cmd_vel_modifier_node", ros::init_options::AnonymousName);
  VelocityFilter filter;
  ros::spin();
  return 0;
}
