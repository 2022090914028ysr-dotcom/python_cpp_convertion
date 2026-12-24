// C++ port of the reference runner/script/lidar_upsample.py
// (lidar angular upsampling node).
//
// The driver publishes a fixed number of beams per revolution (angle_increment =
// 2*pi/n), which is too coarse for the downstream scan matchers (rf2o /
// Cartographer). This node subscribes to the raw scan (default /scan_raw) and
// linearly interpolates between adjacent beams to raise the angular resolution
// by `factor` before republishing as /scan.
//
// Interpolation rules (identical to the Python original — prevents ghost walls):
//   1. Original beams (every factor-th sample) pass through unchanged.
//   2. Interpolation happens only when BOTH neighbouring beams are valid
//      (finite and within [range_min, range_max]; the driver uses 0.0 for an
//      empty beam, and 0.0 < range_min is treated as invalid) AND their range
//      difference is <= max_range_diff.
//   3. Depth cliffs (corner / obstacle edge) are not interpolated — the in-between
//      samples stay 0.0 (the driver's "no data" convention), so no wall is
//      invented in free space.
//
// Circular handling: the driver's angle_max is an open upper bound
// (angle_max - angle_min ~= n*increment), so the first and last beams are
// actually adjacent and interpolation wraps across the +-pi boundary. If the
// closed-interval convention is detected (~= (n-1)*increment) only linear
// interpolation without wraparound is performed.
//
// Timestamp: the header is copied verbatim from the original message (frame
// start time); time_increment is divided by factor so the per-beam time/angle
// correspondence matches the original scan.

#include <cmath>
#include <string>
#include <vector>

#include <ros/ros.h>
#include <sensor_msgs/LaserScan.h>

namespace {

class LidarUpsample {
 public:
  LidarUpsample() {
    ros::NodeHandle pnh("~");
    pnh.param("factor", factor_, 2);
    pnh.param("max_range_diff", max_range_diff_, 0.25);
    pnh.param<std::string>("input_topic", input_topic_, "/scan_raw");
    pnh.param<std::string>("output_topic", output_topic_, "/scan");

    if (factor_ < 1) {
      ROS_WARN("lidar_upsample: factor<1, reset to 1 (passthrough)");
      factor_ = 1;
    }

    ros::NodeHandle nh;
    pub_ = nh.advertise<sensor_msgs::LaserScan>(output_topic_, 1);
    sub_ = nh.subscribe(input_topic_, 1, &LidarUpsample::cb, this);
    ROS_INFO("lidar_upsample: %s -> %s (factor=%d, max_range_diff=%.2f)",
             input_topic_.c_str(), output_topic_.c_str(), factor_,
             max_range_diff_);
  }

 private:
  static bool Valid(float v, const sensor_msgs::LaserScan& m) {
    return std::isfinite(v) && v >= m.range_min && v <= m.range_max;
  }

  void cb(const sensor_msgs::LaserScan::ConstPtr& msg) {
    const int n = static_cast<int>(msg->ranges.size());
    const int f = factor_;
    if (f <= 1 || n < 2) {
      pub_.publish(msg);
      return;
    }

    const bool has_int = static_cast<int>(msg->intensities.size()) == n;

    const double inc = msg->angle_increment;
    const double span = msg->angle_max - msg->angle_min;
    // Open upper bound (span ~= n*inc): circular scan, first/last beams are
    // adjacent -> interpolate across the boundary.
    const bool circular = std::fabs(span - n * inc) < 0.5 * inc;

    int new_n;
    double out_angle_max;
    if (circular) {
      new_n = n * f;
      out_angle_max = msg->angle_max;  // keep the open-upper-bound convention
    } else {
      new_n = (n - 1) * f + 1;
      out_angle_max = msg->angle_min + (new_n - 1) * inc / f;
    }

    std::vector<float> out(new_n, 0.0f);  // 0.0 = no data (driver convention)
    std::vector<float> out_int(has_int ? new_n : 0, 0.0f);

    // Original beams pass through unchanged at positions 0, f, 2f, ...
    for (int i = 0; i < n; ++i) {
      out[i * f] = msg->ranges[i];
      if (has_int) {
        out_int[i * f] = msg->intensities[i];
      }
    }

    // Interpolate between adjacent valid beams without a depth cliff.
    const int seg_count = circular ? n : n - 1;
    for (int i = 0; i < seg_count; ++i) {
      const int j = circular ? (i + 1) % n : i + 1;
      const float a = msg->ranges[i];
      const float b = msg->ranges[j];
      if (!Valid(a, *msg) || !Valid(b, *msg) ||
          std::fabs(a - b) > max_range_diff_) {
        continue;  // leave the in-between samples at 0.0
      }

      const int base = i * f;
      for (int k = 1; k < f; ++k) {
        const float w = static_cast<float>(k) / static_cast<float>(f);
        out[base + k] = a + (b - a) * w;
        if (has_int) {
          const float ia = msg->intensities[i];
          const float ib = msg->intensities[j];
          out_int[base + k] = ia + (ib - ia) * w;
        }
      }
    }

    sensor_msgs::LaserScan new_msg;
    new_msg.header = msg->header;  // strictly reuse original timestamp/frame
    new_msg.angle_min = msg->angle_min;
    new_msg.angle_max = static_cast<float>(out_angle_max);
    new_msg.angle_increment = static_cast<float>(inc / f);
    new_msg.time_increment = msg->time_increment / f;
    new_msg.scan_time = msg->scan_time;
    new_msg.range_min = msg->range_min;
    new_msg.range_max = msg->range_max;
    new_msg.ranges = out;
    new_msg.intensities = out_int;
    pub_.publish(new_msg);
  }

  ros::Publisher pub_;
  ros::Subscriber sub_;
  int factor_ = 2;
  double max_range_diff_ = 0.25;
  std::string input_topic_;
  std::string output_topic_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "lidar_upsample");
  LidarUpsample node;
  ros::spin();
  return 0;
}
