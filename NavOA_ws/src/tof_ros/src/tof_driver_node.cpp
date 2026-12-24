// ROS node for coherent six-channel scans from the RK3572 M8001 driver.
// The device returns fixed-size scan records; this node does not access UARTs.

#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <tof_ros/TofChannel.h>
#include <tof_ros/TofGroup.h>
#include <tof_ros/TofSample.h>
#include <tof_ros/TofScan.h>

#include <tof_ros/m8001_driver.h>

#include <cstdint>
#include <set>
#include <string>
#include <vector>

namespace
{

const uint8_t CHANNEL_BUSES[tof_ros::M8001_CHANNEL_COUNT] = {2, 2, 1, 1, 8, 8};

}  // namespace

class TofDriverNode
{
public:
  TofDriverNode() : nh_(), pnh_("~"), has_previous_scan_(false)
  {
    device_ = pnh_.param<std::string>("device", "/dev/robit-m8001");
    scale_ = pnh_.param("scale", 0.001);  // mm -> m
    confidence_min_ = pnh_.param("confidence_min", 30);
    frame_id_ = pnh_.param<std::string>("frame_id", "");
    group_interval_ = pnh_.param("group_interval", 0.1);

    std::vector<int> front_channels = {2, 3, 6};
    pnh_.getParam("front_channels", front_channels);
    for (int channel : front_channels)
      if (channel >= 1 && channel <= static_cast<int>(tof_ros::M8001_CHANNEL_COUNT))
        front_channels_.insert(channel);

    if (!driver_.open(device_, error_))
    {
      ROS_ERROR("tof_driver_node: failed to open %s: %s",
                device_.c_str(), error_.c_str());
      return;
    }

    pub_front_ = nh_.advertise<std_msgs::Float32>("/tof/front", 5);
    pub_upright_ = nh_.advertise<std_msgs::Float32>("/tof/upright", 5);
    pub_left_ = nh_.advertise<std_msgs::Float32>("/tof/left", 5);
    pub_right_ = nh_.advertise<std_msgs::Float32>("/tof/right", 5);
    pub_group_ = nh_.advertise<tof_ros::TofGroup>("/tof/group", 5);
    pub_scan_ = nh_.advertise<tof_ros::TofScan>("/tof/scan", 5);

    ch_pubs_.reserve(tof_ros::M8001_CHANNEL_COUNT);
    for (size_t i = 0; i < tof_ros::M8001_CHANNEL_COUNT; ++i)
      ch_pubs_.push_back(nh_.advertise<tof_ros::TofSample>(
          "/tof/ch" + std::to_string(i + 1), 5));

    ROS_INFO("tof_driver_node reading six-channel scans from %s "
             "(scale=%.4f m/mm, confidence_min=%d)",
             device_.c_str(), scale_, confidence_min_);
  }

  bool is_open() const
  {
    return error_.empty();
  }

  bool run()
  {
    while (ros::ok())
    {
      tof_ros::M8001Scan scan;
      if (!driver_.read_scan(scan, error_))
      {
        ROS_ERROR("tof_driver_node: failed reading %s: %s",
                  device_.c_str(), error_.c_str());
        return false;
      }
      publish_scan(scan);
    }
    return true;
  }

private:
  bool channel_valid(const tof_ros::M8001Scan& scan, size_t index) const
  {
    return (scan.valid_mask & (1U << index)) != 0;
  }

  tof_ros::TofChannel make_diagnostic(
      const tof_ros::M8001Scan& scan, size_t index) const
  {
    const tof_ros::M8001Channel& source = scan.channels[index];
    const bool valid = channel_valid(scan, index);

    tof_ros::TofChannel channel;
    channel.channel = static_cast<uint8_t>(index + 1);
    channel.i2c_controller = CHANNEL_BUSES[index];
    channel.valid = valid;
    channel.sample_ns = valid ? source.sample_ns : 0;
    channel.distance_raw = valid ? source.distance_raw : 0;
    channel.confidence = valid ? source.confidence : 0;
    channel.peak_raw = valid ? source.peak_raw : 0;
    channel.checksum_raw = valid ? source.checksum_raw : 0;
    channel.stage = source.stage;
    channel.error = source.error;
    channel.good_count = source.good_count;
    channel.error_count = source.error_count;
    channel.flags = source.flags;
    channel.vendor = source.vendor;
    channel.vendor_valid = (source.flags & 0x08) != 0;
    channel.timed_read = (source.flags & 0x01) != 0;
    channel.retry_wait = (source.flags & 0x04) != 0;
    channel.checksum_status_reported = (source.flags & 0x02) != 0;
    channel.checksum_verified = false;
    return channel;
  }

  tof_ros::TofSample make_sample(
      const tof_ros::M8001Scan& scan, size_t index) const
  {
    const tof_ros::M8001Channel& source = scan.channels[index];
    const bool valid = channel_valid(scan, index);
    tof_ros::TofSample sample;
    sample.distance_raw = valid ? source.distance_raw : 0;
    sample.distance_m = (valid && source.distance_raw > 0)
                            ? source.distance_raw * scale_
                            : 0.0;
    sample.confidence = valid ? source.confidence : 0;
    sample.peak = valid ? source.peak_raw : 0;
    sample.checksum = valid ? source.checksum_raw : 0;
    sample.flags = source.flags;
    return sample;
  }

  void publish_scan(const tof_ros::M8001Scan& scan)
  {
    const ros::Time now = ros::Time::now();

    tof_ros::TofScan diagnostic;
    diagnostic.header.stamp = now;
    diagnostic.header.frame_id = frame_id_;
    diagnostic.scan_id = scan.sequence;
    diagnostic.started_ns = scan.started_ns;
    diagnostic.published_ns = scan.published_ns;
    diagnostic.valid_mask = scan.valid_mask;
    diagnostic.ok = scan.valid_mask == 0x3f;
    diagnostic.missed_scans_valid =
        has_previous_scan_ && scan.sequence > previous_scan_id_;
    diagnostic.missed_scans = diagnostic.missed_scans_valid
                                  ? scan.sequence - previous_scan_id_ - 1
                                  : 0;
    diagnostic.channels.reserve(tof_ros::M8001_CHANNEL_COUNT);

    tof_ros::TofGroup group;
    group.header = diagnostic.header;
    group.sequence = static_cast<uint16_t>(scan.sequence & 0xffff);
    group.scan_id = static_cast<uint32_t>(scan.sequence & 0xffffffffU);
    group.scan_ms = static_cast<uint32_t>((scan.published_ns / 1000000ULL) & 0xffffffffU);
    group.channel_count = static_cast<uint8_t>(tof_ros::M8001_CHANNEL_COUNT);
    group.samples.reserve(tof_ros::M8001_CHANNEL_COUNT);

    for (size_t i = 0; i < tof_ros::M8001_CHANNEL_COUNT; ++i)
    {
      const tof_ros::TofChannel channel = make_diagnostic(scan, i);
      const tof_ros::TofSample sample = make_sample(scan, i);
      diagnostic.channels.push_back(channel);
      group.samples.push_back(sample);
      ch_pubs_[i].publish(sample);
    }

    pub_scan_.publish(diagnostic);
    publish_min(pub_front_, front_channels_, scan);
    publish_min(pub_upright_, std::set<int>{4}, scan);
    publish_min(pub_left_, std::set<int>{1}, scan);
    publish_min(pub_right_, std::set<int>{5}, scan);
    publish_group_throttled(group, now);

    previous_scan_id_ = scan.sequence;
    has_previous_scan_ = true;
  }

  void publish_min(const ros::Publisher& publisher, const std::set<int>& channels,
                   const tof_ros::M8001Scan& scan)
  {
    double best = -1.0;
    for (int channel : channels)
    {
      const size_t index = static_cast<size_t>(channel - 1);
      if (!channel_valid(scan, index))
        continue;

      const tof_ros::M8001Channel& sample = scan.channels[index];
      if (sample.distance_raw > 0 && sample.confidence >= confidence_min_)
      {
        const double distance = sample.distance_raw * scale_;
        if (best < 0.0 || distance < best)
          best = distance;
      }
    }

    if (best >= 0.0)
    {
      std_msgs::Float32 message;
      message.data = static_cast<float>(best);
      publisher.publish(message);
    }
  }

  void publish_group_throttled(const tof_ros::TofGroup& group, const ros::Time& now)
  {
    if ((now - last_group_).toSec() < group_interval_)
      return;
    last_group_ = now;
    pub_group_.publish(group);
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  std::string device_;
  std::string error_;
  double scale_;
  int confidence_min_;
  std::string frame_id_;
  double group_interval_;
  std::set<int> front_channels_;

  ros::Publisher pub_front_;
  ros::Publisher pub_upright_;
  ros::Publisher pub_left_;
  ros::Publisher pub_right_;
  ros::Publisher pub_group_;
  ros::Publisher pub_scan_;
  std::vector<ros::Publisher> ch_pubs_;

  ros::Time last_group_;
  uint64_t previous_scan_id_;
  bool has_previous_scan_;
  tof_ros::M8001Driver driver_;
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "tof_driver_node");
  TofDriverNode node;
  if (!node.is_open())
    return 1;
  return node.run() ? 0 : 1;
}
