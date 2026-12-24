#pragma once
// Serial group-scan driver + group assembly, ported from host_read_group.py.
// Boost.Asio serial I/O (header-only asio + boost::system), no ROS deps.

#include <tof_ros/protocol.h>

#include <boost/asio.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <thread>
#include <vector>

namespace tof_ros
{

// Result of one group-scan request.
struct GroupResult
{
  bool ok = false;
  uint16_t sequence = 0;
  uint32_t scan_id = 0;
  uint32_t scan_ms = 0;
  std::vector<Sample> samples;  // samples[i] = channel (i+1); size == channels on ok
  std::string error;            // non-empty when !ok
};

// Port of host_read_group.GroupReply: gathers GROUP_SAMPLE frames for a
// request sequence and validates the matching GROUP_DONE frame. Pure logic.
class GroupAccumulator
{
public:
  GroupAccumulator(uint16_t sequence, size_t channels)
    : sequence_(sequence), channels_(channels)
  {
  }

  // Returns true when a terminal result (ok or error) is produced and fills
  // `result`. Throws std::runtime_error to signal "discard whole group"
  // (incomplete/inconsistent reply), mirroring the Python ValueError.
  bool accept(const Frame& f, GroupResult& result);

private:
  uint16_t sequence_;
  size_t channels_;
  std::map<uint8_t, Frame> samples_;
};

using GroupCallback = std::function<void(const GroupResult&)>;

// Boost.Asio serial driver: continuously requests group scans and delivers
// results to the callback from a reader thread.
class GroupDriver
{
public:
  GroupDriver(const std::string& port, uint32_t baud, size_t channels,
              double request_interval, double timeout);
  ~GroupDriver();

  // Open the serial port; returns false on failure.
  bool open();
  // Start the reader thread (no-op if not open or already running).
  void start(GroupCallback cb);
  void stop();

private:
  void run();
  void request_group(uint16_t sequence, GroupResult& result);
  size_t read_some_timeout(uint8_t* dst, size_t n, double timeout_ms);

  std::string port_;
  uint32_t baud_;
  size_t channels_;
  double request_interval_;
  double timeout_;

  boost::asio::io_context io_;
  boost::asio::serial_port serial_;
  boost::asio::steady_timer timer_;
  std::atomic<bool> running_;
  bool open_;
  std::thread thread_;
  GroupCallback cb_;
};

}  // namespace tof_ros
