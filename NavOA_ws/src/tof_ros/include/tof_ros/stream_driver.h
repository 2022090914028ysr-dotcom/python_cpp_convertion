#pragma once
// Boost.Asio serial listener for the firmware's STREAM mode. In stream mode the
// MCU continuously emits TOF_DATA (0x10) frames (one per channel) and group
// scans (REQUEST_GROUP) are disabled, so this driver only listens and parses.
// Header-only asio + boost::system, no ROS deps.

#include <tof_ros/protocol.h>

#include <boost/asio.hpp>

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <thread>

namespace tof_ros
{

// Delivered once per TOF_DATA frame: channel number (1..8) and its sample.
using StreamCallback = std::function<void(uint8_t channel, const Sample&)>;

class StreamDriver
{
public:
  StreamDriver(const std::string& port, uint32_t baud);
  ~StreamDriver();

  // Open the serial port; returns false on failure.
  bool open();
  // Start the reader thread (no-op if not open or already running).
  void start(StreamCallback cb);
  void stop();

private:
  void run();
  size_t read_some_timeout(uint8_t* dst, size_t n, double timeout_ms);

  std::string port_;
  uint32_t baud_;

  boost::asio::io_context io_;
  boost::asio::serial_port serial_;
  boost::asio::steady_timer timer_;
  std::atomic<bool> running_;
  bool open_;
  std::thread thread_;
  StreamCallback cb_;
};

}  // namespace tof_ros
