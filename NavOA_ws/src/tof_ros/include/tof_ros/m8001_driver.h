#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

namespace tof_ros
{

const size_t M8001_CHANNEL_COUNT = 6;
const size_t M8001_SCAN_SIZE = 224;

struct M8001Channel
{
  uint64_t sample_ns;
  int32_t error;
  uint32_t good_count;
  uint32_t error_count;
  uint16_t distance_raw;
  uint16_t peak_raw;
  uint8_t confidence;
  uint8_t checksum_raw;
  uint8_t stage;
  uint8_t flags;
  uint8_t vendor;
};

struct M8001Scan
{
  uint32_t version;
  uint32_t valid_mask;
  uint64_t sequence;
  uint64_t started_ns;
  uint64_t published_ns;
  std::array<M8001Channel, M8001_CHANNEL_COUNT> channels;
};

M8001Scan decode_m8001_scan(const uint8_t* data, size_t size);

class M8001Driver
{
public:
  M8001Driver();
  ~M8001Driver();

  M8001Driver(const M8001Driver&) = delete;
  M8001Driver& operator=(const M8001Driver&) = delete;

  bool open(const std::string& device, std::string& error);
  bool read_scan(M8001Scan& scan, std::string& error);

private:
  int fd_;
};

}  // namespace tof_ros
