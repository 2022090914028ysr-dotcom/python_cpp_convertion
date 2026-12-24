#include <tof_ros/m8001_driver.h>

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sstream>
#include <stdexcept>
#include <unistd.h>

namespace tof_ros
{
namespace
{

const size_t HEADER_SIZE = 32;
const size_t CHANNEL_SIZE = 32;

uint32_t read_u32(const uint8_t* data)
{
  return static_cast<uint32_t>(data[0]) |
         (static_cast<uint32_t>(data[1]) << 8) |
         (static_cast<uint32_t>(data[2]) << 16) |
         (static_cast<uint32_t>(data[3]) << 24);
}

uint64_t read_u64(const uint8_t* data)
{
  return static_cast<uint64_t>(read_u32(data)) |
         (static_cast<uint64_t>(read_u32(data + 4)) << 32);
}

int32_t read_i32(const uint8_t* data)
{
  const uint32_t value = read_u32(data);
  if (value <= 0x7fffffffU)
    return static_cast<int32_t>(value);
  return -1 - static_cast<int32_t>(~value);
}

uint16_t read_u16(const uint8_t* data)
{
  return static_cast<uint16_t>(data[0]) |
         (static_cast<uint16_t>(data[1]) << 8);
}

std::string read_error(const char* operation)
{
  const int code = errno;
  std::ostringstream message;
  message << operation << ": " << code << " (" << ::strerror(code) << ")";
  return message.str();
}

}  // namespace

M8001Scan decode_m8001_scan(const uint8_t* data, size_t size)
{
  if (size != M8001_SCAN_SIZE)
  {
    std::ostringstream message;
    message << "expected " << M8001_SCAN_SIZE << " bytes, received " << size;
    throw std::runtime_error(message.str());
  }

  M8001Scan scan;
  scan.version = read_u32(data);
  if (scan.version != 1)
  {
    std::ostringstream message;
    message << "unsupported scan version " << scan.version;
    throw std::runtime_error(message.str());
  }

  scan.valid_mask = read_u32(data + 4);
  scan.sequence = read_u64(data + 8);
  scan.started_ns = read_u64(data + 16);
  scan.published_ns = read_u64(data + 24);

  for (size_t i = 0; i < M8001_CHANNEL_COUNT; ++i)
  {
    const uint8_t* row = data + HEADER_SIZE + i * CHANNEL_SIZE;
    M8001Channel& channel = scan.channels[i];
    channel.sample_ns = read_u64(row);
    channel.error = read_i32(row + 8);
    channel.good_count = read_u32(row + 12);
    channel.error_count = read_u32(row + 16);
    channel.distance_raw = read_u16(row + 20);
    channel.peak_raw = read_u16(row + 22);
    channel.confidence = row[24];
    channel.checksum_raw = row[25];
    channel.stage = row[26];
    channel.flags = row[27];
    channel.vendor = row[28];
  }

  return scan;
}

M8001Driver::M8001Driver() : fd_(-1)
{
}

M8001Driver::~M8001Driver()
{
  if (fd_ >= 0)
    close(fd_);
}

bool M8001Driver::open(const std::string& device, std::string& error)
{
  error.clear();
  if (fd_ >= 0)
    close(fd_);

  fd_ = ::open(device.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd_ < 0)
  {
    error = read_error("open");
    return false;
  }
  return true;
}

bool M8001Driver::read_scan(M8001Scan& scan, std::string& error)
{
  error.clear();
  uint8_t frame[M8001_SCAN_SIZE];
  size_t received = 0;
  while (received < sizeof(frame))
  {
    const ssize_t count = ::read(fd_, frame + received, sizeof(frame) - received);
    if (count > 0)
    {
      received += static_cast<size_t>(count);
      continue;
    }
    if (count < 0 && errno == EINTR)
      continue;
    if (count == 0)
    {
      std::ostringstream message;
      message << "device closed after " << received << " of " << sizeof(frame)
              << " scan bytes";
      error = message.str();
      return false;
    }
    error = read_error("read");
    return false;
  }

  try
  {
    scan = decode_m8001_scan(frame, sizeof(frame));
  }
  catch (const std::exception& exception)
  {
    error = exception.what();
    return false;
  }
  return true;
}

}  // namespace tof_ros
