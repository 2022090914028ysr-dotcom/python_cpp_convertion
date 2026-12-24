#include <tof_ros/protocol.h>

#include <cstring>
#include <stdexcept>

namespace tof_ros
{

uint16_t crc16(const uint8_t* data, size_t len, uint16_t init)
{
  uint16_t crc = init;
  for (size_t i = 0; i < len; ++i)
  {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int b = 0; b < 8; ++b)
    {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

std::vector<uint8_t> encode(uint8_t kind, uint16_t sequence, uint8_t channel,
                            uint8_t flags, uint32_t ms, const uint8_t payload[6])
{
  std::vector<uint8_t> body(16);
  body[0] = 1;  // version
  body[1] = kind;
  body[2] = static_cast<uint8_t>(sequence & 0xFF);
  body[3] = static_cast<uint8_t>((sequence >> 8) & 0xFF);
  body[4] = channel;
  body[5] = flags;
  body[6] = static_cast<uint8_t>(ms & 0xFF);
  body[7] = static_cast<uint8_t>((ms >> 8) & 0xFF);
  body[8] = static_cast<uint8_t>((ms >> 16) & 0xFF);
  body[9] = static_cast<uint8_t>((ms >> 24) & 0xFF);
  std::memcpy(&body[10], payload, 6);

  const uint16_t crc = crc16(body.data(), body.size());

  std::vector<uint8_t> out;
  out.reserve(FRAME_SIZE);
  out.push_back(SYNC0);
  out.push_back(SYNC1);
  out.insert(out.end(), body.begin(), body.end());
  out.push_back(static_cast<uint8_t>(crc & 0xFF));
  out.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return out;
}

Frame decode(const uint8_t* frame, size_t len)
{
  if (len != FRAME_SIZE)
    throw std::runtime_error("frame size");
  if (frame[0] != SYNC0 || frame[1] != SYNC1)
    throw std::runtime_error("header");
  if (frame[2] != 1)
    throw std::runtime_error("version");

  const uint8_t* body = frame + 2;
  const uint16_t crc = crc16(body, 16);
  const uint16_t stored = static_cast<uint16_t>(frame[18]) |
                          (static_cast<uint16_t>(frame[19]) << 8);
  if (crc != stored)
    throw std::runtime_error("CRC16");

  Frame f;
  f.version = body[0];
  f.kind = body[1];
  f.sequence = static_cast<uint16_t>(body[2] | (body[3] << 8));
  f.channel = body[4];
  f.flags = body[5];
  f.ms = static_cast<uint32_t>(body[6]) |
         (static_cast<uint32_t>(body[7]) << 8) |
         (static_cast<uint32_t>(body[8]) << 16) |
         (static_cast<uint32_t>(body[9]) << 24);
  std::memcpy(f.payload, body + 10, 6);
  return f;
}

Sample unpack_sample(const Frame& f)
{
  Sample s;
  s.distance_raw = static_cast<uint16_t>(f.payload[0] | (f.payload[1] << 8));
  s.confidence = f.payload[2];
  s.peak = static_cast<uint16_t>(f.payload[3] | (f.payload[4] << 8));
  s.checksum = f.payload[5];
  s.flags = f.flags;
  s.sensor_checksum_ok = !(f.flags & 0x10);
  s.ready_from_interrupt = !(f.flags & 0x20);
  return s;
}

GroupDone unpack_group_done(const Frame& f)
{
  GroupDone g;
  g.valid_mask = f.payload[0];
  g.error = f.payload[1];
  g.scan_id = static_cast<uint32_t>(f.payload[2]) |
              (static_cast<uint32_t>(f.payload[3]) << 8) |
              (static_cast<uint32_t>(f.payload[4]) << 16) |
              (static_cast<uint32_t>(f.payload[5]) << 24);
  return g;
}

std::vector<Frame> Parser::feed(const uint8_t* data, size_t len)
{
  buffer_.insert(buffer_.end(), data, data + len);
  std::vector<Frame> out;
  while (buffer_.size() >= FRAME_SIZE)
  {
    if (buffer_[0] != SYNC0 || buffer_[1] != SYNC1)
    {
      buffer_.erase(buffer_.begin());
      continue;
    }
    try
    {
      out.push_back(decode(buffer_.data(), FRAME_SIZE));
      buffer_.erase(buffer_.begin(), buffer_.begin() + FRAME_SIZE);
    }
    catch (const std::exception&)
    {
      ++bad_frames;
      buffer_.erase(buffer_.begin());
    }
  }
  return out;
}

}  // namespace tof_ros
