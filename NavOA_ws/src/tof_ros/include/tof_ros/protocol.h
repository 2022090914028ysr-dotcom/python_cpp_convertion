#pragma once
// C++ port of scripts/host_monitor.py wire protocol.
//
// Frame layout (20 bytes):
//   SYNC(0xAA 0x55) + body(16) + CRC16(2, little-endian)
// body = <BBHBBI6s>: version, kind, sequence, channel, flags, ms, payload[6]
// CRC16 = binascii.crc_hqx(body, 0xFFFF) = CRC-16/CCITT-FALSE
//         (poly 0x1021, init 0xFFFF, MSB-first, no reflect, no final XOR).

#include <cstdint>
#include <vector>

namespace tof_ros
{

const size_t FRAME_SIZE = 20;
const uint8_t SYNC0 = 0xAA;
const uint8_t SYNC1 = 0x55;

// Frame kinds (mirror host_monitor.py).
enum Kind : uint8_t
{
  TOF_DATA      = 0x10,  // streaming single sample
  GROUP_SAMPLE  = 0x14,  // sample within a group scan
  STATUS        = 0x11,  // system/channel status
  TIMING        = 0x12,
  CONFIG        = 0x13,
  GROUP_DONE    = 0x84,
  GROUP_ERROR   = 0xE4,
  ACK_BASE      = 0x80,  // 0x81/0x82/0x83 command ack
  REQUEST_GROUP = 0x04,  // host -> MCU group-scan request
};

// Decoded sample payload (kinds TOF_DATA / GROUP_SAMPLE), <HBHB>.
struct Sample
{
  uint16_t distance_raw;
  uint8_t confidence;
  uint16_t peak;
  uint8_t checksum;
  uint8_t flags;              // raw frame flags byte
  bool sensor_checksum_ok;    // !(flags & 0x10)
  bool ready_from_interrupt;  // !(flags & 0x20)
};

// GROUP_DONE / GROUP_ERROR payload, <BBI>.
struct GroupDone
{
  uint8_t valid_mask;
  uint8_t error;
  uint32_t scan_id;
};

// A decoded frame.
struct Frame
{
  uint8_t version;
  uint8_t kind;
  uint16_t sequence;
  uint8_t channel;
  uint8_t flags;
  uint32_t ms;
  uint8_t payload[6];
};

// CRC-16/CCITT-FALSE. Matches Python binascii.crc_hqx(data, init).
uint16_t crc16(const uint8_t* data, size_t len, uint16_t init = 0xFFFF);

// Build a 20-byte frame. payload is 6 bytes.
std::vector<uint8_t> encode(uint8_t kind, uint16_t sequence, uint8_t channel,
                            uint8_t flags, uint32_t ms,
                            const uint8_t payload[6]);

// Decode a 20-byte frame. Throws std::runtime_error on size/header/version/CRC
// failure, mirroring host_monitor.decode ValueError.
Frame decode(const uint8_t* frame, size_t len);

// Unpack helpers (valid for the corresponding kinds).
Sample unpack_sample(const Frame& f);
GroupDone unpack_group_done(const Frame& f);

// Byte-stream resync parser (mirrors host_monitor.Parser). Skipped bad frames
// are counted in bad_frames.
class Parser
{
public:
  Parser() : bad_frames(0) {}

  std::vector<Frame> feed(const uint8_t* data, size_t len);

  size_t bad_frames;

private:
  std::vector<uint8_t> buffer_;
};

}  // namespace tof_ros
