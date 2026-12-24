// Protocol parity test: verifies the C++ codec matches the Python codec
// (host_monitor.py / host_read_group.py) byte-for-byte, using ground-truth
// values captured from a live ttyS* session.
#include <tof_ros/protocol.h>

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using tof_ros::crc16;
using tof_ros::decode;
using tof_ros::encode;
using tof_ros::Frame;
using tof_ros::GroupDone;
using tof_ros::Sample;
using tof_ros::unpack_group_done;
using tof_ros::unpack_sample;

static int failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);       \
      ++failures;                                                       \
    }                                                                   \
  } while (0)

static std::vector<uint8_t> hex(const char* s)
{
  std::vector<uint8_t> v;
  const char* p = s;
  while (*p && *(p + 1))
  {
    unsigned int b;
    std::sscanf(p, "%2x", &b);
    v.push_back(static_cast<uint8_t>(b));
    p += 2;
    while (*p == ' ') ++p;
  }
  return v;
}

static bool eq(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b)
{
  return a == b;
}

int main()
{
  // 1) CRC check value (CRC-16/CCITT-FALSE of "123456789").
  const uint8_t ascii[] = "123456789";
  CHECK(crc16(ascii, 9) == 0x29B1);

  // 2) Decode ground-truth frames captured from the Python codec.
  const std::vector<uint8_t> req = hex("aa 55 01 04 01 00 00 00 00 00 00 00 00 00 00 00 00 00 fd 22");
  const std::vector<uint8_t> smp = hex("aa 55 01 14 00 00 01 30 35 c6 01 00 3c 01 5a 87 00 e1 94 b9");
  const std::vector<uint8_t> done = hex("aa 55 01 84 00 00 00 00 35 c6 01 00 07 00 18 07 00 00 e0 4c");

  Frame f;

  f = decode(req.data(), req.size());
  CHECK(f.version == 1);
  CHECK(f.kind == 0x04);
  CHECK(f.sequence == 0x0001);
  CHECK(f.channel == 0);
  CHECK(f.flags == 0);
  CHECK(f.ms == 0);

  f = decode(smp.data(), smp.size());
  CHECK(f.kind == 0x14);
  CHECK(f.sequence == 0);
  CHECK(f.channel == 1);
  CHECK(f.flags == 0x30);
  CHECK(f.ms == 116277);
  Sample s = unpack_sample(f);
  CHECK(s.distance_raw == 316);
  CHECK(s.confidence == 90);
  CHECK(s.peak == 135);
  CHECK(s.checksum == 225);
  CHECK(s.sensor_checksum_ok == false);     // flags & 0x10
  CHECK(s.ready_from_interrupt == false);   // flags & 0x20

  f = decode(done.data(), done.size());
  CHECK(f.kind == 0x84);
  CHECK(f.ms == 116277);
  GroupDone g = unpack_group_done(f);
  CHECK(g.valid_mask == 7);
  CHECK(g.error == 0);
  CHECK(g.scan_id == 1816);

  // 3) Encode round-trips back to the exact same bytes.
  const uint8_t zero6[6] = {0, 0, 0, 0, 0, 0};
  CHECK(eq(encode(0x04, 0x0001, 0, 0, 0, zero6), req));

  const uint8_t samp_payload[6] = {0x3c, 0x01, 0x5a, 0x87, 0x00, 0xe1};
  CHECK(eq(encode(0x14, 0, 1, 0x30, 116277, samp_payload), smp));

  const uint8_t done_payload[6] = {0x07, 0x00, 0x18, 0x07, 0x00, 0x00};
  CHECK(eq(encode(0x84, 0, 0, 0, 116277, done_payload), done));

  // 4) Parser resync: garbage + valid frame + trailing garbage still decodes.
  {
    std::vector<uint8_t> stream;
    stream.push_back(0x00);  // garbage
    stream.push_back(0x11);  // garbage
    stream.insert(stream.end(), req.begin(), req.end());
    stream.push_back(0x00);  // trailing garbage
    tof_ros::Parser parser;
    std::vector<Frame> frames = parser.feed(stream.data(), stream.size());
    CHECK(frames.size() == 1);
    if (!frames.empty())
      CHECK(frames[0].kind == 0x04);
    CHECK(parser.bad_frames == 0);  // leading garbage is resynced, not "bad frames"
  }

  // 5) Corrupted frame (bad CRC) is rejected and counted, not returned.
  {
    std::vector<uint8_t> bad = req;
    bad[5] ^= 0xFF;  // flip a body byte -> CRC mismatch
    tof_ros::Parser parser;
    std::vector<Frame> frames = parser.feed(bad.data(), bad.size());
    CHECK(frames.empty());
    CHECK(parser.bad_frames == 1);
  }

  if (failures == 0)
    std::printf("ALL PROTOCOL TESTS PASSED\n");
  else
    std::printf("%d FAILURES\n", failures);
  return failures == 0 ? 0 : 1;
}
