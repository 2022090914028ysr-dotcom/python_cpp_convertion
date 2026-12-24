#include <tof_ros/m8001_driver.h>

#include <cstdio>
#include <stdexcept>
#include <vector>

static int failures = 0;

#define CHECK(condition)                                                   \
  do {                                                                     \
    if (!(condition))                                                      \
    {                                                                      \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #condition);    \
      ++failures;                                                          \
    }                                                                      \
  } while (0)

static void put_u16(std::vector<uint8_t>& data, size_t offset, uint16_t value)
{
  data[offset] = static_cast<uint8_t>(value);
  data[offset + 1] = static_cast<uint8_t>(value >> 8);
}

static void put_u32(std::vector<uint8_t>& data, size_t offset, uint32_t value)
{
  for (size_t i = 0; i < 4; ++i)
    data[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

static void put_u64(std::vector<uint8_t>& data, size_t offset, uint64_t value)
{
  for (size_t i = 0; i < 8; ++i)
    data[offset + i] = static_cast<uint8_t>(value >> (8 * i));
}

int main()
{
  std::vector<uint8_t> frame(tof_ros::M8001_SCAN_SIZE, 0);
  put_u32(frame, 0, 1);
  put_u32(frame, 4, 0x15);
  put_u64(frame, 8, 0x0102030405060708ULL);
  put_u64(frame, 16, 123456789ULL);
  put_u64(frame, 24, 987654321ULL);

  const size_t channel = 32;
  put_u64(frame, channel, 123456700ULL);
  put_u32(frame, channel + 8, static_cast<uint32_t>(-5));
  put_u32(frame, channel + 12, 12);
  put_u32(frame, channel + 16, 3);
  put_u16(frame, channel + 20, 456);
  put_u16(frame, channel + 22, 789);
  frame[channel + 24] = 87;
  frame[channel + 25] = 0x9a;
  frame[channel + 26] = 3;
  frame[channel + 27] = 0x0d;
  frame[channel + 28] = 0xab;

  const tof_ros::M8001Scan scan =
      tof_ros::decode_m8001_scan(frame.data(), frame.size());
  CHECK(scan.version == 1);
  CHECK(scan.valid_mask == 0x15);
  CHECK(scan.sequence == 0x0102030405060708ULL);
  CHECK(scan.started_ns == 123456789ULL);
  CHECK(scan.published_ns == 987654321ULL);
  CHECK(scan.channels[0].sample_ns == 123456700ULL);
  CHECK(scan.channels[0].error == -5);
  CHECK(scan.channels[0].good_count == 12);
  CHECK(scan.channels[0].error_count == 3);
  CHECK(scan.channels[0].distance_raw == 456);
  CHECK(scan.channels[0].peak_raw == 789);
  CHECK(scan.channels[0].confidence == 87);
  CHECK(scan.channels[0].checksum_raw == 0x9a);
  CHECK(scan.channels[0].stage == 3);
  CHECK(scan.channels[0].flags == 0x0d);
  CHECK(scan.channels[0].vendor == 0xab);

  bool rejected = false;
  frame[0] = 2;
  try
  {
    tof_ros::decode_m8001_scan(frame.data(), frame.size());
  }
  catch (const std::runtime_error&)
  {
    rejected = true;
  }
  CHECK(rejected);

  rejected = false;
  try
  {
    tof_ros::decode_m8001_scan(frame.data(), frame.size() - 1);
  }
  catch (const std::runtime_error&)
  {
    rejected = true;
  }
  CHECK(rejected);

  if (failures == 0)
    std::printf("ALL M8001 TESTS PASSED\n");
  else
    std::printf("%d FAILURES\n", failures);
  return failures == 0 ? 0 : 1;
}
