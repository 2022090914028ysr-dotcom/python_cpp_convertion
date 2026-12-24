// GroupAccumulator logic test: mirrors host_read_group.GroupReply without any
// serial I/O. Frames are built directly as structs (CRC/sync is decode()'s job,
// not the accumulator's), so no hardware is needed.
#include <tof_ros/group_driver.h>
#include <tof_ros/protocol.h>

#include <cstdio>

using tof_ros::Frame;
using tof_ros::GroupAccumulator;
using tof_ros::GroupResult;

static int failures = 0;

#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);       \
      ++failures;                                                       \
    }                                                                   \
  } while (0)

static Frame sample_frame(uint16_t seq, uint8_t channel, uint32_t ms,
                          uint16_t distance_raw, uint8_t confidence = 90,
                          uint16_t peak = 100)
{
  Frame f = {};
  f.version = 1;
  f.kind = 0x14;  // GROUP_SAMPLE
  f.sequence = seq;
  f.channel = channel;
  f.flags = 0;
  f.ms = ms;
  f.payload[0] = static_cast<uint8_t>(distance_raw & 0xFF);
  f.payload[1] = static_cast<uint8_t>((distance_raw >> 8) & 0xFF);
  f.payload[2] = confidence;
  f.payload[3] = static_cast<uint8_t>(peak & 0xFF);
  f.payload[4] = static_cast<uint8_t>((peak >> 8) & 0xFF);
  f.payload[5] = 0;
  return f;
}

static Frame done_frame(uint16_t seq, uint32_t ms, uint8_t valid_mask,
                        uint8_t error, uint32_t scan_id)
{
  Frame f = {};
  f.version = 1;
  f.kind = 0x84;  // GROUP_DONE
  f.sequence = seq;
  f.channel = 0;
  f.flags = 0;
  f.ms = ms;
  f.payload[0] = valid_mask;
  f.payload[1] = error;
  f.payload[2] = static_cast<uint8_t>(scan_id & 0xFF);
  f.payload[3] = static_cast<uint8_t>((scan_id >> 8) & 0xFF);
  f.payload[4] = static_cast<uint8_t>((scan_id >> 16) & 0xFF);
  f.payload[5] = static_cast<uint8_t>((scan_id >> 24) & 0xFF);
  return f;
}

static Frame error_frame(uint16_t seq, uint32_t ms, uint8_t error)
{
  Frame f = {};
  f.version = 1;
  f.kind = 0xE4;  // GROUP_ERROR
  f.sequence = seq;
  f.channel = 0;
  f.flags = 0;
  f.ms = ms;
  f.payload[0] = 0;  // valid_mask unused on error
  f.payload[1] = error;
  f.payload[2] = 0;
  f.payload[3] = 0;
  f.payload[4] = 0;
  f.payload[5] = 0;
  return f;
}

int main()
{
  // 1) Valid group: 3 samples + matching done -> ok, samples in channel order.
  {
    GroupAccumulator acc(0x0001, 3);
    GroupResult r;
    CHECK(!acc.accept(sample_frame(0x0001, 1, 1000, 316), r));
    CHECK(!acc.accept(sample_frame(0x0001, 2, 1000, 280), r));
    CHECK(!acc.accept(sample_frame(0x0001, 3, 1000, 469), r));
    CHECK(acc.accept(done_frame(0x0001, 1000, 0x07, 0, 1816), r));
    CHECK(r.ok);
    CHECK(r.sequence == 0x0001);
    CHECK(r.scan_id == 1816);
    CHECK(r.scan_ms == 1000);
    CHECK(r.samples.size() == 3);
    CHECK(r.samples[0].distance_raw == 316);  // ch1
    CHECK(r.samples[1].distance_raw == 280);  // ch2
    CHECK(r.samples[2].distance_raw == 469);  // ch3
    CHECK(r.samples[0].confidence == 90);
    CHECK(r.samples[0].peak == 100);
  }

  // 2) Missing channel -> discard whole group (throws).
  {
    GroupAccumulator acc(0x0002, 3);
    GroupResult r;
    acc.accept(sample_frame(0x0002, 1, 1000, 100), r);
    acc.accept(sample_frame(0x0002, 2, 1000, 100), r);
    bool threw = false;
    try
    {
      acc.accept(done_frame(0x0002, 1000, 0x07, 0, 1), r);
    }
    catch (const std::exception&)
    {
      threw = true;
    }
    CHECK(threw);
  }

  // 3) valid_mask mismatch -> discard whole group.
  {
    GroupAccumulator acc(0x0003, 3);
    GroupResult r;
    acc.accept(sample_frame(0x0003, 1, 1000, 100), r);
    acc.accept(sample_frame(0x0003, 2, 1000, 100), r);
    acc.accept(sample_frame(0x0003, 3, 1000, 100), r);
    bool threw = false;
    try
    {
      acc.accept(done_frame(0x0003, 1000, 0x03, 0, 1), r);  // mask 3 != 7
    }
    catch (const std::exception&)
    {
      threw = true;
    }
    CHECK(threw);
  }

  // 4) Sample timestamp mismatch with done -> discard whole group.
  {
    GroupAccumulator acc(0x0004, 3);
    GroupResult r;
    acc.accept(sample_frame(0x0004, 1, 1000, 100), r);
    acc.accept(sample_frame(0x0004, 2, 2000, 100), r);  // different ms
    acc.accept(sample_frame(0x0004, 3, 1000, 100), r);
    bool threw = false;
    try
    {
      acc.accept(done_frame(0x0004, 1000, 0x07, 0, 1), r);
    }
    catch (const std::exception&)
    {
      threw = true;
    }
    CHECK(threw);
  }

  // 5) GROUP_ERROR -> terminal error result.
  {
    GroupAccumulator acc(0x0005, 3);
    GroupResult r;
    CHECK(acc.accept(error_frame(0x0005, 1000, 2), r));
    CHECK(!r.ok);
    CHECK(!r.error.empty());
  }

  // 6) Wrong-sequence frame is ignored (non-terminal).
  {
    GroupAccumulator acc(0x0006, 3);
    GroupResult r;
    CHECK(!acc.accept(sample_frame(0xFFFF, 1, 1000, 100), r));
  }

  // 7) Out-of-range channel is ignored.
  {
    GroupAccumulator acc(0x0007, 3);
    GroupResult r;
    CHECK(!acc.accept(sample_frame(0x0007, 4, 1000, 100), r));
  }

  // 8) Valid 6-channel group (values captured from a live ttyS3 session with
  //    ok=true, valid_mask=0x3F). Verifies channel ordering and per-channel
  //    distance_raw/confidence/peak survive assembly unchanged.
  {
    GroupAccumulator acc(0x0010, 6);
    GroupResult r;
    const uint32_t ms = 235611;
    CHECK(!acc.accept(sample_frame(0x0010, 1, ms, 451, 85, 17), r));
    CHECK(!acc.accept(sample_frame(0x0010, 2, ms, 482, 85, 19), r));
    CHECK(!acc.accept(sample_frame(0x0010, 3, ms, 1, 100, 7594), r));
    CHECK(!acc.accept(sample_frame(0x0010, 4, ms, 515, 85, 1), r));
    CHECK(!acc.accept(sample_frame(0x0010, 5, ms, 488, 85, 10), r));
    CHECK(!acc.accept(sample_frame(0x0010, 6, ms, 490, 100, 8), r));
    CHECK(acc.accept(done_frame(0x0010, ms, 0x3F, 0, 609), r));
    CHECK(r.ok);
    CHECK(r.sequence == 0x0010);
    CHECK(r.scan_id == 609);
    CHECK(r.scan_ms == ms);
    CHECK(r.samples.size() == 6);
    CHECK(r.samples[0].distance_raw == 451);   // ch1 left
    CHECK(r.samples[1].distance_raw == 482);   // ch2 front
    CHECK(r.samples[2].distance_raw == 1);     // ch3 front (bad reading)
    CHECK(r.samples[3].distance_raw == 515);   // ch4 upright
    CHECK(r.samples[4].distance_raw == 488);   // ch5 right
    CHECK(r.samples[5].distance_raw == 490);   // ch6 front
    CHECK(r.samples[0].confidence == 85);
    CHECK(r.samples[0].peak == 17);
    CHECK(r.samples[2].confidence == 100);
    CHECK(r.samples[2].peak == 7594);
    CHECK(r.samples[3].confidence == 85);
    CHECK(r.samples[3].peak == 1);
  }

  if (failures == 0)
    std::printf("ALL GROUP TESTS PASSED\n");
  else
    std::printf("%d FAILURES\n", failures);
  return failures == 0 ? 0 : 1;
}
