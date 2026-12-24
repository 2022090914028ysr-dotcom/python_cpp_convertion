#include <tof_ros/group_driver.h>

#include <chrono>
#include <stdexcept>

namespace asio = boost::asio;

namespace tof_ros
{

// ---------------------------------------------------------------------------
// GroupAccumulator
// ---------------------------------------------------------------------------
bool GroupAccumulator::accept(const Frame& f, GroupResult& result)
{
  if (f.sequence != sequence_)
    return false;

  if (f.kind == GROUP_SAMPLE && f.channel >= 1 && f.channel <= channels_)
  {
    samples_[f.channel] = f;
    return false;
  }

  if (f.kind == GROUP_ERROR)
  {
    const GroupDone g = unpack_group_done(f);
    result.ok = false;
    result.sequence = sequence_;
    result.scan_id = g.scan_id;
    result.scan_ms = f.ms;
    result.error = "GROUP_ERROR code=" + std::to_string(g.error);
    return true;
  }

  if (f.kind == GROUP_DONE)
  {
    const GroupDone g = unpack_group_done(f);
    const uint8_t expected_mask =
        static_cast<uint8_t>((1u << channels_) - 1u);
    bool complete = (g.valid_mask == expected_mask) && (g.error == 0) &&
                    (samples_.size() == channels_);
    for (const auto& kv : samples_)
      if (kv.second.ms != f.ms)
        complete = false;
    if (!complete)
      throw std::runtime_error(
          "incomplete or inconsistent serial reply; discard entire group");

    result.ok = true;
    result.sequence = sequence_;
    result.scan_id = g.scan_id;
    result.scan_ms = f.ms;
    result.samples.clear();
    result.samples.reserve(channels_);
    for (size_t ch = 1; ch <= channels_; ++ch)
      result.samples.push_back(unpack_sample(samples_.at(ch)));
    return true;
  }

  return false;
}

// ---------------------------------------------------------------------------
// GroupDriver
// ---------------------------------------------------------------------------
GroupDriver::GroupDriver(const std::string& port, uint32_t baud, size_t channels,
                         double request_interval, double timeout)
  : port_(port), baud_(baud), channels_(channels),
    request_interval_(request_interval), timeout_(timeout),
    io_(), serial_(io_), timer_(io_), running_(false), open_(false)
{
}

GroupDriver::~GroupDriver()
{
  stop();
}

bool GroupDriver::open()
{
  try
  {
    serial_.open(port_);
    serial_.set_option(asio::serial_port_base::baud_rate(baud_));
    serial_.set_option(asio::serial_port_base::character_size(8));
    serial_.set_option(asio::serial_port_base::parity(
        asio::serial_port_base::parity::none));
    serial_.set_option(asio::serial_port_base::stop_bits(
        asio::serial_port_base::stop_bits::one));
    serial_.set_option(asio::serial_port_base::flow_control(
        asio::serial_port_base::flow_control::none));
    open_ = true;
  }
  catch (const std::exception&)
  {
    open_ = false;
  }
  return open_;
}

void GroupDriver::start(GroupCallback cb)
{
  if (!open_ || running_)
    return;
  cb_ = cb;
  running_ = true;
  thread_ = std::thread(&GroupDriver::run, this);
}

void GroupDriver::stop()
{
  running_ = false;
  try
  {
    if (serial_.is_open())
    {
      boost::system::error_code ec;
      serial_.cancel(ec);
      serial_.close(ec);
    }
  }
  catch (...)
  {
  }
  if (thread_.joinable())
    thread_.join();
}

void GroupDriver::run()
{
  uint16_t sequence = 0;
  while (running_)
  {
    const auto started = std::chrono::steady_clock::now();

    GroupResult result;
    request_group(sequence, result);
    if (result.ok && cb_)
      cb_(result);

    sequence = static_cast<uint16_t>((sequence + 1) & 0xFFFF);

    // Throttle to request_interval_, checking running_ for prompt stop.
    while (running_)
    {
      const auto now = std::chrono::steady_clock::now();
      const double elapsed_ms =
          std::chrono::duration<double, std::milli>(now - started).count();
      if (elapsed_ms >= request_interval_ * 1000.0)
        break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }
}

void GroupDriver::request_group(uint16_t sequence, GroupResult& result)
{
  GroupAccumulator acc(sequence, channels_);
  Parser parser;

  const uint8_t zero6[6] = {0, 0, 0, 0, 0, 0};
  const std::vector<uint8_t> req = encode(REQUEST_GROUP, sequence, 0, 0, 0, zero6);

  boost::system::error_code ec;
  boost::asio::write(serial_, boost::asio::buffer(req), ec);
  if (ec)
  {
    result.ok = false;
    result.sequence = sequence;
    result.error = "write: " + ec.message();
    return;
  }

  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(
                            static_cast<long long>(timeout_ * 1000.0));
  while (std::chrono::steady_clock::now() < deadline)
  {
    const auto now = std::chrono::steady_clock::now();
    const double remaining_ms =
        std::chrono::duration<double, std::milli>(deadline - now).count();
    if (remaining_ms <= 0.0)
      break;

    uint8_t chunk[512];
    const size_t got = read_some_timeout(chunk, sizeof(chunk), remaining_ms);
    if (got == 0)
      continue;

    const std::vector<Frame> frames = parser.feed(chunk, got);
    for (const Frame& f : frames)
    {
      try
      {
        if (acc.accept(f, result))
          return;  // terminal: ok or error already set
      }
      catch (const std::exception& e)
      {
        // Mirror Python ValueError: discard the whole group.
        result.ok = false;
        result.sequence = sequence;
        result.error = e.what();
        return;
      }
    }
  }

  result.ok = false;
  result.sequence = sequence;
  result.error = "timeout";
}

size_t GroupDriver::read_some_timeout(uint8_t* dst, size_t n, double timeout_ms)
{
  boost::system::error_code ec;
  size_t got = 0;
  std::atomic<bool> done{false};

  timer_.expires_from_now(
      std::chrono::milliseconds(static_cast<long long>(timeout_ms)));
  timer_.async_wait([&](const boost::system::error_code& e) {
    if (!e)
      serial_.cancel();
  });

  serial_.async_read_some(asio::buffer(dst, n),
                          [&](const boost::system::error_code& e, size_t s) {
                            if (!e)
                              got = s;
                            done = true;
                          });

  io_.restart();
  while (io_.run_one() > 0 && !done.load())
  {
  }
  try
  {
    timer_.cancel();
  }
  catch (...)
  {
  }
  return got;
}

}  // namespace tof_ros
