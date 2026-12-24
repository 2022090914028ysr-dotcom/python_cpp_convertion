#include <tof_ros/stream_driver.h>

#include <vector>

namespace asio = boost::asio;

namespace tof_ros
{

StreamDriver::StreamDriver(const std::string& port, uint32_t baud)
  : port_(port), baud_(baud),
    io_(), serial_(io_), timer_(io_), running_(false), open_(false)
{
}

StreamDriver::~StreamDriver()
{
  stop();
}

bool StreamDriver::open()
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

void StreamDriver::start(StreamCallback cb)
{
  if (!open_ || running_)
    return;
  cb_ = cb;
  running_ = true;
  thread_ = std::thread(&StreamDriver::run, this);
}

void StreamDriver::stop()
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

void StreamDriver::run()
{
  Parser parser;
  uint8_t chunk[512];
  while (running_)
  {
    // Block briefly for data; the 200ms timeout lets us observe running_ for
    // prompt shutdown even when the MCU goes silent.
    const size_t got = read_some_timeout(chunk, sizeof(chunk), 200.0);
    if (got == 0)
      continue;

    const std::vector<Frame> frames = parser.feed(chunk, got);
    for (const Frame& f : frames)
    {
      if (f.kind == TOF_DATA && f.channel >= 1 && cb_)
        cb_(f.channel, unpack_sample(f));
    }
  }
}

size_t StreamDriver::read_some_timeout(uint8_t* dst, size_t n, double timeout_ms)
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
