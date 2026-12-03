/* Linux I2C-SHTP bring-up example. SPDX-License-Identifier: MIT */
#include <bno08x/bno085.hpp>
#include <bno08x/linux_i2c_hal.hpp>

#include <algorithm>
#include <csignal>
#include <iostream>
#include <limits>
#include <system_error>
#include <thread>

namespace {
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }

void usage() {
  std::cout << "Usage: cpp_i2c_imu --i2c /dev/i2c-N --gpiochip /dev/gpiochipN --hintn OFFSET\n"
               "                   [--address 0x4a|0x4b] [--identify-only | --seconds 10] [--verbose]\n"
               "                   [--nrst OFFSET] [--nrst-open-drain] [--reset-wait-ms 0]\n"
               "                   [--interval-ms 20]\n"
               "I2C-SHTP: PS0/PS1 LOW at reset; active-low INT/HINTN required.\n"
               "--nrst: pulse the specified reset GPIO at startup (same chip as HINTN, push-pull\n"
               "        by default; add --nrst-open-drain only on open-drain-capable pins).\n"
               "        Without --nrst, reset is external and NRST is not requested.\n"
               "--reset-wait-ms: optional settle delay after releasing NRST, 0..5000 ms (default 0 ms).\n"
               "--identify-only: decode product IDs without enabling any sensor reports.\n"
               "--interval-ms: rotation-vector report interval, 10..1000 ms (default 20 ms).\n";
}

int number(const std::string& value, int base) {
  std::size_t end = 0;
  const long n = std::stol(value, &end, base);
  if (end != value.size() || n < 0 || n > std::numeric_limits<int>::max())
    throw std::invalid_argument("invalid number: " + value);
  return static_cast<int>(n);
}
}  // namespace

int main(int argc, char** argv) {
  bno08x::LinuxI2cHalConfig i2c;
  i2c.gpio_chip_path.clear();  // require an explicit chip in this CLI
  int seconds = 10, interval_ms = 20;
  bool identify_only = false;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "-h" || arg == "--help") { usage(); return 0; }
      if (arg == "--identify-only") { identify_only = true; continue; }
      if (arg == "--verbose") { i2c.verbose_bring_up = true; continue; }
      if (arg == "--nrst-open-drain") { i2c.reset_open_drain = true; continue; }
      if (i + 1 >= argc) throw std::invalid_argument("missing value for " + arg);
      const std::string value = argv[++i];
      if (arg == "--i2c") i2c.device_path = value;
      else if (arg == "--gpiochip") i2c.gpio_chip_path = value;
      else if (arg == "--hintn") i2c.hintn_line_offset = number(value, 10);
      else if (arg == "--nrst") i2c.nrst_line_offset = number(value, 10);
      else if (arg == "--reset-wait-ms") i2c.reset_release_wait = std::chrono::milliseconds(number(value, 10));
      else if (arg == "--address") i2c.address = static_cast<unsigned>(number(value, 0));
      else if (arg == "--seconds") seconds = number(value, 10);
      else if (arg == "--interval-ms") interval_ms = number(value, 10);
      else throw std::invalid_argument("unknown option: " + arg);
    }
    if (seconds < 1 || seconds > 600) throw std::invalid_argument("--seconds must be 1..600");
    if (interval_ms < 10 || interval_ms > 1000)
      throw std::invalid_argument("--interval-ms must be 10..1000");
    i2c.validate();
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    usage();
    return 2;
  }

  try {
    auto hal = std::make_unique<bno08x::LinuxI2cHal>(i2c);
    hal->open();
    const bool auto_reset = i2c.nrst_line_offset >= 0;
    std::cout << "I2C open: " << hal->describe() << '\n'
              << (auto_reset ? "Pulsing NRST automatically; waiting for the hub to boot.\n"
                             : "If not freshly reset, reset the breakout externally now. No Enter needed.\n")
              << std::flush;
    bno08x::Bno085::Config config;
    config.name = "i2c_imu";
    config.hardware_reset_on_open = auto_reset;
    config.reset_recovery_on_open = false;
    config.read_product_ids_on_open = config.enable_default_stream_set = false;
    // Drive service in this diagnostic so it can time failures and avoid a
    // background thread retrying a failed header read while HINTN stays low.
    config.use_internal_service_thread = config.auto_start_service_thread = false;
    config.advert_timeout = auto_reset ? 5s : 30s;
    bno08x::Bno085 device(std::move(hal), config);
    device.open();
    // Require product IDs before requesting reports, rather than swallowing a
    // failed optional startup query or treating a bus ACK as proof of SH-2.
    std::cout << device.getProductIds().summary() << std::endl;
    if (identify_only) return 0;
    std::signal(SIGINT, stop);
    std::signal(SIGTERM, stop);
    const auto startup = device.statistics();
    std::cout << "Requesting rotation-vector reports every " << interval_ms << " ms" << std::endl;
    const auto interval = std::chrono::milliseconds(interval_ms);
    device.enableSensor(bno08x::SensorId::RotationVector, interval);

    const auto start = Clock::now();
    const auto deadline = start + std::chrono::seconds(seconds);
    auto last_fresh = start;
    auto next_print = start;
    const auto gap_limit = std::max(500ms, 3 * interval);
    const auto startup_limit = std::max(2000ms, gap_limit);
    bno08x::Nanoseconds last_stamp{};
    unsigned fresh_samples = 0, service_errors = 0;
    bool stalled = false;
    int last_errno = 0;
    const auto ms = [](Clock::duration dur) {
      return std::chrono::duration_cast<std::chrono::milliseconds>(dur).count();
    };
    while (running && Clock::now() < deadline) {
      bool io_failed = false;
      try {
        device.service(5ms);
      } catch (const std::system_error& error) {
        io_failed = true;
        last_errno = error.code().value();
        ++service_errors;
        if (service_errors <= 4) {
          const auto after_error = device.statistics();
          std::cerr << "I2C service error at +" << ms(Clock::now() - start)
                    << " ms (sensor events=" << after_error.sensor_events - startup.sensor_events
                    << ", errno=" << last_errno << "): " << error.what() << '\n';
        } else if (service_errors == 5) {
          std::cerr << "Further I2C service errors suppressed; see summary counters\n";
        }
      }
      const auto now = Clock::now();
      const auto gap = now - last_fresh;
      stalled = gap >= (fresh_samples ? gap_limit : startup_limit);
      if (const auto sample = device.rotationVector();
          sample && (!fresh_samples || sample->host_timestamp != last_stamp)) {
        ++fresh_samples;
        last_stamp = sample->host_timestamp;
        last_fresh = now;
        if (now >= next_print) {
          const auto& q = sample->quaternion;
          std::cout << "q(w,x,y,z)=" << q.w << ',' << q.x << ',' << q.y << ',' << q.z << std::endl;
          next_print = now + 100ms;
        }
      }
      if (stalled) {
        std::cerr << "I2C stream stalled: no fresh rotation-vector report for " << ms(gap) << " ms\n";
        break;
      }
      if (io_failed) std::this_thread::sleep_for(10ms);
    }
    const auto end = Clock::now();
    const auto stats = device.statistics();
    const auto runtime_resets = stats.reset_count - startup.reset_count;
    std::cout << "I2C summary: SHTP RX=" << stats.shtp_transfers_read
              << " TX=" << stats.shtp_transfers_written
              << " sensor events=" << stats.sensor_events - startup.sensor_events
              << " fresh_samples=" << fresh_samples
              << " elapsed_ms=" << ms(end - start)
              << " last_sample_ms=" << (fresh_samples ? ms(last_fresh - start) : -1)
              << " read errors=" << stats.read_errors << " write errors=" << stats.write_errors
              << " service_errors=" << service_errors << " last_errno=" << last_errno
              << " stream_resets=" << runtime_resets << '\n';
    device.close();
    if (!running) return 130;
    if (!fresh_samples || stalled || service_errors || stats.read_errors || stats.write_errors || runtime_resets) {
      std::cerr << "I2C stream did not pass: missing/stalled reports, transport errors or a reset\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "I2C bring-up failed: " << error.what() << '\n';
    return 1;
  }
}
