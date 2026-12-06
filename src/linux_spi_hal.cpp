/* Linux spidev / libgpiod transport. SPDX-License-Identifier: MIT */
#include <bno08x/linux_spi_hal.hpp>
#include "shtp_framing.hpp"
#include <gpiod.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

namespace bno08x {
namespace {
[[noreturn]] void fail(const std::string& message) {
  throw std::system_error(errno ? errno : EIO, std::system_category(), message);
}
std::uint32_t clockUs() noexcept {
  return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count());
}
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
using Settings = std::unique_ptr<gpiod_line_settings, decltype(&gpiod_line_settings_free)>;
using LineConfig = std::unique_ptr<gpiod_line_config, decltype(&gpiod_line_config_free)>;
using RequestConfig = std::unique_ptr<gpiod_request_config, decltype(&gpiod_request_config_free)>;
#endif
}

struct LinuxSpiHal::Impl {
  explicit Impl(Config config) : cfg(std::move(config)) {}
  ~Impl() { release(); }
  Config cfg;
  mutable std::mutex mutex;
  mutable std::mutex stats_mutex;
  Statistics stats;
  std::atomic<int> last_errno{0};
  int fd{-1};
  gpiod_chip* chip{nullptr};
  bool opened{false};
  unsigned diagnostic_lines{0};
  std::array<std::uint8_t, shtp::kMaxTransferIn> staged_packet{};
  unsigned staged_size{0};
  std::uint32_t staged_timestamp{0};
  void diagnostic(const char* phase, const std::uint8_t* header = nullptr) noexcept {
    if (!cfg.verbose_bring_up) return;
    if (diagnostic_lines > 32) return;
    if (diagnostic_lines++ == 32) {
      std::fprintf(stderr, "bno08x: further transport diagnostics suppressed for this session\n");
      return;
    }
    if (header) {
      std::fprintf(stderr, "bno08x: %s: %s header=%02x %02x %02x %02x\n",
          cfg.spidev_path.c_str(), phase, static_cast<unsigned>(header[0]),
          static_cast<unsigned>(header[1]), static_cast<unsigned>(header[2]),
          static_cast<unsigned>(header[3]));
    } else {
      std::fprintf(stderr, "bno08x: %s: %s\n", cfg.spidev_path.c_str(), phase);
    }
  }
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
  gpiod_line_request* hint{nullptr};
  gpiod_line_request* reset{nullptr};
  gpiod_line_request* wake{nullptr};
  gpiod_edge_event_buffer* events{nullptr};
#else
  gpiod_line* hint{nullptr};
  gpiod_line* reset{nullptr};
  gpiod_line* wake{nullptr};
  bool hint_requested{false};
  bool reset_requested{false};
  bool wake_requested{false};
#endif
  void bump(std::uint64_t Statistics::* field, std::uint64_t n = 1) {
    std::lock_guard<std::mutex> lock(stats_mutex);
    stats.*field += n;
  }
  // Always release requests before their parent chip; works at any open stage.
  void release() noexcept {
    opened = false;
    staged_size = 0;
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    if (hint) gpiod_line_request_release(hint);
    if (reset) gpiod_line_request_release(reset);
    if (wake) gpiod_line_request_release(wake);
    if (events) gpiod_edge_event_buffer_free(events);
    events = nullptr;
#else
    if (hint_requested) gpiod_line_release(hint);
    if (reset_requested) gpiod_line_release(reset);
    if (wake_requested) gpiod_line_release(wake);
    hint_requested = reset_requested = wake_requested = false;
#endif
    hint = nullptr; reset = nullptr; wake = nullptr;
    if (chip) gpiod_chip_close(chip);
    chip = nullptr;
    if (fd >= 0) ::close(fd);
    fd = -1;
  }
  bool hasWake() const noexcept {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    return wake != nullptr;
#else
    return wake_requested;
#endif
  }
  int level() const {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    return hint ? gpiod_line_request_get_value(hint, cfg.hintn_line_offset) : -1;
#else
    return hint_requested ? gpiod_line_get_value(hint) : -1;
#endif
  }
  void drive(bool asserted) {
    if (!cfg.control_reset) throw std::logic_error("NRST is externally owned (control_reset=false)");
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    int rc = gpiod_line_request_set_value(reset, cfg.nrst_line_offset,
        asserted ? GPIOD_LINE_VALUE_INACTIVE : GPIOD_LINE_VALUE_ACTIVE);
#else
    int rc = gpiod_line_set_value(reset, asserted ? 0 : 1);
#endif
    if (rc < 0) fail("drive NRST on " + cfg.gpio_chip_path);
  }
  int setWake(bool asserted) noexcept {
    if (!hasWake()) return 0;
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    return gpiod_line_request_set_value(wake, static_cast<unsigned>(cfg.wake_line_offset),
        asserted ? GPIOD_LINE_VALUE_INACTIVE : GPIOD_LINE_VALUE_ACTIVE);
#else
    return gpiod_line_set_value(wake, asserted ? 0 : 1);
#endif
  }
  void driveWake(bool asserted) {
    if (setWake(asserted) < 0) fail("drive PS0/WAKE on " + cfg.gpio_chip_path);
  }
  void waitReady(std::chrono::milliseconds timeout, const char* phase) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    for (;;) {
      const int value = level();
      if (value < 0) fail("read HINTN while waiting for " + std::string(phase));
      if (value == 0) return;
      if (std::chrono::steady_clock::now() >= deadline) {
        last_errno.store(ETIMEDOUT);
        throw std::system_error(ETIMEDOUT, std::system_category(),
            "HINTN stayed HIGH before " + std::string(phase) +
            " on " + cfg.spidev_path +
            (hasWake() ? " even after asserting PS0/WAKE"
                       : "; PS0/WAKE is not controlled by this HAL"));
      }
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
  }
  void readBytes(std::uint8_t* buffer, unsigned length) {
    // NULL TX is specified to clock zeros, but some controllers select a
    // different path for RX-only transfers. Use explicit full-duplex buffers
    // to match the reference driver's physical transaction shape.
    const std::vector<std::uint8_t> zeros(length, 0);
    spi_ioc_transfer segment{};
    segment.tx_buf = reinterpret_cast<std::uintptr_t>(zeros.data());
    segment.rx_buf = reinterpret_cast<std::uintptr_t>(buffer);
    segment.len = length;
    segment.speed_hz = cfg.max_speed_hz;
    segment.bits_per_word = 8;
    transfer(&segment, 1, length);  // Separate TX/RX storage; CS releases afterwards.
  }
  unsigned edges(std::chrono::nanoseconds timeout, unsigned maximum) {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    int ready = gpiod_line_request_wait_edge_events(hint, timeout.count());
    if (ready < 0) fail("wait HINTN edge");
    if (!ready) return 0;
    int n = gpiod_line_request_read_edge_events(hint, events,
        std::min(maximum, cfg.event_batch_size));
#else
    timespec ts{};
    ts.tv_sec = static_cast<time_t>(timeout.count() / 1000000000);
    ts.tv_nsec = static_cast<long>(timeout.count() % 1000000000);
    int ready = gpiod_line_event_wait(hint, &ts);
    if (ready < 0) fail("wait HINTN edge");
    if (!ready) return 0;
    std::vector<gpiod_line_event> buffer(std::min(maximum, cfg.event_batch_size));
    int n = gpiod_line_event_read_multiple(hint, buffer.data(),
                                          static_cast<unsigned>(buffer.size()));
#endif
    if (n < 0) fail("read HINTN edge events");
    return static_cast<unsigned>(n);
  }
  long transfer(spi_ioc_transfer* segments, unsigned count, unsigned expected) {
    long n = ::ioctl(fd, SPI_IOC_MESSAGE(count), segments);
    if (n < 0) {
      last_errno.store(errno);
      fail("SPI_IOC_MESSAGE on " + cfg.spidev_path);
    }
    if (static_cast<unsigned long>(n) != expected)
      throw std::runtime_error("Short SPI transfer on " + cfg.spidev_path);
    return n;
  }
};

bool LinuxSpiHalConfig::validate(std::string& warnings) const {
  warnings.clear();
  if (spidev_path.empty() || gpio_chip_path.empty())
    throw std::invalid_argument("SPI and gpiochip paths must not be empty");
  if (hintn_line_offset > 1024 || (control_reset && nrst_line_offset > 1024))
    throw std::invalid_argument("GPIO offsets must be <= 1024");
  if (wake_line_offset < -1 || wake_line_offset > 1024)
    throw std::invalid_argument("wake_line_offset must be -1 or 0..1024");
  if (control_reset && hintn_line_offset == nrst_line_offset && hintn_line_name == nrst_line_name)
    throw std::invalid_argument("HINTN and NRST must be distinct lines");
  if (wake_line_offset >= 0) {
    const auto wake_off = static_cast<unsigned>(wake_line_offset);
    if (wake_off == hintn_line_offset && wake_line_name == hintn_line_name)
      throw std::invalid_argument("WAKE and HINTN must be distinct lines");
    if (control_reset && wake_off == nrst_line_offset && wake_line_name == nrst_line_name)
      throw std::invalid_argument("WAKE and NRST must be distinct lines");
  }
  if (max_speed_hz < kSpeedFloorHz || max_speed_hz > kSpeedHardLimitHz)
    throw std::invalid_argument("SPI speed outside supported range");
  if (read_mode != SpiReadMode::HeaderPeek && read_mode != SpiReadMode::FixedWindow)
    throw std::invalid_argument("Invalid SPI read_mode");
  if (read_window_bytes < 4 || read_window_bytes > shtp::kMaxTransferIn - 4)
    throw std::invalid_argument("read_window_bytes must be 4..1020");
  if (io_ready_timeout.count() < 0 || io_ready_timeout.count() > 1000)
    throw std::invalid_argument("io_ready_timeout must be 0..1000 ms");
  if (spi_mode > 3 || (!allow_non_mode3 && spi_mode != 3))
    throw std::invalid_argument("BNO08x requires SPI mode 3");
  if (bits_per_word != 8 || lsb_first)
    throw std::invalid_argument("SHTP requires 8-bit MSB-first SPI");
  if (reset_assert_ms < 18 || reset_assert_ms > 10000 || reset_release_wait_ms > 10000)
    throw std::invalid_argument("Invalid reset timings (assert 18..10000 ms)");
  if (event_batch_size < 2 || event_batch_size > 4096)
    throw std::invalid_argument("event_batch_size must be 2..4096");
  if (idle_sleep_us > 5000 || boot_wait_timeout.count() < 0 || boot_wait_timeout.count() > 10000)
    throw std::invalid_argument("Invalid idle or boot timeout");
#if BNO08X_GPIOD_VERSION_MAJOR < 2
  if (!hintn_line_name.empty() || !nrst_line_name.empty() || !wake_line_name.empty())
    warnings = "libgpiod v1 uses numeric offsets instead of line names";
#endif
  return !warnings.empty();
}
LinuxSpiHal::Config LinuxSpiHal::defaultConfig() noexcept { return Config{}; }
LinuxSpiHal::Config LinuxSpiHal::raspberryPiConfig() noexcept {
  Config c; c.spidev_path = "/dev/spidev0.0";
  c.hintn_line_offset = 17; c.nrst_line_offset = 27;
  return c;
}
LinuxSpiHal::LinuxSpiHal(Config cfg) : impl_(std::make_unique<Impl>(std::move(cfg))) {
  std::string warnings; impl_->cfg.validate(warnings);
}
LinuxSpiHal::~LinuxSpiHal() { close(); }
LinuxSpiHal::LinuxSpiHal(LinuxSpiHal&&) noexcept = default;
LinuxSpiHal& LinuxSpiHal::operator=(LinuxSpiHal&&) noexcept = default;

void LinuxSpiHal::open() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->opened) return;
  impl_->release();
  impl_->diagnostic_lines = 0;
  impl_->last_errno.store(0);
  auto& c = impl_->cfg;
  try {
    impl_->chip = gpiod_chip_open(c.gpio_chip_path.c_str());
    if (!impl_->chip) fail("gpiod_chip_open " + c.gpio_chip_path);
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    auto request = [&](bool output, bool open_drain, unsigned& offset, const std::string& name) {
      if (!name.empty()) {
        int value = gpiod_chip_get_line_offset_from_name(impl_->chip, name.c_str());
        if (value < 0) fail("resolve GPIO " + name);
        offset = static_cast<unsigned>(value);
      }
      Settings settings(gpiod_line_settings_new(), gpiod_line_settings_free);
      LineConfig lines(gpiod_line_config_new(), gpiod_line_config_free);
      RequestConfig rc(gpiod_request_config_new(), gpiod_request_config_free);
      if (!settings || !lines || !rc) fail("allocate GPIO configuration");
      if (gpiod_line_settings_set_direction(settings.get(), output ?
            GPIOD_LINE_DIRECTION_OUTPUT : GPIOD_LINE_DIRECTION_INPUT) < 0)
        fail("set GPIO direction");
      if (output) {
        if (gpiod_line_settings_set_output_value(settings.get(), GPIOD_LINE_VALUE_ACTIVE) < 0)
          fail("set GPIO initial value");
        if (open_drain && gpiod_line_settings_set_drive(settings.get(), GPIOD_LINE_DRIVE_OPEN_DRAIN) < 0)
          fail("set GPIO drive");
      } else {
        if (gpiod_line_settings_set_bias(settings.get(), GPIOD_LINE_BIAS_PULL_UP) < 0 ||
            gpiod_line_settings_set_edge_detection(settings.get(), GPIOD_LINE_EDGE_FALLING) < 0)
          fail("set HINTN falling edge and pull-up");
        gpiod_line_settings_set_debounce_period_us(settings.get(), c.hintn_debounce_us);
      }
      if (gpiod_line_config_add_line_settings(lines.get(), &offset, 1, settings.get()) < 0)
        fail("add GPIO settings");
      gpiod_request_config_set_consumer(rc.get(), c.gpio_consumer.c_str());
      gpiod_request_config_set_event_buffer_size(rc.get(), c.event_batch_size);
      auto* result = gpiod_chip_request_lines(impl_->chip, rc.get(), lines.get());
      if (!result) fail("request GPIO line " + std::to_string(offset));
      return result;
    };
    if (c.control_reset) impl_->reset = request(true, c.reset_open_drain, c.nrst_line_offset, c.nrst_line_name);
    if (c.wake_line_offset >= 0) {
      unsigned wake_off = static_cast<unsigned>(c.wake_line_offset);
      impl_->wake = request(true, false, wake_off, c.wake_line_name);
      c.wake_line_offset = static_cast<int>(wake_off);
    }
    impl_->hint = request(false, false, c.hintn_line_offset, c.hintn_line_name);
    impl_->events = gpiod_edge_event_buffer_new(c.event_batch_size);
    if (!impl_->events) fail("allocate edge buffer");
#else
    if (c.control_reset) {
      impl_->reset = gpiod_chip_get_line(impl_->chip, c.nrst_line_offset);
      if (!impl_->reset) fail("get NRST line");
      if (gpiod_line_request_output_flags(impl_->reset, c.gpio_consumer.c_str(),
          c.reset_open_drain ? GPIOD_LINE_REQUEST_FLAG_OPEN_DRAIN : 0, 1) < 0)
        fail("request NRST");
      impl_->reset_requested = true;
    }
    if (c.wake_line_offset >= 0) {
      impl_->wake = gpiod_chip_get_line(impl_->chip, static_cast<unsigned>(c.wake_line_offset));
      if (!impl_->wake) fail("get PS0/WAKE line");
      if (gpiod_line_request_output_flags(impl_->wake, c.gpio_consumer.c_str(), 0, 1) < 0)
        fail("request PS0/WAKE");
      impl_->wake_requested = true;
    }
    impl_->hint = gpiod_chip_get_line(impl_->chip, c.hintn_line_offset);
    if (!impl_->hint) fail("get HINTN line");
    if (gpiod_line_request_falling_edge_events_flags(impl_->hint, c.gpio_consumer.c_str(),
        GPIOD_LINE_REQUEST_FLAG_BIAS_PULL_UP) < 0) fail("request HINTN");
    impl_->hint_requested = true;
#endif
    impl_->fd = ::open(c.spidev_path.c_str(), O_RDWR | O_CLOEXEC);
    if (impl_->fd < 0) fail("open " + c.spidev_path);
    std::uint32_t mode = c.spi_mode;
    if (::ioctl(impl_->fd, SPI_IOC_WR_MODE32, &mode) < 0) fail("set SPI mode");
    std::uint32_t actual = 0;
    if (::ioctl(impl_->fd, SPI_IOC_RD_MODE32, &actual) < 0) fail("read SPI mode");
    if (actual != mode) throw std::runtime_error("SPI mode readback mismatch");
    auto speed = c.max_speed_hz;
    if (::ioctl(impl_->fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) < 0) fail("set SPI speed");
    if (::ioctl(impl_->fd, SPI_IOC_WR_BITS_PER_WORD, &c.bits_per_word) < 0) fail("set SPI word size");
    impl_->opened = true;
    impl_->bump(&Statistics::open_count);
    impl_->diagnostic(c.control_reset ? "opened; read TX=zeros; NRST released HIGH, no implicit reset" :
                                      "opened; read TX=zeros; external reset, NRST not requested");
  } catch (...) { impl_->release(); throw; }
}
void LinuxSpiHal::close() noexcept {
  if (!impl_) return;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->release();
}
bool LinuxSpiHal::isOpen() const noexcept {
  if (!impl_) return false;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->opened;
}
const LinuxSpiHalConfig& LinuxSpiHal::config() const noexcept { return impl_->cfg; }
std::string LinuxSpiHal::describe() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  std::string out = "linux_spi{" + impl_->cfg.spidev_path + ", " + impl_->cfg.gpio_chip_path;
  if (impl_->cfg.wake_line_offset >= 0) {
    out += ", WAKE=" + std::to_string(impl_->cfg.wake_line_offset);
  }
  out += "}";
  return out;
}
bool LinuxSpiHal::dataReady() const noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->opened && (impl_->staged_size > 0 || impl_->level() == 0);
}
int LinuxSpiHal::read(std::uint8_t* buffer, unsigned len, std::uint32_t& timestamp) {
  std::unique_lock<std::mutex> lock(impl_->mutex);
  if (!impl_->opened) return 0;
  if (!buffer || len < 4) return status::kBadParam;
  if (impl_->staged_size > 0) {
    if (impl_->staged_size > len) return status::kBadParam;
    const unsigned n = impl_->staged_size;
    std::memcpy(buffer, impl_->staged_packet.data(), n);
    timestamp = impl_->staged_timestamp;
    impl_->staged_size = 0;
    impl_->bump(&Statistics::shtp_transfers_read);
    impl_->bump(&Statistics::shtp_bytes_read, n);
    return static_cast<int>(n);
  }
  int level = impl_->level();
  if (level < 0) fail("read HINTN");
  if (level) {
    auto pause = impl_->cfg.idle_sleep_us;
    lock.unlock();
    std::this_thread::sleep_for(std::chrono::microseconds(pause));
    return 0;
  }
  std::array<std::uint8_t, 4> header{};
  const auto now = clockUs();
  try {
    if (impl_->cfg.read_mode == SpiReadMode::HeaderPeek) {
      impl_->readBytes(header.data(), 4);
      impl_->diagnostic("peek", header.data());
      const auto first = detail::decodeHeader(header.data());
      if (!first.well_formed || first.channel >= 6) {
        impl_->bump(&Statistics::malformed_headers);
        return 0;
      }
      if (first.length > len) {
        impl_->bump(&Statistics::payload_too_large);
        throw std::runtime_error("SHTP header exceeds caller receive capacity");
      }
      if (first.length == 4) {
        std::memcpy(buffer, header.data(), 4);
        timestamp = now;
        impl_->bump(&Statistics::shtp_transfers_read);
        impl_->bump(&Statistics::shtp_bytes_read, 4);
        return 4;
      }
      // This is a NEW CS assertion, so the device repeats its header. Never
      // append it as if it were a payload-only tail of the peek transaction.
      impl_->waitReady(impl_->cfg.io_ready_timeout, "repeated SPI packet read");
      std::vector<std::uint8_t> packet(first.length);
      impl_->readBytes(packet.data(), static_cast<unsigned>(packet.size()));
      impl_->diagnostic("packet", packet.data());
      const auto repeated = detail::decodeHeader(packet.data());
      if (!repeated.well_formed || repeated.channel != first.channel ||
          repeated.length > packet.size() ||
          (repeated.sequence != first.sequence && repeated.sequence !=
              static_cast<std::uint8_t>(first.sequence + 1u))) {
        impl_->bump(&Statistics::malformed_headers);
        throw std::runtime_error("Invalid or changed repeated SHTP header after SPI peek");
      }
      if (repeated.continuation && repeated.length == first.length &&
          repeated.sequence == static_cast<std::uint8_t>(first.sequence + 1u)) {
        // SHTP §2.3.1 consumes a sequence number for the 4-byte peek transfer;
        // deliver the peek header first and stage the continuation transfer so
        // CEVA's SHTP assembler sees exact sequence continuity.
        std::memcpy(impl_->staged_packet.data(), packet.data(), repeated.length);
        impl_->staged_size = repeated.length;
        impl_->staged_timestamp = now;
        std::memcpy(buffer, header.data(), 4);
        timestamp = now;
        impl_->bump(&Statistics::shtp_transfers_read);
        impl_->bump(&Statistics::shtp_bytes_read, 4);
        return 4;
      }
      // Use the repeated header's own length/sequence/continuation, not stale
      // peek metadata. A shorter repeated length is allowed by the protocol.
      std::memcpy(buffer, packet.data(), repeated.length);
      timestamp = now;
      impl_->bump(&Statistics::shtp_transfers_read);
      impl_->bump(&Statistics::shtp_bytes_read, repeated.length);
      return repeated.length;
    }

    // One contiguous full-duplex transfer removes the controller's internal
    // header/payload segment boundary. Length remains fixed before the ioctl.
    std::vector<std::uint8_t> packet(4 + impl_->cfg.read_window_bytes);
    impl_->readBytes(packet.data(), static_cast<unsigned>(packet.size()));
    impl_->diagnostic("fixed-window/one-transfer", packet.data());
    const auto h = detail::decodeHeader(packet.data());
    if (!h.well_formed || h.channel >= 6) {
      impl_->bump(&Statistics::malformed_headers); return 0;
    }
    if (h.length > len || h.length > packet.size()) {
      impl_->bump(&Statistics::payload_too_large);
      throw std::runtime_error("SHTP payload exceeds configured SPI receive window; reset and increase read_window_bytes");
    }
    std::memcpy(buffer, packet.data(), h.length);
    timestamp = now;
    impl_->bump(&Statistics::shtp_transfers_read);
    impl_->bump(&Statistics::shtp_bytes_read, h.length);
    return h.length;
  } catch (const std::exception& error) {
    impl_->diagnostic(error.what());
    impl_->bump(&Statistics::read_errors);
    throw;
  }
}
int LinuxSpiHal::write(const std::uint8_t* data, unsigned len) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->opened) return status::kError;
  if (!data || len < 4 || len > shtp::kMaxTransferOut) return status::kBadParam;
  if (impl_->staged_size > 0) return 0;  // service staged RX transfer first
  std::vector<std::uint8_t> rx(len, 0);
  spi_ioc_transfer segment{};
  segment.tx_buf = reinterpret_cast<std::uintptr_t>(data);
  segment.rx_buf = reinterpret_cast<std::uintptr_t>(rx.data());
  segment.len = len; segment.speed_hz = impl_->cfg.max_speed_hz;
  segment.bits_per_word = 8; segment.cs_change = 0;
  struct WakeGuard {
    Impl* impl;
    bool active{false};
    ~WakeGuard() {
      if (active) static_cast<void>(impl->setWake(false));
    }
  } wake_guard{impl_.get(), false};
  try {
    if (impl_->hasWake()) {
      const int lvl = impl_->level();
      if (lvl < 0) fail("read HINTN before SPI write");
      if (lvl != 0) {
        impl_->driveWake(true);
        wake_guard.active = true;
      }
    }
    impl_->waitReady(impl_->cfg.io_ready_timeout, "SPI write");
    impl_->transfer(&segment, 1, len);
    if (wake_guard.active) {
      wake_guard.active = false;
      impl_->driveWake(false);
    }
    const auto rx_hdr = detail::decodeHeader(rx.data());
    if (rx_hdr.well_formed && rx_hdr.channel < 6) {
      const unsigned rx_len = std::min<unsigned>(len, rx_hdr.length);
      std::memcpy(impl_->staged_packet.data(), rx.data(), rx_len);
      impl_->staged_size = rx_len;
      impl_->staged_timestamp = clockUs();
      impl_->diagnostic("write-rx", rx.data());
    }
    impl_->bump(&Statistics::shtp_transfers_written);
    impl_->bump(&Statistics::shtp_bytes_written, len);
    std::this_thread::sleep_for(std::chrono::microseconds(impl_->cfg.write_guard_us));
    return static_cast<int>(len);
  } catch (const std::exception& error) {
    impl_->diagnostic(error.what());
    impl_->bump(&Statistics::write_errors);
    throw;
  }
}
std::uint32_t LinuxSpiHal::getTimeUs() const noexcept { return clockUs(); }
void LinuxSpiHal::reset() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (!impl_->opened) throw std::runtime_error("reset on closed LinuxSpiHal");
  impl_->staged_size = 0;
  if (impl_->hasWake()) impl_->driveWake(false);  // PS0 must be HIGH across reset for SPI boot
  impl_->drive(true);
  impl_->diagnostic("NRST asserted LOW");
  std::this_thread::sleep_for(std::chrono::milliseconds(impl_->cfg.reset_assert_ms));
  impl_->drive(false);
  impl_->bump(&Statistics::reset_count);
  const auto release_time = std::chrono::steady_clock::now();
  int hint_level = impl_->level();
  if (hint_level < 0) fail("read HINTN after releasing NRST");
  if (impl_->cfg.verbose_bring_up) {
    char msg[96];
    std::snprintf(msg, sizeof(msg), "NRST released HIGH (wait %u ms); HINTN=%d",
                  impl_->cfg.reset_release_wait_ms, hint_level);
    impl_->diagnostic(msg);
  }
  // On TXB0108-buffered headers without an external HINTN pull-up, HINTN can
  // stay latched LOW across reset from a prior stream until the hub drives
  // H_INTN HIGH during boot (~90 ms). Clear stale LOW before waiting for boot.
  if (impl_->cfg.reset_release_wait_ms == 0 && hint_level == 0 &&
      impl_->cfg.boot_wait_timeout.count() > 0) {
    const auto stale_cap = std::min(std::chrono::milliseconds(200), impl_->cfg.boot_wait_timeout);
    const auto deadline = release_time + stale_cap;
    while (hint_level == 0 && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::microseconds(200));
      hint_level = impl_->level();
      if (hint_level < 0) fail("read HINTN while waiting for stale LOW to clear");
    }
    if (impl_->cfg.verbose_bring_up) {
      const auto waited_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::steady_clock::now() - release_time).count();
      char msg[96];
      std::snprintf(msg, sizeof(msg), "stale HINTN=0 wait=%lld ms; HINTN=%d",
                    static_cast<long long>(waited_ms), hint_level);
      impl_->diagnostic(msg);
    }
  } else if (impl_->cfg.reset_release_wait_ms > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(impl_->cfg.reset_release_wait_ms));
  }
  impl_->waitReady(impl_->cfg.boot_wait_timeout, "post-reset boot readiness");
}
PollResult LinuxSpiHal::poll(std::chrono::milliseconds timeout, unsigned max_messages) {
  if (timeout.count() < 0) throw std::invalid_argument("poll timeout must be nonnegative");
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + timeout;
  PollResult result;
  // Short locked slices let close/reset take ownership without invalidating a
  // request in use. After the first edge only drain events already queued.
  for (;;) {
    std::unique_lock<std::mutex> lock(impl_->mutex);
    if (!impl_->opened) { result.timed_out = true; break; }
    if (impl_->staged_size > 0) {
      result.events = 1;
      break;
    }
    bool asserted = impl_->level() == 0;
    auto remaining = std::max(std::chrono::nanoseconds::zero(),
        std::chrono::duration_cast<std::chrono::nanoseconds>(deadline - std::chrono::steady_clock::now()));
    auto wait = asserted || result.events ? std::chrono::nanoseconds::zero() :
        std::min(remaining, std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::milliseconds(5)));
    unsigned n = impl_->edges(wait, std::max(1u, max_messages) - result.events);
    result.events += n;
    if (asserted || result.events || std::chrono::steady_clock::now() >= deadline) {
      if (!asserted && !result.events) result.timed_out = true;
      break;
    }
    lock.unlock();
    std::this_thread::yield();
  }
  result.elapsed = std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - start);
  if (result.events) impl_->bump(&Statistics::irq_events, result.events);
  return result;
}
Statistics LinuxSpiHal::statistics() const {
  std::lock_guard<std::mutex> lock(impl_->stats_mutex); return impl_->stats;
}
void LinuxSpiHal::resetStatistics() noexcept {
  std::lock_guard<std::mutex> lock(impl_->stats_mutex); impl_->stats = {};
}
int LinuxSpiHal::lastErrno() const noexcept { return impl_->last_errno.load(); }
} // namespace bno08x
