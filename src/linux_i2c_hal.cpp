/* Linux i2c-dev/libgpiod transport. SPDX-License-Identifier: MIT */
#include <bno08x/linux_i2c_hal.hpp>

#include "shtp_framing.hpp"

#include <fcntl.h>
#include <gpiod.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <mutex>
#include <sstream>
#include <system_error>
#include <thread>
#include <utility>

namespace bno08x {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Header = std::array<std::uint8_t, shtp::kHeaderLength>;
}  // namespace

void LinuxI2cHalConfig::validate() const {
  if (device_path.empty()) throw std::invalid_argument("I2C device_path is required");
  if (address != 0x4a && address != 0x4b)
    throw std::invalid_argument("I2C address must be unshifted 0x4a or 0x4b");
  if (gpio_chip_path.empty()) throw std::invalid_argument("I2C gpio_chip_path is required");
  if (hintn_line_offset < 0) throw std::invalid_argument("I2C hintn_line_offset must be specified");
  if (nrst_line_offset < -1 || nrst_line_offset == hintn_line_offset)
    throw std::invalid_argument("I2C nrst_line_offset must be -1 or a distinct GPIO offset");
  if (reset_release_wait < 0ms || reset_release_wait > 5s)
    throw std::invalid_argument("I2C reset_release_wait must be 0..5000 ms");
  if (continuation_timeout < 1ms || continuation_timeout > 5s)
    throw std::invalid_argument("I2C continuation_timeout must be 1..5000 ms");
}

struct LinuxI2cHal::Impl {
  explicit Impl(Config c) : cfg(std::move(c)) { cfg.validate(); }
  ~Impl() { release(); }

  const Config cfg;
  mutable std::mutex mutex;
  int fd{-1};
  gpiod_chip* chip{nullptr};
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
  gpiod_line_request* hint{nullptr};
  gpiod_line_request* nrst{nullptr};
  gpiod_edge_event_buffer* event{nullptr};
#else
  // Set only after successful line requests.
  gpiod_line* hint{nullptr};
  gpiod_line* nrst{nullptr};
#endif
  Statistics stats;
  std::atomic<int> last_errno{0};
  unsigned log_lines{0};
  Header peek{};
  unsigned pending_size{0};
  unsigned staged_size{0};
  std::array<std::uint8_t, shtp::kMaxTransferIn> packet{};
  std::uint32_t timestamp{0};
  Clock::time_point continuation_deadline{};

  void release() noexcept {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    if (event) gpiod_edge_event_buffer_free(std::exchange(event, nullptr));
    if (hint) gpiod_line_request_release(std::exchange(hint, nullptr));
    if (nrst) gpiod_line_request_release(std::exchange(nrst, nullptr));
#else
    if (hint) gpiod_line_release(std::exchange(hint, nullptr));
    if (nrst) gpiod_line_release(std::exchange(nrst, nullptr));
#endif
    if (chip) gpiod_chip_close(std::exchange(chip, nullptr));
    if (fd >= 0) ::close(std::exchange(fd, -1));
    pending_size = staged_size = 0;
  }

  std::string describe() const {
    std::ostringstream out;
    out << cfg.device_path << " addr=0x" << std::hex << cfg.address << std::dec
        << " HINTN=" << cfg.gpio_chip_path << ':' << cfg.hintn_line_offset;
    if (cfg.nrst_line_offset < 0) out << " (external reset)";
    else out << " NRST=" << cfg.gpio_chip_path << ':' << cfg.nrst_line_offset
             << (cfg.reset_open_drain ? " (open-drain)" : " (push-pull)");
    return out.str();
  }

  [[noreturn]] void fail(const char* action, int error) {
    last_errno.store(error, std::memory_order_relaxed);
    throw std::system_error(error, std::generic_category(), std::string(action) + " [" + describe() + ']');
  }

#if BNO08X_GPIOD_VERSION_MAJOR >= 2
  gpiod_line_request* requestLine(unsigned offset, bool is_reset) {
    std::unique_ptr<gpiod_line_settings, decltype(&gpiod_line_settings_free)>
        settings(gpiod_line_settings_new(), gpiod_line_settings_free);
    std::unique_ptr<gpiod_line_config, decltype(&gpiod_line_config_free)>
        lines(gpiod_line_config_new(), gpiod_line_config_free);
    std::unique_ptr<gpiod_request_config, decltype(&gpiod_request_config_free)>
        request(gpiod_request_config_new(), gpiod_request_config_free);
    if (!settings || !lines || !request) fail("allocate GPIO line configuration", ENOMEM);
    if (is_reset) {
      // Keep default polarity (1 = electrical high / released). Push-pull is
      // default for TXB0108-buffered headers; open-drain is opt-in.
      if (gpiod_line_settings_set_direction(settings.get(), GPIOD_LINE_DIRECTION_OUTPUT) < 0 ||
          (cfg.reset_open_drain &&
           gpiod_line_settings_set_drive(settings.get(), GPIOD_LINE_DRIVE_OPEN_DRAIN) < 0) ||
          gpiod_line_settings_set_output_value(settings.get(), GPIOD_LINE_VALUE_ACTIVE) < 0)
        fail(cfg.reset_open_drain ? "configure NRST open-drain output" : "configure NRST output", errno);
    } else if (gpiod_line_settings_set_direction(settings.get(), GPIOD_LINE_DIRECTION_INPUT) < 0 ||
               gpiod_line_settings_set_edge_detection(settings.get(), GPIOD_LINE_EDGE_FALLING) < 0) {
      fail("configure HINTN input", errno);
    }
    if (gpiod_line_config_add_line_settings(lines.get(), &offset, 1, settings.get()) < 0)
      fail("add I2C GPIO line settings", errno);
    gpiod_request_config_set_consumer(request.get(), "bno08x-i2c");
    auto* result = gpiod_chip_request_lines(chip, request.get(), lines.get());
    if (!result)
      fail(is_reset ? (cfg.reset_open_drain ? "request open-drain NRST" : "request NRST output")
                    : "request HINTN input",
           errno);
    return result;
  }
#endif

  void requestGpio() {
    chip = gpiod_chip_open(cfg.gpio_chip_path.c_str());
    if (!chip) fail("open GPIO chip", errno);
    const auto offset = static_cast<unsigned>(cfg.hintn_line_offset);
    // HINTN is an input; the board must define its idle HIGH level.
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    hint = requestLine(offset, false);
    event = gpiod_edge_event_buffer_new(1);
    if (!event) fail("allocate HINTN edge buffer", ENOMEM);
#else
    auto* line = gpiod_chip_get_line(chip, offset);
    if (!line || gpiod_line_request_falling_edge_events(line, "bno08x-i2c") < 0)
      fail("request HINTN input", errno);
    hint = line;
#endif
    if (cfg.nrst_line_offset < 0) return;
    const auto reset_offset = static_cast<unsigned>(cfg.nrst_line_offset);
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    nrst = requestLine(reset_offset, true);
#else
    auto* reset = gpiod_chip_get_line(chip, reset_offset);
    const int flags = cfg.reset_open_drain ? GPIOD_LINE_REQUEST_FLAG_OPEN_DRAIN : 0;
    if (!reset || gpiod_line_request_output_flags(reset, "bno08x-i2c", flags, 1) < 0)
      fail(cfg.reset_open_drain ? "request open-drain NRST" : "request NRST output", errno);
    nrst = reset;
#endif
  }

  int setReset(bool asserted) noexcept {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    return gpiod_line_request_set_value(nrst, static_cast<unsigned>(cfg.nrst_line_offset),
                                      asserted ? GPIOD_LINE_VALUE_INACTIVE : GPIOD_LINE_VALUE_ACTIVE);
#else
    return gpiod_line_set_value(nrst, asserted ? 0 : 1);
#endif
  }

  int level() const noexcept {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    return gpiod_line_request_get_value(hint, static_cast<unsigned>(cfg.hintn_line_offset));
#else
    return gpiod_line_get_value(hint);
#endif
  }

  bool ready() {
    const int value = level();
    if (value < 0) fail("read HINTN level", errno);
    return value == 0;
  }

  void waitEdge(std::chrono::nanoseconds wait) {
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    const int rc = gpiod_line_request_wait_edge_events(hint, wait.count());
#else
    const timespec ts{0, static_cast<long>(wait.count())};  // wait <= 5 ms
    const int rc = gpiod_line_event_wait(hint, &ts);
#endif
    if (rc < 0 && errno != EINTR) fail("wait for HINTN edge", errno);
    if (rc <= 0) return;
#if BNO08X_GPIOD_VERSION_MAJOR >= 2
    const int n = gpiod_line_request_read_edge_events(hint, event, 1);
    if (n > 0) ++stats.irq_events;
#else
    gpiod_line_event edge{};
    const int n = gpiod_line_event_read(hint, &edge);
    if (n == 0) ++stats.irq_events;
#endif
    if (n < 0 && errno != EINTR) fail("read HINTN edge", errno);
  }

  void receive(std::uint8_t* data, unsigned n, const char* action) {
    // Separate i2c-dev reads/writes each produce START/address/data/STOP.
    // No combined I2C_RDWR, register pointer, short-read completion or replay.
    const auto rc = ::read(fd, data, n);
    if (rc == static_cast<ssize_t>(n)) return;
    const int error = rc < 0 ? errno : EIO;
    ++stats.read_errors;
    fail(action, error);
  }

  void logHeader(const char* phase, const std::uint8_t* h) {
    if (!cfg.verbose_bring_up) return;
    if (log_lines < 32) {
      std::fprintf(stderr, "bno08x I2C %s header: %02x %02x %02x %02x\n", phase,
                   unsigned(h[0]), unsigned(h[1]), unsigned(h[2]), unsigned(h[3]));
      ++log_lines;
    } else if (log_lines == 32) {
      std::fputs("bno08x I2C: further header diagnostics suppressed\n", stderr);
      ++log_lines;
    }
  }

  int deliver(const std::uint8_t* src, unsigned n, std::uint8_t* dst, std::uint32_t& ts) {
    std::copy_n(src, n, dst);
    ts = timestamp;
    ++stats.shtp_transfers_read;
    stats.shtp_bytes_read += n;
    return static_cast<int>(n);
  }
};

LinuxI2cHal::LinuxI2cHal(Config cfg) : impl_(std::make_unique<Impl>(std::move(cfg))) {}
LinuxI2cHal::~LinuxI2cHal() = default;
const LinuxI2cHal::Config& LinuxI2cHal::config() const noexcept { return impl_->cfg; }
std::string LinuxI2cHal::describe() const { return impl_->describe(); }

void LinuxI2cHal::open() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.fd >= 0) return;
  s.last_errno.store(0, std::memory_order_relaxed);
  s.log_lines = 0;
  s.fd = ::open(s.cfg.device_path.c_str(), O_RDWR | O_CLOEXEC);
  if (s.fd < 0) s.fail("open I2C adapter", errno);
  try {
    unsigned long capabilities = 0;
    if (::ioctl(s.fd, I2C_FUNCS, &capabilities) < 0) s.fail("I2C_FUNCS", errno);
    if (!(capabilities & I2C_FUNC_I2C)) s.fail("adapter does not support raw I2C", EOPNOTSUPP);
    if (::ioctl(s.fd, I2C_SLAVE, static_cast<unsigned long>(s.cfg.address)) < 0)
      s.fail("select I2C address (I2C_SLAVE)", errno);
    s.requestGpio();
    ++s.stats.open_count;
  } catch (...) {
    s.release();
    throw;
  }
}

void LinuxI2cHal::close() noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->release();
}

bool LinuxI2cHal::isOpen() const noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fd >= 0;
}

bool LinuxI2cHal::dataReady() const noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fd >= 0 && (impl_->staged_size || impl_->level() == 0);
}

std::uint32_t LinuxI2cHal::getTimeUs() const noexcept {
  return static_cast<std::uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(Clock::now().time_since_epoch()).count());
}

void LinuxI2cHal::reset() {
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.cfg.nrst_line_offset < 0)
    throw std::logic_error("I2C-SHTP requires external reset; no NRST GPIO is configured");
  if (!s.nrst) throw std::logic_error("I2C-SHTP must be open before pulsing NRST");
  if (s.setReset(true) < 0) s.fail("assert I2C NRST", errno);
  s.pending_size = s.staged_size = 0;
  std::this_thread::sleep_for(20ms);
  if (s.setReset(false) < 0) {
    const int error = errno;
    // Best effort to leave NRST released HIGH even on error.
    static_cast<void>(s.setReset(false));
    s.fail("release I2C NRST", error);
  }
  ++s.stats.reset_count;
  // On boards without an external HINTN pull-up (or through a latching level
  // shifter like TXB0108), HINTN can stay latched LOW from a prior stream
  // across reset until the hub drives H_INTN HIGH during boot. Wait briefly
  // for a stale LOW at t=0 to clear without sleeping blindly when HINTN is
  // already idle HIGH (BNO085 deasserts unanswered H_INTN after ~10 ms).
  const auto release_time = Clock::now();
  int hint_level = s.level();
  if (hint_level < 0) s.fail("read HINTN level", errno);
  if (s.cfg.verbose_bring_up) {
    std::fprintf(stderr, "bno08x I2C NRST released (wait %lld ms); HINTN=%d\n",
                 static_cast<long long>(s.cfg.reset_release_wait.count()), hint_level);
  }
  if (hint_level == 0 && s.cfg.reset_release_wait == 0ms) {
    const auto deadline = release_time + 200ms;
    while (hint_level == 0 && Clock::now() < deadline) {
      std::this_thread::sleep_for(200us);
      hint_level = s.level();
      if (hint_level < 0) s.fail("read HINTN level", errno);
    }
    if (s.cfg.verbose_bring_up) {
      const auto waited_ms =
          std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - release_time).count();
      std::fprintf(stderr, "bno08x I2C stale HINTN=0 wait=%lld ms; HINTN=%d\n",
                   static_cast<long long>(waited_ms), hint_level);
    }
  }
  if (s.cfg.reset_release_wait > 0ms) {
    std::this_thread::sleep_for(s.cfg.reset_release_wait);
    if (s.cfg.verbose_bring_up) {
      std::fprintf(stderr, "bno08x I2C post-reset wait done; HINTN=%d\n", s.level());
    }
  }
}

int LinuxI2cHal::read(std::uint8_t* dst, unsigned len, std::uint32_t& ts) {
  if (!dst || len < shtp::kHeaderLength) return status::kBadParam;
  auto& s = *impl_;
  std::unique_lock<std::mutex> lock(s.mutex);
  if (s.fd < 0) return 0;
  if (s.staged_size) {
    if (s.staged_size > len) return status::kBadParam;
    return s.deliver(s.packet.data(), std::exchange(s.staged_size, 0u), dst, ts);
  }
  if (s.pending_size && Clock::now() >= s.continuation_deadline) {
    s.pending_size = 0;
    ++s.stats.read_errors;
    s.fail("HINTN continuation-read deadline after I2C header; reset the hub", ETIMEDOUT);
  }
  if (!s.ready()) {
    lock.unlock();
    std::this_thread::sleep_for(200us);  // CEVA synchronous command/service loops
    return 0;
  }
  if (!s.pending_size) {
    s.timestamp = getTimeUs();
    s.receive(s.peek.data(), shtp::kHeaderLength, "I2C SHTP header read");
    s.logHeader("initial", s.peek.data());
    const auto h = detail::decodeHeader(s.peek.data());
    if (h.length == 0 && !h.continuation) return 0;
    if (h.length > shtp::kMaxTransferIn && h.length != 0x7fff) {
      ++s.stats.payload_too_large;
      ++s.stats.read_errors;
      s.fail("I2C SHTP receive length exceeds SDK limit", EMSGSIZE);
    }
    if (!h.well_formed || h.continuation) {
      ++s.stats.malformed_headers;
      ++s.stats.read_errors;
      s.fail("invalid initial I2C SHTP header", EPROTO);
    }
    if (h.length == shtp::kHeaderLength) return s.deliver(s.peek.data(), h.length, dst, ts);
    s.pending_size = h.length;
    s.continuation_deadline = Clock::now() + s.cfg.continuation_timeout;
    // A header-only read consumes an IRQ. Never poll the I2C bus for the rest.
    if (!s.ready()) return 0;
  }
  if (s.pending_size > len) return status::kBadParam;  // preserve state for a larger caller buffer
  const auto n = std::exchange(s.pending_size, 0u);
  s.receive(s.packet.data(), n, "I2C SHTP payload read");
  s.logHeader("payload", s.packet.data());
  if (std::equal(s.peek.begin(), s.peek.end(), s.packet.begin())) {
    // Some BNO08x interfaces repeat the exact header. Don't feed it twice to SH-2.
    return s.deliver(s.packet.data(), n, dst, ts);
  }
  const auto next = detail::decodeHeader(s.packet.data());
  if (!next.well_formed || !next.continuation || next.length != n || next.channel != s.peek[2] ||
      next.sequence != static_cast<std::uint8_t>(s.peek[3] + 1u)) {
    ++s.stats.malformed_headers;
    ++s.stats.read_errors;
    s.fail("I2C SHTP payload header does not match the peek/continuation", EPROTO);
  }
  // The SHTP spec advances the sequence on the second read. Preserve both
  // headers for CEVA's assembler; the staged fragment needs no extra bus read.
  s.staged_size = n;
  return s.deliver(s.peek.data(), shtp::kHeaderLength, dst, ts);
}

int LinuxI2cHal::write(const std::uint8_t* data, unsigned len) {
  if (!data || len < shtp::kHeaderLength || len > shtp::kMaxTransferOut) return status::kBadParam;
  const auto h = detail::decodeHeader(data);
  if (!h.well_formed || h.length < len) return status::kBadParam;
  auto& s = *impl_;
  std::lock_guard<std::mutex> lock(s.mutex);
  if (s.fd < 0) return status::kIo;
  if (s.pending_size || s.staged_size) return 0;  // service the in-progress RX first
  // I2C writes don't require HINTN low. The target may use clock stretching.
  const auto rc = ::write(s.fd, data, len);
  if (rc != static_cast<ssize_t>(len)) {
    const int error = rc < 0 ? errno : EIO;
    ++s.stats.write_errors;
    s.fail("I2C SHTP write (not retried)", error);
  }
  ++s.stats.shtp_transfers_written;
  s.stats.shtp_bytes_written += len;
  return static_cast<int>(len);
}

PollResult LinuxI2cHal::poll(std::chrono::milliseconds timeout, unsigned max_messages) {
  if (timeout < 0ms) throw std::invalid_argument("poll timeout must be nonnegative");
  auto& s = *impl_;
  const auto start = Clock::now();
  PollResult result;
  while (max_messages) {
    std::unique_lock<std::mutex> lock(s.mutex);
    if (s.fd < 0) break;
    if (s.staged_size || s.ready()) {
      result.events = 1;
      break;
    }
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start);
    if (elapsed >= timeout || (s.pending_size && Clock::now() >= s.continuation_deadline)) break;
    s.waitEdge(std::min(5ms, timeout - elapsed));
    // Level, not queued (possibly stale) edges, authorizes a read. Release in
    // slices so a concurrent command/close can acquire the transport mutex.
    lock.unlock();
    std::this_thread::yield();
  }
  result.timed_out = max_messages != 0 && result.events == 0;
  result.elapsed = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start);
  return result;
}

Statistics LinuxI2cHal::statistics() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->stats;
}
void LinuxI2cHal::resetStatistics() noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->stats.reset();
}
int LinuxI2cHal::lastErrno() const noexcept { return impl_->last_errno.load(std::memory_order_relaxed); }

}  // namespace bno08x
