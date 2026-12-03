/* Experimental Linux UART-SHTP foundation. SPDX-License-Identifier: MIT */
#include <bno08x/linux_uart_hal.hpp>
#include "shtp_framing.hpp"
#include "uart_framing.hpp"
#include <termios.h>
#include <sys/ioctl.h>
#include <poll.h>
#include <fcntl.h>
#include <unistd.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <vector>

namespace bno08x {
namespace {
using Clock = std::chrono::steady_clock;
std::uint32_t clockUs() noexcept {
  return static_cast<std::uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(
      Clock::now().time_since_epoch()).count());
}
}
void LinuxUartHalConfig::validate() const {
  if (device_path.empty()) throw std::invalid_argument("UART device_path is required");
  if (baud_rate != 3000000) throw std::invalid_argument("Standard BNO08x UART-SHTP requires 3000000 baud (not UART-RVC)");
  if (write_timeout.count() < 1 || write_timeout.count() > 5000)
    throw std::invalid_argument("UART write_timeout must be 1..5000 ms");
  if (inter_byte_delay_us < 100 || inter_byte_delay_us > 10000)
    throw std::invalid_argument("UART inter_byte_delay_us must be 100..10000");
  if (max_queued_transfers < 1 || max_queued_transfers > 256)
    throw std::invalid_argument("UART max_queued_transfers must be 1..256");
  if (bsn_validity_override.count() < 0 || bsn_validity_override.count() > 60000)
    throw std::invalid_argument("UART bsn_validity_override must be 0..60000 ms");
}
struct LinuxUartHal::Impl {
  explicit Impl(Config c) : cfg(std::move(c)) {}
  ~Impl() { release(); }
  Config cfg;
  mutable std::mutex mutex;
  int fd{-1};
  termios original{};
  bool have_original{false}, have_exclusive{false}, tx_poisoned{false};
  std::atomic<int> last_errno{0};
  Statistics stats;
  unsigned diagnostic_lines{0}, channel0_dumps{0};
  detail::UartFrameDecoder decoder;
  struct Received { std::vector<std::uint8_t> bytes; std::uint32_t timestamp; };
  std::deque<Received> received;
  unsigned credit{0};
  std::optional<unsigned> logged_credit;
  bool advertisement_seen{false}, missing_timeout_compatible{false};
  Clock::time_point credit_time{}, next_tx{}, last_tx{};
  std::optional<std::chrono::milliseconds> advertised_lifetime;
  std::vector<std::uint8_t> advertisement;
  unsigned advert_remaining{0};
  std::uint8_t advert_sequence{0};

  [[noreturn]] void fail(int code, const std::string& context) {
    last_errno.store(code);
    throw std::system_error(code, std::system_category(), context + " on " + cfg.device_path);
  }
  void diagnostic(const char* text) noexcept {
    if (!cfg.verbose_bring_up || diagnostic_lines > 32) return;
    if (diagnostic_lines++ == 32) text = "further UART diagnostics suppressed";
    std::fprintf(stderr, "bno08x: %s: %s\n", cfg.device_path.c_str(), text);
  }
  void release() noexcept {
    if (fd >= 0) {
      if (have_original) ::tcsetattr(fd, TCSANOW, &original);
      if (have_exclusive) ::ioctl(fd, TIOCNXCL);
      ::close(fd);
    }
    fd = -1; have_original = have_exclusive = tx_poisoned = false;
    decoder.reset(); received.clear(); credit = 0; next_tx = {};
    advertised_lifetime.reset(); advertisement.clear(); advert_remaining = 0;
    channel0_dumps = 0; logged_credit.reset(); advertisement_seen = missing_timeout_compatible = false;
    last_tx = {};
  }
  void observeAdvertisement(const std::vector<std::uint8_t>& packet) {
    const auto h = detail::decodeHeader(packet.data());
    if (h.channel != 0) return;
    if (!h.continuation) { advertisement.clear(); advert_remaining = 0; }
    else if (!advert_remaining || h.payloadLength() != advert_remaining ||
             h.sequence != static_cast<std::uint8_t>(advert_sequence + 1u)) {
      advertisement.clear(); advert_remaining = 0; return;
    }
    if (advertisement.size() + packet.size() - 4 > shtp::kMaxTransferIn - 4) {
      advertisement.clear(); advert_remaining = 0; return;
    }
    advertisement.insert(advertisement.end(), packet.begin() + 4, packet.end());
    advert_remaining = h.length - static_cast<unsigned>(packet.size());
    advert_sequence = h.sequence;
    if (!advert_remaining) {
      const bool is_advertisement = !advertisement.empty() && advertisement[0] == 0;
      if (is_advertisement) advertisement_seen = true;
      const auto info = detail::inspectUartAdvertisement(advertisement.data(), advertisement.size());
      const auto timeout = info.timeout;
      // A new SHTP advertisement invalidates a previous boot's timeout/grant.
      // App-only advertisements and channel-0 error lists do not replace it.
      if (is_advertisement && (info.shtp_guid_seen || !info.well_formed)) {
        missing_timeout_compatible = info.well_formed && info.shtp_guid_seen && !info.timeout_tag_seen;
        advertised_lifetime.reset(); credit = 0;
        if (timeout) advertised_lifetime = std::chrono::milliseconds(*timeout);
      }
      if (cfg.allow_missing_bsn_timeout && missing_timeout_compatible)
        diagnostic("UART compatibility: no advertised timeout; fresh BSN and immediate write only (expiry unverified)");
      // Headers alone cannot distinguish an absent firmware TLV from a parser
      // mismatch. Dump the first two completed channel-0 cargos in verbose
      // mode, still subject to the global per-open diagnostic cap.
      if (cfg.verbose_bring_up && channel0_dumps < 2) {
        ++channel0_dumps;
        char message[160]{};
        if (timeout)
          std::snprintf(message, sizeof(message), "UART channel-0 cargo=%u bytes; recognized timeout=%u ms",
              static_cast<unsigned>(advertisement.size()), static_cast<unsigned>(*timeout));
        else
          std::snprintf(message, sizeof(message), "UART channel-0 cargo=%u bytes; timeout tag 0x81 absent or unrecognized",
              static_cast<unsigned>(advertisement.size()));
        diagnostic(message);
        for (std::size_t offset = 0; offset < advertisement.size() && diagnostic_lines <= 32; offset += 32) {
          const int prefix = std::snprintf(message, sizeof(message), "UART ch0[%04u]:", static_cast<unsigned>(offset));
          std::size_t used = static_cast<std::size_t>(prefix);
          const auto end = std::min(offset + 32, advertisement.size());
          for (std::size_t i = offset; i < end; ++i)
            used += static_cast<std::size_t>(std::snprintf(message + used, sizeof(message) - used,
                " %02x", static_cast<unsigned>(advertisement[i])));
          diagnostic(message);
        }
      }
      advertisement.clear();
    }
  }
  void process(detail::UartFrame frame) {
    if (frame.protocol == detail::kUartControl) {
      if (frame.payload.size() != 2) { ++stats.malformed_headers; return; }
      credit = frame.payload[0] | (static_cast<unsigned>(frame.payload[1]) << 8);
      credit_time = Clock::now();
      // Keep repeated grants from exhausting the startup evidence budget.
      // Every BSN is still processed; only identical log messages coalesce.
      if (!logged_credit || *logged_credit != credit) {
        char message[128]{};
        std::snprintf(message, sizeof(message), "UART BSN available=%u unescaped bytes (identical repeats not logged)", credit);
        diagnostic(message);
        logged_credit = credit;
      }
      return;
    }
    if (frame.protocol != detail::kUartShtp || frame.payload.size() < 4) {
      ++stats.malformed_headers; return;
    }
    char message[128]{};
    std::snprintf(message, sizeof(message), "UART SHTP header=%02x %02x %02x %02x received=%u",
        static_cast<unsigned>(frame.payload[0]), static_cast<unsigned>(frame.payload[1]),
        static_cast<unsigned>(frame.payload[2]), static_cast<unsigned>(frame.payload[3]),
        static_cast<unsigned>(frame.payload.size()));
    diagnostic(message);
    const auto h = detail::decodeHeader(frame.payload.data());
    if (!h.well_formed || h.channel >= 6 || frame.payload.size() > h.length) {
      ++stats.malformed_headers; return;
    }
    // A declared remaining length may exceed this frame's fragment size.
    observeAdvertisement(frame.payload);
    if (received.size() >= cfg.max_queued_transfers)
      fail(ENOBUFS, "UART receive queue overflow; reopen and externally reset the hub");
    received.push_back({std::move(frame.payload), clockUs()});
  }
  void pump() {
    std::array<std::uint8_t, 512> bytes{};
    // Bound each pass even if a peer continuously streams garbage or data.
    for (unsigned pass = 0; pass < 4; ++pass) {
      const auto n = ::read(fd, bytes.data(), bytes.size());
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) return;
        if (errno == EINTR) continue;
        fail(errno, "read UART");
      }
      if (n == 0) return;
      for (ssize_t i = 0; i < n; ++i) {
        const auto before = decoder.errors();
        auto frame = decoder.feed(bytes[static_cast<std::size_t>(i)]);
        stats.malformed_headers += decoder.errors() - before;
        if (decoder.errors() != before) diagnostic("discarded malformed/oversized UART envelope");
        if (frame) process(std::move(*frame));
      }
    }
  }
  bool wait(short events, int milliseconds) {
    pollfd p{fd, events, 0};
    const int rc = ::poll(&p, 1, milliseconds);
    if (rc < 0) {
      if (errno == EINTR) return false;
      fail(errno, "poll UART");
    }
    if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) fail(EIO, "UART disconnected or poll failed");
    return rc > 0 && (p.revents & events);
  }
  void checkDeadline(Clock::time_point deadline) {
    if (Clock::now() >= deadline) fail(ETIMEDOUT, "UART write/BSN deadline expired");
  }
  void waitTxSlot(Clock::time_point deadline) {
    for (;;) {
      checkDeadline(deadline);
      int queued = 0;
      if (::ioctl(fd, TIOCOUTQ, &queued) < 0) fail(errno, "query UART output queue");
      const auto now = Clock::now();
      if (!queued && now >= next_tx) return;
      pump();
      std::this_thread::sleep_until(std::min(deadline,
          now + std::chrono::microseconds(100)));
    }
  }
  bool sendWire(const std::vector<std::uint8_t>& wire, Clock::time_point deadline, bool immediate_start = false) {
    bool emitted = false;
    try {
      for (auto byte : wire) {
        for (;;) {
          if (immediate_start && !emitted) {
            // Unknown firmware expiry: never wait on an already-received grant.
            // If the first byte cannot be submitted now, discard it and requery.
            checkDeadline(deadline);
            int queued = 0;
            if (::ioctl(fd,TIOCOUTQ,&queued) < 0) fail(errno,"query UART output queue");
            if (queued || Clock::now() < next_tx) return false;
          } else waitTxSlot(deadline);
          const auto n = ::write(fd, &byte, 1);
          if (n == 1) { emitted = true; last_tx = Clock::now(); break; }
          if (n < 0 && errno != EINTR && errno != EAGAIN && errno != EWOULDBLOCK)
            fail(errno, "write UART byte");
          if (immediate_start && !emitted) return false;
          wait(POLLOUT, 1);
        }
        // Include the rounded-up 8N1 wire duration, not just a start-to-start gap.
        next_tx = last_tx + std::chrono::microseconds(cfg.inter_byte_delay_us + 4u);
        pump();
      }
      waitTxSlot(deadline);
      return true;
    } catch (...) {
      if (emitted) tx_poisoned = true;
      throw;
    }
  }
  void logSubmitted(const std::vector<std::uint8_t>& wire, Clock::time_point started) noexcept {
    // Log AFTER transmission: stderr latency must not delay use of a grant.
    // Submission/drain checks are host observations, not sensor acknowledgement.
    char message[256]{};
    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now()-started).count();
    std::snprintf(message,sizeof(message),"UART TX submitted wire_bytes=%u elapsed_us=%lld; NOT a sensor ACK",
        static_cast<unsigned>(wire.size()),static_cast<long long>(elapsed));
    diagnostic(message);
    if (!cfg.verbose_bring_up || diagnostic_lines > 32) return;
    std::size_t used = static_cast<std::size_t>(std::snprintf(message,sizeof(message),"UART TX wire:"));
    const auto shown = std::min<std::size_t>(wire.size(),64);
    for (std::size_t i = 0; i < shown; ++i)
      used += static_cast<std::size_t>(std::snprintf(message+used,sizeof(message)-used," %02x",static_cast<unsigned>(wire[i])));
    if (shown < wire.size()) std::snprintf(message+used,sizeof(message)-used," ...");
    diagnostic(message);
  }
  void sendPacket(const std::uint8_t* data, unsigned size) {
    if (tx_poisoned) fail(EIO, "UART partial transmit requires close/open and external hub reset");
    const auto wire = detail::encodeUartFrame(detail::kUartShtp, data, size);
    const auto query = detail::encodeUartFrame(detail::kUartControl, nullptr, 0);
    const auto deadline = Clock::now() + cfg.write_timeout;
    for (;;) {
      checkDeadline(deadline);
      pump();
      credit = 0; // Never reuse an unsolicited or previous write's permission.
      const auto query_start = Clock::now();
      sendWire(query, deadline);
      const auto query_finished = last_tx;
      const auto retry_at = std::min(deadline, Clock::now() + std::chrono::milliseconds(20));
      while (Clock::now() < retry_at) {
        pump();
        const auto lifetime = cfg.bsn_validity_override.count() ?
            std::optional<std::chrono::milliseconds>(cfg.bsn_validity_override) : advertised_lifetime;
        if (credit >= size && lifetime) {
          waitTxSlot(deadline);
          // Query start is deliberately earlier than response receipt: avoid
          // extending a token lifetime by time spent queued in the tty.
          if (Clock::now() - std::min(query_start, credit_time) < *lifetime) {
            credit = 0;
            const auto started = Clock::now();
            sendWire(wire, deadline);
            logSubmitted(wire,started);
            return;
          }
        } else if (credit >= size && !lifetime && cfg.allow_missing_bsn_timeout &&
                   missing_timeout_compatible && credit_time >= query_finished) {
          credit = 0;
          const auto started = Clock::now();
          if (sendWire(wire,deadline,true)) { logSubmitted(wire,started); return; }
          break; // no byte sent: obtain a fresh grant instead of waiting on it
        }
        wait(POLLIN, 1);
      }
      if (!advertised_lifetime && !cfg.bsn_validity_override.count() && Clock::now() >= deadline) {
        if (cfg.allow_missing_bsn_timeout && missing_timeout_compatible)
          fail(ETIMEDOUT,"UART fresh-BSN compatibility negotiation timed out without a usable immediate grant");
        fail(ETIMEDOUT, advertisement_seen ?
            "UART BSN validity unknown: advertisement timeout tag 0x81 missing or unrecognized; inspect channel-0 diagnostics" :
            "UART BSN validity unknown: no complete channel-0 advertisement received; capture startup while continuously servicing UART");
      }
    }
  }
};
LinuxUartHal::LinuxUartHal(Config c) : impl_(std::make_unique<Impl>(std::move(c))) { impl_->cfg.validate(); }
LinuxUartHal::~LinuxUartHal() { close(); }
LinuxUartHal::LinuxUartHal(LinuxUartHal&&) noexcept = default;
LinuxUartHal& LinuxUartHal::operator=(LinuxUartHal&&) noexcept = default;
const LinuxUartHal::Config& LinuxUartHal::config() const noexcept { return impl_->cfg; }
void LinuxUartHal::open() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd >= 0) return;
  impl_->cfg.validate(); impl_->diagnostic_lines = 0; impl_->last_errno.store(0);
  try {
    impl_->fd = ::open(impl_->cfg.device_path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (impl_->fd < 0) impl_->fail(errno, "open UART");
    if (impl_->cfg.exclusive) {
      if (::ioctl(impl_->fd, TIOCEXCL) < 0) impl_->fail(errno, "exclusively acquire UART");
      impl_->have_exclusive = true;
    }
    if (::tcgetattr(impl_->fd, &impl_->original) < 0) impl_->fail(errno, "get UART attributes");
    impl_->have_original = true;
    auto t = impl_->original;
    ::cfmakeraw(&t);
    t.c_iflag = t.c_oflag = t.c_lflag = 0;
    t.c_cflag &= static_cast<tcflag_t>(~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS));
    t.c_cflag |= CS8 | CLOCAL | CREAD;
    t.c_cc[VMIN] = 0; t.c_cc[VTIME] = 0;
#ifdef B3000000
    if (::cfsetispeed(&t, B3000000) < 0 || ::cfsetospeed(&t, B3000000) < 0)
      impl_->fail(errno, "set UART baud");
#else
    impl_->fail(ENOTSUP, "platform termios lacks B3000000");
#endif
    if (::tcsetattr(impl_->fd, TCSANOW, &t) < 0) impl_->fail(errno, "configure raw UART");
    termios actual{};
    if (::tcgetattr(impl_->fd, &actual) < 0) impl_->fail(errno, "read back UART configuration");
    if (::cfgetispeed(&actual) != ::cfgetispeed(&t) || ::cfgetospeed(&actual) != ::cfgetospeed(&t) ||
        (actual.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) != CS8 ||
        actual.c_iflag != t.c_iflag || actual.c_oflag != t.c_oflag || actual.c_lflag != t.c_lflag)
      impl_->fail(EIO, "UART configuration readback mismatch");
    // New sessions start clean. The idempotent early return above never flushes
    // bytes captured after the user externally resets an already-open tty.
    if (::tcflush(impl_->fd, TCIOFLUSH) < 0) impl_->fail(errno, "flush new UART session");
    ++impl_->stats.open_count;
    impl_->diagnostic("opened standard UART-SHTP 3000000 8N1; external reset only, no GPIO requests");
  } catch (...) { impl_->release(); throw; }
}
void LinuxUartHal::close() noexcept {
  if (!impl_) return;
  std::lock_guard<std::mutex> lock(impl_->mutex); impl_->release();
}
bool LinuxUartHal::isOpen() const noexcept {
  if (!impl_) return false;
  std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->fd >= 0;
}
int LinuxUartHal::read(std::uint8_t* buffer, unsigned capacity, std::uint32_t& timestamp) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd < 0) return 0;
  if (!buffer || capacity < 4) return status::kBadParam;
  try {
    if (impl_->received.empty()) impl_->pump();
    if (impl_->received.empty()) {
      std::this_thread::sleep_for(std::chrono::microseconds(100)); return 0;
    }
    const auto& frame = impl_->received.front();
    if (frame.bytes.size() > capacity) {
      ++impl_->stats.payload_too_large;
      throw std::runtime_error("UART SHTP transfer exceeds caller capacity (frame retained)");
    }
    std::memcpy(buffer, frame.bytes.data(), frame.bytes.size()); timestamp = frame.timestamp;
    const auto size = static_cast<unsigned>(frame.bytes.size());
    impl_->received.pop_front();
    ++impl_->stats.shtp_transfers_read; impl_->stats.shtp_bytes_read += size;
    return static_cast<int>(size);
  } catch (const std::exception& e) { ++impl_->stats.read_errors; impl_->diagnostic(e.what()); throw; }
}
int LinuxUartHal::write(const std::uint8_t* data, unsigned size) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd < 0) return status::kError;
  if (!data || size < 5 || size > shtp::kMaxTransferOut) return status::kBadParam;
  const auto h = detail::decodeHeader(data);
  if (!h.well_formed || h.channel >= 6 || h.length != size || h.continuation) return status::kBadParam;
  try {
    impl_->sendPacket(data, size);
    ++impl_->stats.shtp_transfers_written; impl_->stats.shtp_bytes_written += size;
    return static_cast<int>(size);
  } catch (const std::exception& e) { ++impl_->stats.write_errors; impl_->diagnostic(e.what()); throw; }
}
std::uint32_t LinuxUartHal::getTimeUs() const noexcept { return clockUs(); }
void LinuxUartHal::reset() { throw std::logic_error("UART foundation uses external reset: disable hardware_reset_on_open and reset_recovery_on_open; open tty before resetting hub"); }
PollResult LinuxUartHal::poll(std::chrono::milliseconds timeout, unsigned max_messages) {
  if (timeout.count() < 0 || !max_messages) throw std::invalid_argument("Invalid UART poll limits");
  const auto start = Clock::now(); const auto deadline = start + timeout;
  PollResult result;
  for (;;) {
    std::unique_lock<std::mutex> lock(impl_->mutex);
    if (impl_->fd < 0) { result.timed_out = true; break; }
    if (!impl_->received.empty()) { result.events = 1; break; }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - Clock::now());
    if (impl_->wait(POLLIN, static_cast<int>(std::clamp<std::int64_t>(remaining.count(), 0, 5)))) {
      result.events = 1; break;
    }
    if (Clock::now() >= deadline) { result.timed_out = true; break; }
    lock.unlock();
  }
  result.elapsed = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start);
  return result;
}
bool LinuxUartHal::dataReady() const noexcept {
  if (!impl_) return false;
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->fd < 0) return false;
  if (!impl_->received.empty()) return true;
  pollfd p{impl_->fd, POLLIN, 0};
  return ::poll(&p, 1, 0) > 0 && (p.revents & POLLIN);
}
std::string LinuxUartHal::describe() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return "linux_uart_shtp{" + impl_->cfg.device_path + ", 3000000 8N1, external-reset}";
}
Statistics LinuxUartHal::statistics() const {
  std::lock_guard<std::mutex> lock(impl_->mutex); return impl_->stats;
}
void LinuxUartHal::resetStatistics() noexcept {
  std::lock_guard<std::mutex> lock(impl_->mutex); impl_->stats = {};
}
int LinuxUartHal::lastErrno() const noexcept { return impl_->last_errno.load(); }
} // namespace bno08x
