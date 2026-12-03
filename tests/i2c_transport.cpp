/* Hardware-free i2c-dev syscall and libgpiod v1 simulation. SPDX-License-Identifier: MIT */
#include "unit_test.hpp"

#include <bno08x/bno085.hpp>
#include <bno08x/linux_i2c_hal.hpp>
#include <fcntl.h>
#include <gpiod.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdarg>
#include <deque>
#include <system_error>
#include <thread>
#include <utility>

struct gpiod_chip {};
struct gpiod_line {};
namespace {
using namespace std::chrono_literals;
using namespace bno08x;
using Bytes = std::vector<std::uint8_t>;
constexpr const char* kPath = "/dev/fake-i2c";
constexpr const char* kChip = "/dev/fake-gpio";
constexpr unsigned kOffset = 105;
constexpr unsigned kResetOffset = 106;

struct Bus {
  int fd{-1};
  unsigned long selected_address{0};
  std::deque<Bytes> receive;
  std::vector<Bytes> sent;
  unsigned read_calls{0};
  int error_stage{0};
  int read_error{0};
  int write_error{0};
  bool short_read{false};
  bool short_write{false};
  bool chip_open{false};
  bool line_open{false};
  bool reset_open{false};
  int reset_flags{-1};
  int reset_value{-1};
  std::vector<int> reset_writes;
  bool release_error{false};
  bool boot_on_reset{false};
  bool gpio_error{false};
  bool hold_high{false};
  bool pause_after_read{false};
  bool edge_on_wait{false};
  unsigned stale_edges{0};
  unsigned stale_low_polls{0};
  bool respond{false};

  bool ready() const { return !hold_high && !receive.empty(); }

  // Two STOP-delimited transactions. SHTP §2.3.1 consumes sequence numbers
  // even for header-only reads; an exact repeated header is also accepted.
  void queue(Bytes packet, bool advance_seq = false) {
    receive.emplace_back(packet.begin(), packet.begin() + 4);
    if (packet.size() == 4) return;
    if (advance_seq) {
      packet[1] |= 0x80;
      ++packet[3];
    }
    receive.push_back(std::move(packet));
  }
} bus;
gpiod_chip chip;
gpiod_line line, reset_line;

LinuxI2cHalConfig config() {
  LinuxI2cHalConfig cfg;
  cfg.device_path = kPath;
  cfg.gpio_chip_path = kChip;
  cfg.hintn_line_offset = kOffset;
  return cfg;
}

void checkClosed() {
  CHECK_EQ(bus.fd, -1);
  CHECK(!bus.line_open);
  CHECK(!bus.reset_open);
  CHECK(!bus.chip_open);
}

void fresh() {
  checkClosed();
  bus = {};
}

template <class F> void expectErrno(int expected, F fn) {
  try {
    fn();
    CHECK_MSG(false, "expected std::system_error");
  } catch (const std::system_error& error) {
    CHECK_EQ(error.code().value(), expected);
    CHECK(std::string(error.what()).find(kPath) != std::string::npos);
  }
}
}  // namespace

extern "C" {
int __real_open(const char*, int, ...);
int __real_close(int);
ssize_t __real_read(int, void*, size_t);
ssize_t __real_write(int, const void*, size_t);

int __wrap_open(const char* path, int flags, ...) {
  REQUIRE(std::string(path) == kPath);
  REQUIRE(flags == (O_RDWR | O_CLOEXEC));
  REQUIRE(bus.fd == -1);
  if (bus.error_stage == 1) { errno = ENOENT; return -1; }
  bus.fd = __real_open("/dev/null", flags);
  return bus.fd;
}
int __wrap_close(int fd) {
  if (fd == bus.fd) bus.fd = -1;
  return __real_close(fd);
}
int __wrap_ioctl(int fd, unsigned long request, ...) {
  REQUIRE(fd == bus.fd);
  if (request == I2C_FUNCS) {
    if (bus.error_stage == 2) { errno = ENOTTY; return -1; }
    va_list ap;
    va_start(ap, request);
    *va_arg(ap, unsigned long*) = bus.error_stage == 3 ? I2C_FUNC_SMBUS_BYTE : I2C_FUNC_I2C;
    va_end(ap);
    return 0;
  }
  // No address probe, force, combined messages, SMBus or adapter tuning.
  REQUIRE(request == I2C_SLAVE);
  if (bus.error_stage == 4) { errno = EBUSY; return -1; }
  va_list ap;
  va_start(ap, request);
  bus.selected_address = va_arg(ap, unsigned long);
  va_end(ap);
  return 0;
}
ssize_t __wrap_read(int fd, void* dst, size_t n) {
  if (fd != bus.fd) return __real_read(fd, dst, n);
  ++bus.read_calls;
  REQUIRE(bus.ready());
  if (bus.read_error) { errno = bus.read_error; return -1; }
  const auto bytes = std::move(bus.receive.front());
  bus.receive.pop_front();
  REQUIRE(bytes.size() == n);
  std::copy(bytes.begin(), bytes.end(), static_cast<std::uint8_t*>(dst));
  if (bus.pause_after_read) { bus.hold_high = true; bus.pause_after_read = false; }
  return static_cast<ssize_t>(n) - (bus.short_read ? 1 : 0);
}
ssize_t __wrap_write(int fd, const void* src, size_t n) {
  if (fd != bus.fd) return __real_write(fd, src, n);
  const auto* bytes = static_cast<const std::uint8_t*>(src);
  bus.sent.emplace_back(bytes, bytes + n);
  if (bus.write_error) { errno = bus.write_error; return -1; }
  if (bus.respond && bus.sent.back() == Bytes({6, 0, 2, 0, 0xf9, 0})) {
    for (std::uint8_t seq = 0; seq < 8; seq += 2) {
      bus.queue({20, 0, 2, seq, 0xf8, 1, 3, 2, 0x20, 0xa6, 0x98, 0, 9, 0, 0, 0, 1, 0, 0, 0}, true);
    }
  }
  return static_cast<ssize_t>(n) - (bus.short_write ? 1 : 0);
}

gpiod_chip* gpiod_chip_open(const char* path) {
  REQUIRE(std::string(path) == kChip);
  if (bus.error_stage == 5) { errno = ENOENT; return nullptr; }
  bus.chip_open = true;
  return &chip;
}
void gpiod_chip_close(gpiod_chip*) {
  CHECK(!bus.line_open);
  CHECK(!bus.reset_open);
  bus.chip_open = false;
}
gpiod_line* gpiod_chip_get_line(gpiod_chip*, unsigned offset) {
  if (offset == kResetOffset) {
    if (bus.error_stage == 8) { errno = EINVAL; return nullptr; }
    return &reset_line;
  }
  REQUIRE(offset == kOffset);
  if (bus.error_stage == 6) { errno = EINVAL; return nullptr; }
  return &line;
}
int gpiod_line_request_falling_edge_events(gpiod_line* gpio, const char*) {
  REQUIRE(gpio == &line);
  if (bus.error_stage == 7) { errno = EBUSY; return -1; }
  bus.line_open = true;
  return 0;
}
int gpiod_line_request_output_flags(gpiod_line* gpio, const char*, int flags, int value) {
  REQUIRE(gpio == &reset_line);
  REQUIRE(flags == 0 || flags == GPIOD_LINE_REQUEST_FLAG_OPEN_DRAIN);
  REQUIRE(value == 1);  // initial state is released HIGH
  if (bus.error_stage == 9) { errno = EBUSY; return -1; }
  bus.reset_open = true;
  bus.reset_flags = flags;
  bus.reset_value = value;
  return 0;
}
int gpiod_line_set_value(gpiod_line* gpio, int value) {
  REQUIRE(gpio == &reset_line && bus.reset_open);
  bus.reset_writes.push_back(value);
  if (value && std::exchange(bus.release_error, false)) { errno = EIO; return -1; }
  bus.reset_value = value;
  if (bus.boot_on_reset) {
    if (value == 0) bus.receive.clear();
    else bus.queue({5, 0, 1, 0, 1}, true);
  }
  return 0;
}
void gpiod_line_release(gpiod_line* gpio) {
  if (gpio == &reset_line) bus.reset_open = false;
  else bus.line_open = false;
}
int gpiod_line_get_value(gpiod_line*) {
  REQUIRE(bus.line_open);
  if (bus.gpio_error) { errno = EIO; return -1; }
  if (bus.stale_low_polls) { --bus.stale_low_polls; return 0; }
  return bus.ready() ? 0 : 1;
}
int gpiod_line_event_wait(gpiod_line*, const timespec* ts) {
  if (bus.stale_edges) { --bus.stale_edges; return 1; }
  if (bus.edge_on_wait) {
    bus.edge_on_wait = bus.hold_high = false;
    return 1;
  }
  std::this_thread::sleep_for(std::chrono::nanoseconds(ts->tv_nsec));
  return 0;
}
int gpiod_line_event_read(gpiod_line*, gpiod_line_event*) { return 0; }
}

TEST_CASE("I2C", "resource cleanup on every open failure, no probing or reset on open") {
  const std::array errors{ENOENT, ENOTTY, EOPNOTSUPP, EBUSY, ENOENT, EINVAL, EBUSY};
  for (size_t i = 0; i < errors.size(); ++i) {
    fresh();
    bus.error_stage = static_cast<int>(i + 1);
    LinuxI2cHal hal(config());
    expectErrno(errors[i], [&] { hal.open(); });
    CHECK_EQ(hal.lastErrno(), errors[i]);
    CHECK(!hal.isOpen());
    checkClosed();
    bus.error_stage = 0;
    hal.open();
    hal.open();
    CHECK(hal.isOpen());
    CHECK_EQ(hal.lastErrno(), 0);
    CHECK_EQ(hal.statistics().open_count, 1u);
    CHECK_EQ(bus.selected_address, 0x4aul);
    CHECK_EQ(bus.read_calls, 0u);
    CHECK(bus.sent.empty());
    CHECK(!bus.reset_open);
    CHECK_THROWS_AS(hal.reset(), std::logic_error);
    hal.close();
    hal.close();
    checkClosed();
  }
}

TEST_CASE("I2C", "NRST is opt-in, opens released, and clears staged reads when pulsed") {
  fresh();
  auto cfg = config();
  cfg.nrst_line_offset = cfg.hintn_line_offset;
  CHECK_THROWS_AS(cfg.validate(), std::invalid_argument);
  cfg.nrst_line_offset = -2;
  CHECK_THROWS_AS(cfg.validate(), std::invalid_argument);
  cfg.nrst_line_offset = kResetOffset;
  cfg.reset_release_wait = -1ms;
  CHECK_THROWS_AS(cfg.validate(), std::invalid_argument);
  cfg.reset_release_wait = 5001ms;
  CHECK_THROWS_AS(cfg.validate(), std::invalid_argument);
  cfg.reset_release_wait = 0ms;
  LinuxI2cHal hal(cfg);
  CHECK_THROWS_AS(hal.reset(), std::logic_error);
  for (const auto stage : {8, 9}) {
    bus.error_stage = stage;
    expectErrno(stage == 8 ? EINVAL : EBUSY, [&] { hal.open(); });
    checkClosed();
  }
  bus.error_stage = 0;
  hal.open();
  hal.open();
  CHECK(bus.reset_open);
  CHECK_EQ(bus.reset_flags, 0);
  CHECK(hal.describe().find("(push-pull)") != std::string::npos);
  CHECK_EQ(bus.reset_value, 1);
  CHECK(bus.reset_writes.empty());

  bus.queue({5, 0, 1, 0, 1}, true);
  std::array<std::uint8_t, 8> out{};
  std::uint32_t ts = 0;
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 4);
  CHECK(hal.dataReady());  // the second fragment is staged
  hal.reset();
  CHECK_EQ(bus.reset_writes, std::vector<int>({0, 1}));
  CHECK_EQ(bus.reset_value, 1);
  CHECK_EQ(hal.statistics().reset_count, 1u);
  CHECK(!hal.dataReady());
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);
  bus.release_error = true;
  expectErrno(EIO, [&] { hal.reset(); });
  CHECK_EQ(bus.reset_writes, std::vector<int>({0, 1, 0, 1, 1}));
  CHECK_EQ(bus.reset_value, 1);
  CHECK_EQ(hal.statistics().reset_count, 1u);
  hal.close();
  checkClosed();

  // Opt-in open-drain mode requests GPIOD_LINE_REQUEST_FLAG_OPEN_DRAIN.
  cfg.reset_open_drain = true;
  LinuxI2cHal od_hal(cfg);
  od_hal.open();
  CHECK_EQ(bus.reset_flags, GPIOD_LINE_REQUEST_FLAG_OPEN_DRAIN);
  CHECK(od_hal.describe().find("(open-drain)") != std::string::npos);
  od_hal.close();
  checkClosed();
}

TEST_CASE("I2C", "NRST release waits for stale latched-LOW HINTN to clear and surfaces GPIO errors") {
  fresh();
  auto cfg = config();
  cfg.nrst_line_offset = kResetOffset;
  cfg.reset_release_wait = 0ms;
  LinuxI2cHal hal(cfg);
  hal.open();

  bus.stale_low_polls = 5;
  const auto start = std::chrono::steady_clock::now();
  hal.reset();
  const auto elapsed = std::chrono::steady_clock::now() - start;
  CHECK_EQ(bus.stale_low_polls, 0u);
  CHECK_EQ(bus.read_calls, 0u);
  CHECK(elapsed < 150ms);
  std::array<std::uint8_t, 8> out{};
  std::uint32_t ts = 0;
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);

  bus.gpio_error = true;
  expectErrno(EIO, [&] { hal.reset(); });
  bus.gpio_error = false;
  hal.close();
  checkClosed();

  // Explicit reset_release_wait skips the stale-LOW polling loop.
  cfg.reset_release_wait = 1ms;
  LinuxI2cHal fixed_hal(cfg);
  fixed_hal.open();
  bus.stale_low_polls = 5;
  fixed_hal.reset();
  CHECK_EQ(bus.stale_low_polls, 4u);
  fixed_hal.close();
  checkClosed();
}

TEST_CASE("I2C", "Bno085 open pulses NRST and decodes startup without an external action") {
  fresh();
  bus.boot_on_reset = bus.respond = true;
  auto transport_config = config();
  transport_config.nrst_line_offset = kResetOffset;
  Bno085::Config cfg;
  cfg.hardware_reset_on_open = true;
  cfg.reset_recovery_on_open = false;
  cfg.read_product_ids_on_open = cfg.enable_default_stream_set = false;
  cfg.use_internal_service_thread = false;
  cfg.advert_timeout = 200ms;
  Bno085 device(std::make_unique<LinuxI2cHal>(transport_config), cfg);
  device.open();
  CHECK_EQ(bus.reset_writes, std::vector<int>({0, 1}));
  CHECK_EQ(device.getProductIds().num_entries, 4u);
  device.close();
  checkClosed();
}

TEST_CASE("I2C", "read uses GPIO level after peek, ignores stale IRQ, preserves both continuation headers") {
  fresh();
  auto cfg = config();
  cfg.address = 0x4b;
  LinuxI2cHal hal(cfg);
  hal.open();
  CHECK_EQ(bus.selected_address, 0x4bul);
  std::array<std::uint8_t, shtp::kMaxTransferIn> out{};
  std::uint32_t ts = 0;
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);
  CHECK_EQ(bus.read_calls, 0u);
  bus.stale_edges = 1;
  CHECK(hal.poll(1ms, 4).timed_out);
  CHECK_EQ(hal.statistics().irq_events, 1u);
  CHECK_EQ(bus.read_calls, 0u);

  bus.queue({5, 0, 1, 255, 1}, true);
  bus.pause_after_read = true;
  CHECK_EQ(hal.poll(0ms, 4).events, 1u);  // already LOW, no edge needed
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);
  CHECK_EQ(bus.read_calls, 1u);
  CHECK(!hal.dataReady());
  const Bytes cmd{6, 0, 2, 0, 0xf9, 0};
  CHECK_EQ(hal.write(cmd.data(), static_cast<unsigned>(cmd.size())), 0);
  CHECK(bus.sent.empty());
  bus.edge_on_wait = true;
  CHECK_EQ(hal.poll(10ms, 1).events, 1u);
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 4);
  CHECK_EQ(Bytes(out.begin(), out.begin() + 4), Bytes({5, 0, 1, 255}));
  CHECK_EQ(bus.read_calls, 2u);
  const auto first_ts = ts;
  CHECK(hal.dataReady());  // staged input, physical HINTN has gone high
  CHECK_EQ(hal.poll(10ms, 1).events, 1u);
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 5);
  CHECK_EQ(Bytes(out.begin(), out.begin() + 5), Bytes({5, 0x80, 1, 0, 1}));
  CHECK_EQ(ts, first_ts);
  CHECK_EQ(bus.read_calls, 2u);
  CHECK(!hal.dataReady());
  CHECK_EQ(hal.write(cmd.data(), static_cast<unsigned>(cmd.size())), 6);
  CHECK_EQ(bus.sent, std::vector<Bytes>{cmd});
}

TEST_CASE("I2C", "null, exact repeated header, and caller buffer bounds") {
  fresh();
  LinuxI2cHal hal(config());
  hal.open();
  bus.queue({0, 0, 0, 0});
  bus.queue({6, 0, 2, 0, 0x42, 0x43});
  std::array<std::uint8_t, 6> out{};
  std::uint32_t ts = 0;
  CHECK_EQ(hal.read(out.data(), 3, ts), status::kBadParam);
  CHECK_EQ(bus.read_calls, 0u);
  CHECK_EQ(hal.read(out.data(), 6, ts), 0);  // null header
  CHECK_EQ(hal.read(out.data(), 4, ts), status::kBadParam);
  CHECK_EQ(bus.read_calls, 2u);
  CHECK_EQ(hal.read(out.data(), 6, ts), 6);
  CHECK_EQ(Bytes(out.begin(), out.end()), Bytes({6, 0, 2, 0, 0x42, 0x43}));
  CHECK_EQ(hal.statistics().shtp_transfers_read, 1u);
  hal.resetStatistics();
  CHECK_EQ(hal.statistics().shtp_bytes_read, 0u);
}

TEST_CASE("I2C", "reject malformed headers and mismatched payloads before delivering data") {
  fresh();
  LinuxI2cHal hal(config());
  hal.open();
  std::array<std::uint8_t, shtp::kMaxTransferIn> out{};
  std::uint32_t ts = 0;
  for (const auto& hdr : {Bytes{0xff, 0xff, 0xff, 0xff}, Bytes{3, 0, 0, 0},
                         Bytes{5, 0x80, 1, 0}, Bytes{5, 0, 8, 0}}) {
    bus.receive.push_back(hdr);
    expectErrno(EPROTO, [&] { hal.read(out.data(), out.size(), ts); });
    CHECK(bus.receive.empty());
  }
  bus.receive.push_back({1, 4, 0, 0});
  expectErrno(EMSGSIZE, [&] { hal.read(out.data(), out.size(), ts); });
  CHECK_EQ(hal.statistics().payload_too_large, 1u);
  for (const auto& body : {Bytes{5, 0x80, 2, 8, 1}, Bytes{5, 0x80, 1, 9, 1},
                          Bytes{6, 0x80, 1, 8, 1}, Bytes{5, 0, 1, 8, 1}}) {
    bus.receive.push_back({5, 0, 1, 7});
    bus.receive.push_back(body);
    expectErrno(EPROTO, [&] { hal.read(out.data(), out.size(), ts); });
  }
  CHECK_EQ(hal.statistics().malformed_headers, 8u);
  CHECK_EQ(hal.statistics().shtp_transfers_read, 0u);
}

TEST_CASE("I2C", "bus/GPIO errors are surfaced without replay, and continuation wait is bounded") {
  fresh();
  auto cfg = config();
  cfg.continuation_timeout = 2ms;
  LinuxI2cHal hal(cfg);
  hal.open();
  std::array<std::uint8_t, 8> out{};
  std::uint32_t ts = 0;
  bus.queue({5, 0, 1, 0, 1});
  bus.gpio_error = true;
  expectErrno(EIO, [&] { hal.read(out.data(), out.size(), ts); });
  expectErrno(EIO, [&] { hal.poll(0ms, 1); });
  CHECK_EQ(bus.read_calls, 0u);
  bus.gpio_error = false;
  bus.read_error = EREMOTEIO;
  expectErrno(EREMOTEIO, [&] { hal.read(out.data(), out.size(), ts); });
  CHECK_EQ(bus.read_calls, 1u);
  bus.read_error = 0;
  bus.pause_after_read = true;
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);
  std::this_thread::sleep_for(4ms);
  expectErrno(ETIMEDOUT, [&] { hal.read(out.data(), out.size(), ts); });
  CHECK_EQ(bus.read_calls, 2u);
  CHECK_EQ(hal.lastErrno(), ETIMEDOUT);

  bus.receive.clear();
  bus.hold_high = false;
  bus.receive.push_back({5, 0, 1, 0});
  bus.receive.push_back({5, 0, 1, 0, 1});
  bus.pause_after_read = true;
  CHECK_EQ(hal.read(out.data(), out.size(), ts), 0);
  bus.hold_high = false;
  bus.short_read = true;
  expectErrno(EIO, [&] { hal.read(out.data(), out.size(), ts); });
  CHECK_EQ(bus.read_calls, 4u);

  const Bytes cmd{6, 0, 2, 0, 0xf9, 0};
  CHECK_EQ(hal.write(cmd.data(), 3), status::kBadParam);
  const Bytes invalid{6, 0, 2, 0, 0xf9, 0, 0};
  CHECK_EQ(hal.write(invalid.data(), 7), status::kBadParam);
  CHECK(bus.sent.empty());
  bus.write_error = ETIMEDOUT;
  expectErrno(ETIMEDOUT, [&] { hal.write(cmd.data(), 6); });
  bus.write_error = 0;
  bus.short_write = true;
  expectErrno(EIO, [&] { hal.write(cmd.data(), 6); });
  CHECK_EQ(bus.sent.size(), 2u);
  CHECK_EQ(hal.statistics().write_errors, 2u);
  CHECK_EQ(hal.statistics().shtp_transfers_written, 0u);
}

TEST_CASE("I2C", "pinned CEVA decodes reset, product IDs and a split rotation-vector cargo") {
  fresh();
  bus.queue({5, 0, 0, 0, 0});
  bus.queue({5, 0, 1, 0, 1}, true);
  bus.respond = true;
  Bno085::Config cfg;
  cfg.hardware_reset_on_open = cfg.reset_recovery_on_open = false;
  cfg.read_product_ids_on_open = cfg.enable_default_stream_set = false;
  cfg.use_internal_service_thread = false;
  cfg.advert_timeout = 200ms;
  Bno085 device(std::make_unique<LinuxI2cHal>(config()), cfg);
  device.open();
  CHECK_EQ(device.getProductIds().num_entries, 4u);
  CHECK_EQ(bus.sent.size(), 1u);
  bus.queue({18, 0, 3, 0, 5, 1, 3, 0, 0, 0, 0, 0, 0, 0, 0, 64, 0, 0}, true);
  device.service(0ms);
  const auto q = device.quaternion();
  REQUIRE(q.has_value());
  CHECK_NEAR(q->quaternion.w, 1.0, 1e-8);
  CHECK_EQ(device.statistics().sensor_events, 1u);
  device.close();
  checkClosed();
}
