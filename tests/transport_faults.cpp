/* Fault-injected libgpiod-v1/spidev regressions; no physical GPIO/SPI.
 * SPDX-License-Identifier: MIT */
#include <bno08x/linux_spi_hal.hpp>
#include <gpiod.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <stdexcept>
#include <vector>

struct gpiod_chip { bool live; } chip_state{};
struct gpiod_line { unsigned id; bool requested; } lines[3]{{18,false},{14,false},{22,false}};
namespace {
int stage = 0;
int fd_count = 0;
unsigned advertised = 24, channel = 3, sequence = 0;
unsigned repeated_length = 24, repeated_channel = 3, repeated_sequence = 0;
bool continued = false, peek_pending = false;
unsigned message_calls = 0, write_calls = 0, reset_requests = 0, wake_requests = 0;
unsigned fixed_window_bytes = 0;
int initial_reset = -1, initial_wake = -1;
bool asserted = true, ready_after_peek = true, gpio_error = false, short_transfer = false;
bool wake_asserts_hintn = false;
unsigned ready_after_checks = 0;
std::vector<unsigned> read_lengths;
std::vector<int> reset_values;
std::vector<int> wake_values;
std::vector<int> hint_sequence;
std::vector<unsigned char> write_rx_reply;
void require(bool value) { if (!value) throw std::runtime_error("transport fault assertion failed"); }
bool isZeroTx(const spi_ioc_transfer& s) {
  if (!s.tx_buf) return false;
  const auto* tx = reinterpret_cast<const unsigned char*>(s.tx_buf);
  for (unsigned i = 0; i < s.len; ++i) {
    if (tx[i] != 0) return false;
  }
  return true;
}
void requireZeroTx(const spi_ioc_transfer& s) {
  require(s.tx_buf != 0 && s.rx_buf != 0 && s.tx_buf != s.rx_buf);
  require(isZeroTx(s));
}
template<class Exception, class F> void rejects(F action) {
  bool caught = false;
  try { action(); } catch (const Exception&) { caught = true; }
  require(caught);
}
bno08x::LinuxSpiHalConfig config() {
  bno08x::LinuxSpiHalConfig c;
  c.gpio_chip_path = "/dev/fake-chip"; c.spidev_path = "/dev/fake-spi";
  c.reset_release_wait_ms = 0;
  c.boot_wait_timeout = std::chrono::milliseconds(0);
  c.io_ready_timeout = std::chrono::milliseconds(0);
  return c;
}
void clean() {
  require(!chip_state.live && !lines[0].requested && !lines[1].requested &&
          !lines[2].requested && fd_count == 0);
}
void fresh() {
  clean(); stage = 0;
  advertised = repeated_length = 24; channel = repeated_channel = 3;
  sequence = repeated_sequence = 0; continued = peek_pending = false;
  message_calls = write_calls = reset_requests = wake_requests = ready_after_checks = 0;
  fixed_window_bytes = 0;
  initial_reset = initial_wake = -1;
  asserted = ready_after_peek = true; gpio_error = short_transfer = wake_asserts_hintn = false;
  read_lengths.clear(); reset_values.clear(); wake_values.clear();
  hint_sequence.clear(); write_rx_reply.clear();
}
void header(unsigned char* out, unsigned length, unsigned chan, unsigned seq, bool cont = false) {
  out[0] = static_cast<unsigned char>(length);
  out[1] = static_cast<unsigned char>((length >> 8) | (cont ? 0x80u : 0u));
  out[2] = static_cast<unsigned char>(chan); out[3] = static_cast<unsigned char>(seq);
}
}
extern "C" {
int __real_open(const char*, int, ...);
int __real_close(int);
int __wrap_open(const char* path, int flags, ...) {
  if (!std::strcmp(path, "/dev/fake-spi")) {
    if (stage == 5) { errno = EIO; return -1; }
    ++fd_count; return __real_open("/dev/null", O_RDWR);
  }
  return __real_open(path, flags);
}
int __wrap_close(int fd) { --fd_count; return __real_close(fd); }
int __wrap_ioctl(int, unsigned long request, ...) {
  va_list args; va_start(args, request); void* p = va_arg(args, void*); va_end(args);
  if (stage == 6) { errno = EIO; return -1; }
  if (request == SPI_IOC_RD_MODE32) { *static_cast<unsigned*>(p) = 3; return 0; }
  if (request == SPI_IOC_MESSAGE(1)) {
    auto* s = static_cast<spi_ioc_transfer*>(p);
    require(s->cs_change == 0 && s->bits_per_word == 8);
    ++message_calls;
    if (!isZeroTx(*s)) {
      require(asserted && s->tx_buf && s->rx_buf && s->tx_buf != s->rx_buf);
      ++write_calls;
      auto* out = reinterpret_cast<unsigned char*>(s->rx_buf);
      std::memset(out, 0, s->len);
      if (!write_rx_reply.empty()) {
        const std::size_t n = std::min<std::size_t>(s->len, write_rx_reply.size());
        std::memcpy(out, write_rx_reply.data(), n);
      }
    } else {
      requireZeroTx(*s);
      require(asserted && s->len >= 4 && s->len <= 1024);
      read_lengths.push_back(s->len);
      auto* out = reinterpret_cast<unsigned char*>(s->rx_buf);
      std::memset(out, 0x5a, s->len);
      if (fixed_window_bytes) {
        require(s->len == fixed_window_bytes);
        header(out, advertised, channel, sequence);
      } else if (!peek_pending) {
        require(s->len == 4);
        header(out, advertised, channel, sequence);
        peek_pending = advertised > 4;
        asserted = ready_after_peek;
      } else {
        require(s->len == advertised);
        header(out, repeated_length, repeated_channel, repeated_sequence, continued);
        peek_pending = false;
      }
    }
    return static_cast<int>(s->len) - (short_transfer ? 1 : 0);
  }
  // Both receive modes must use one segment per physical transaction.
  require(request != SPI_IOC_MESSAGE(2));
  return 0;
}
gpiod_chip* gpiod_chip_open(const char*) {
  if (stage == 1) { errno = EIO; return nullptr; }
  chip_state.live = true; return &chip_state;
}
void gpiod_chip_close(gpiod_chip*) {
  require(!lines[0].requested && !lines[1].requested && !lines[2].requested);
  chip_state.live = false;
}
gpiod_line* gpiod_chip_get_line(gpiod_chip*, unsigned offset) {
  if (stage == 3 && offset == 14) { errno = EIO; return nullptr; }
  if (stage == 8 && offset == 22) { errno = EIO; return nullptr; }
  if (offset == 18) return &lines[0];
  if (offset == 22) return &lines[2];
  return &lines[1];
}
int gpiod_line_request_output_flags(gpiod_line* line, const char*, int, int initial) {
  if (line == &lines[2]) {
    if (stage == 9) { errno = EIO; return -1; }
    ++wake_requests; initial_wake = initial;
    line->requested = true; return 0;
  }
  if (stage == 2) { errno = EIO; return -1; }
  ++reset_requests; initial_reset = initial;
  line->requested = true; return 0;
}
int gpiod_line_request_falling_edge_events_flags(gpiod_line* line, const char*, int) {
  if (stage == 4) { errno = EIO; return -1; }
  line->requested = true; return 0;
}
void gpiod_line_release(gpiod_line* line) { require(chip_state.live); line->requested = false; }
int gpiod_line_set_value(gpiod_line* line, int value) {
  if (line == &lines[2]) {
    wake_values.push_back(value);
    if (value == 0 && wake_asserts_hintn) asserted = true;
    return 0;
  }
  if (stage == 7) { errno = EIO; return -1; }
  reset_values.push_back(value); return 0;
}
int gpiod_line_get_value(gpiod_line*) {
  if (gpio_error) { errno = EIO; return -1; }
  if (!hint_sequence.empty()) {
    const int v = hint_sequence.front();
    hint_sequence.erase(hint_sequence.begin());
    asserted = (v == 0);
    return v;
  }
  if (ready_after_checks && --ready_after_checks == 0) asserted = true;
  return asserted ? 0 : 1;
}
int gpiod_line_event_wait(gpiod_line*, const timespec*) { return 0; }
int gpiod_line_event_read_multiple(gpiod_line*, gpiod_line_event*, unsigned) { return 0; }
}
int main() {
  try {
    for (int failure = 1; failure <= 6; ++failure) {
      fresh(); stage = failure;
      bno08x::LinuxSpiHal hal(config());
      rejects<std::system_error>([&] { hal.open(); });
      hal.close(); hal.close(); clean();
    }
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      require(initial_reset == 1 && reset_values.empty()); // no implicit pulse
      stage = 7; rejects<std::system_error>([&] { hal.reset(); }); stage = 0;
      hal.reset(); require(reset_values == std::vector<int>({0,1}));
      asserted = false;
      rejects<std::system_error>([&] { hal.reset(); }); // boot timeout is real
    }
    fresh();
    {
      auto c = config(); c.control_reset = false; c.nrst_line_offset = c.hintn_line_offset;
      bno08x::LinuxSpiHal hal(c); hal.open();
      require(reset_requests == 0 && !lines[0].requested && reset_values.empty());
      rejects<std::logic_error>([&] { hal.reset(); });
      require(reset_values.empty());
    }
    fresh();
    {
      auto c = config(); c.read_mode = bno08x::SpiReadMode::FixedWindow; c.read_window_bytes = 16;
      fixed_window_bytes = 20;
      bno08x::LinuxSpiHal hal(c); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0; advertised = 128;
      rejects<std::runtime_error>([&] { hal.read(output, sizeof(output), stamp); });
      require(message_calls == 1 && output[0] == 0xcc && output[4] == 0xcc);
      advertised = 20;
      require(hal.read(output, sizeof(output), stamp) == 20 && output[4] == 0x5a);
      require(read_lengths == std::vector<unsigned>({20,20}));
      std::memset(output, 0xcc, sizeof(output));
      rejects<std::runtime_error>([&] { hal.read(output, 16, stamp); });
      require(output[0] == 0xcc && output[4] == 0xcc);
      short_transfer = true;
      rejects<std::runtime_error>([&] { hal.read(output, sizeof(output), stamp); });
      require(output[0] == 0xcc && output[4] == 0xcc);
      short_transfer = false;
      require(!hal.poll(std::chrono::milliseconds(100), 32).timed_out);
      bno08x::LinuxSpiHal replacement(config()); replacement = std::move(hal); replacement.close();
    }
    for (unsigned window : {4u, 1020u}) {
      fresh();
      auto c = config(); c.read_mode = bno08x::SpiReadMode::FixedWindow;
      c.read_window_bytes = window;
      fixed_window_bytes = advertised = 4 + window;
      channel = 0; // control advertisements also use the contiguous path
      bno08x::LinuxSpiHal hal(c); hal.open();
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      require(hal.read(output, sizeof(output), stamp) == static_cast<int>(advertised));
      require(message_calls == 1 && read_lengths == std::vector<unsigned>({advertised}));
      require(output[2] == 0 && output[advertised - 1] == 0x5a);
    }
    // Header-peek and packet transactions must include the repeated header.
    for (unsigned chan : {0u, 1u, 3u, 5u}) {
      fresh(); channel = repeated_channel = chan;
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      require(hal.read(output, sizeof(output), stamp) == 24);
      require(read_lengths == std::vector<unsigned>({4,24}));
      require(output[0] == 24 && output[2] == chan && output[4] == 0x5a);
      require(hal.statistics().shtp_bytes_read == 24);
    }
    fresh();
    {
      auto c = config(); c.io_ready_timeout = std::chrono::milliseconds(20);
      bno08x::LinuxSpiHal hal(c); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      // Header can shrink and sequence can wrap after the peek.
      repeated_length = 20; sequence = 255; repeated_sequence = 0; continued = true;
      ready_after_peek = false; ready_after_checks = 3;
      require(hal.read(output, sizeof(output), stamp) == 20);
      require(output[0] == 20 && output[1] == 0x80 && output[3] == 0 && output[20] == 0xcc);
    }
    // Invalid or oversized repeated headers may not modify the caller's buffer.
    for (unsigned scenario = 0; scenario < 4; ++scenario) {
      fresh();
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      if (scenario == 0) repeated_length = 25;
      if (scenario == 1) repeated_channel = 4;
      if (scenario == 2) repeated_sequence = 9;
      if (scenario == 3) repeated_length = 0;
      rejects<std::runtime_error>([&] { hal.read(output, sizeof(output), stamp); });
      require(output[0] == 0xcc && output[4] == 0xcc && hal.statistics().malformed_headers == 1);
    }
    for (unsigned scenario = 0; scenario < 3; ++scenario) {
      fresh();
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      if (scenario == 0) advertised = 0xffff;
      if (scenario == 1) channel = 6;
      if (scenario == 2) advertised = 3;
      require(hal.read(output, sizeof(output), stamp) == 0 && read_lengths.size() == 1);
    }
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      rejects<std::runtime_error>([&] { hal.read(output, 16, stamp); });
      require(read_lengths.size() == 1 && output[0] == 0xcc);
    }
    for (unsigned length : {4u, 1024u}) {
      fresh(); advertised = repeated_length = length;
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      require(hal.read(output, sizeof(output), stamp) == static_cast<int>(length));
      require(read_lengths.size() == (length == 4 ? 1u : 2u));
    }
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      ready_after_peek = false;
      rejects<std::system_error>([&] { hal.read(output, sizeof(output), stamp); });
      require(read_lengths.size() == 1 && output[0] == 0xcc);
      const unsigned char command[]{6,0,2,0,0xf9,0};
      rejects<std::system_error>([&] { hal.write(command, sizeof(command)); });
      require(write_calls == 0 && hal.lastErrno() == ETIMEDOUT);
      asserted = true;
      require(hal.write(command, sizeof(command)) == 6 && write_calls == 1);
    }
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      asserted = false;
      require(hal.read(output, sizeof(output), stamp) == 0 && message_calls == 0);
      gpio_error = true;
      rejects<std::system_error>([&] { hal.read(output, sizeof(output), stamp); });
      gpio_error = false; asserted = true; short_transfer = true;
      rejects<std::runtime_error>([&] { hal.read(output, sizeof(output), stamp); });
    }
    fresh();
    {
      auto c = config(); c.verbose_bring_up = true;
      FILE* capture = std::tmpfile(); require(capture != nullptr);
      const int saved_stderr = ::dup(STDERR_FILENO); require(saved_stderr >= 0);
      std::fflush(stderr);
      require(::dup2(::fileno(capture), STDERR_FILENO) >= 0);
      bno08x::LinuxSpiHal hal(c); hal.open();
      advertised = 0xffff;
      unsigned char output[1024]{}; std::uint32_t stamp = 0;
      for (unsigned i = 0; i < 80; ++i) {
        peek_pending = false;
        hal.read(output, sizeof(output), stamp);
      }
      hal.close();
      std::fflush(stderr);
      require(::dup2(saved_stderr, STDERR_FILENO) >= 0);
      __real_close(saved_stderr);
      std::rewind(capture);
      char log[8192]{};
      const auto bytes = std::fread(log, 1, sizeof(log) - 1, capture);
      std::fclose(capture);
      unsigned lines_seen = 0;
      for (std::size_t i = 0; i < bytes; ++i) if (log[i] == '\n') ++lines_seen;
      require(lines_seen == 33 && std::strstr(log, "header=ff ff") &&
              std::strstr(log, "suppressed"));
    }
    // Stale-LOW HINTN guard during reset: must wait through 0 -> 1 -> 0 before returning.
    fresh();
    {
      auto c = config();
      c.boot_wait_timeout = std::chrono::milliseconds(500);
      bno08x::LinuxSpiHal hal(c); hal.open();
      hint_sequence = {0, 0, 0, 1, 1, 0};
      hal.reset();
      require(hint_sequence.empty());
      require(reset_values == std::vector<int>({0, 1}));
    }
    // HeaderPeek continuation staging: 4-byte peek consumes a sequence number, so
    // the repeated packet (same length, cont=1, seq+1) is staged for the next read.
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      advertised = repeated_length = 24;
      sequence = 0; repeated_sequence = 1; continued = true;
      require(hal.read(output, sizeof(output), stamp) == 4);
      require(output[0] == 24 && output[1] == 0 && output[2] == 3 && output[3] == 0);
      asserted = false;
      require(hal.dataReady());
      const auto pr = hal.poll(std::chrono::milliseconds(1), 4);
      require(!pr.timed_out && pr.events == 1);
      const unsigned char command[]{6, 0, 2, 0, 0xf9, 0};
      require(hal.write(command, sizeof(command)) == 0 && write_calls == 0);
      require(hal.read(output, sizeof(output), stamp) == 24);
      require(output[0] == 24 && output[1] == 0x80 && output[2] == 3 && output[3] == 1 &&
              output[4] == 0x5a);
      require(read_lengths == std::vector<unsigned>({4, 24}) && message_calls == 2);
      require(!hal.dataReady());
    }
    // Full-duplex write() captures simultaneous SHTP RX and stages it for next read().
    fresh();
    {
      bno08x::LinuxSpiHal hal(config()); hal.open();
      write_rx_reply = {6, 0, 2, 7, 0xab, 0xcd};
      const unsigned char command[]{6, 0, 2, 0, 0xf9, 0};
      require(hal.write(command, sizeof(command)) == 6 && write_calls == 1);
      asserted = false;
      require(hal.dataReady());
      require(hal.write(command, sizeof(command)) == 0 && write_calls == 1);
      unsigned char output[64]{}; std::uint32_t stamp = 0;
      require(hal.read(output, sizeof(output), stamp) == 6);
      require(output[0] == 6 && output[2] == 2 && output[3] == 7 &&
              output[4] == 0xab && output[5] == 0xcd);
      require(read_lengths.empty() && !hal.dataReady());
    }
    // Optional PS0/WAKE GPIO rollback, reset deassertion, and RAII wake-pulse lifecycle.
    for (int failure : {8, 9}) {
      fresh(); stage = failure;
      auto c = config(); c.wake_line_offset = 22;
      bno08x::LinuxSpiHal hal(c);
      rejects<std::system_error>([&] { hal.open(); });
      hal.close(); clean();
    }
    fresh();
    {
      auto c = config(); c.wake_line_offset = 22;
      bno08x::LinuxSpiHal hal(c); hal.open();
      require(wake_requests == 1 && initial_wake == 1 && lines[2].requested);
      require(hal.describe().find("WAKE=22") != std::string::npos);
      hal.reset();
      require(wake_values == std::vector<int>({1}));
      wake_values.clear();
      const unsigned char command[]{6, 0, 2, 0, 0xf9, 0};
      asserted = false; wake_asserts_hintn = false;
      rejects<std::system_error>([&] { hal.write(command, sizeof(command)); });
      require(hal.lastErrno() == ETIMEDOUT && write_calls == 0);
      require(wake_values == std::vector<int>({0, 1}));  // RAII restores HIGH on error
      wake_values.clear();
      asserted = false; wake_asserts_hintn = true;
      require(hal.write(command, sizeof(command)) == 6 && write_calls == 1);
      require(wake_values == std::vector<int>({0, 1}));
    }
    clean();
    std::cout << "Injected transport regressions passed: rollback, reset ownership/boot wait, "
                 "stale HINTN, fixed window, header peek/continuation staging, write RX, "
                 "PS0/WAKE, bounds, readiness and short transfers.\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
