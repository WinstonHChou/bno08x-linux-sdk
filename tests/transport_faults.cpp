/* Fault-injected libgpiod-v1/spidev lifecycle tests, no hardware. */
#include <bno08x/linux_spi_hal.hpp>
#include <gpiod.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <cstdarg>
#include <cstring>
#include <iostream>
#include <stdexcept>

struct gpiod_chip { bool live; } chip_state{};
struct gpiod_line { unsigned id; bool requested; } lines[2]{{18,false},{14,false}};
namespace {
int stage = 0;
int fd_count = 0;
unsigned advertised = 24;
unsigned message_calls = 0;
bool asserted = true;
void require(bool value) { if (!value) throw std::runtime_error("transport fault assertion failed"); }
bno08x::LinuxSpiHalConfig config() {
  bno08x::LinuxSpiHalConfig c;
  c.gpio_chip_path = "/dev/fake-chip"; c.spidev_path = "/dev/fake-spi";
  c.reset_release_wait_ms = 0;
  return c;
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
  if (request == SPI_IOC_MESSAGE(2)) {
    auto* segments = static_cast<spi_ioc_transfer*>(p);
    require(segments[0].len == 4 && segments[0].cs_change == 0 && segments[1].cs_change == 0);
    auto* header = reinterpret_cast<unsigned char*>(segments[0].rx_buf);
    header[0] = static_cast<unsigned char>(advertised);
    header[1] = static_cast<unsigned char>(advertised >> 8);
    header[2] = 3; header[3] = 0;
    std::memset(reinterpret_cast<void*>(segments[1].rx_buf), 0x5a, segments[1].len);
    ++message_calls;
    return static_cast<int>(4 + segments[1].len);
  }
  return 0;
}
gpiod_chip* gpiod_chip_open(const char*) {
  if (stage == 1) { errno = EIO; return nullptr; }
  chip_state.live = true; return &chip_state;
}
void gpiod_chip_close(gpiod_chip*) {
  require(!lines[0].requested && !lines[1].requested); chip_state.live = false;
}
gpiod_line* gpiod_chip_get_line(gpiod_chip*, unsigned offset) {
  if (stage == 3 && offset == 14) { errno = EIO; return nullptr; }
  return offset == 18 ? &lines[0] : &lines[1];
}
int gpiod_line_request_output_flags(gpiod_line* line, const char*, int, int) {
  if (stage == 2) { errno = EIO; return -1; }
  line->requested = true; return 0;
}
int gpiod_line_request_falling_edge_events_flags(gpiod_line* line, const char*, int) {
  if (stage == 4) { errno = EIO; return -1; }
  line->requested = true; return 0;
}
void gpiod_line_release(gpiod_line* line) { require(chip_state.live); line->requested = false; }
int gpiod_line_set_value(gpiod_line*, int) { if (stage == 7) { errno = EIO; return -1; } return 0; }
int gpiod_line_get_value(gpiod_line*) { return asserted ? 0 : 1; }
int gpiod_line_event_wait(gpiod_line*, const timespec*) { return 0; }
int gpiod_line_event_read_multiple(gpiod_line*, gpiod_line_event*, unsigned) { return 0; }
}
int main() {
  try {
    for (stage = 1; stage <= 7; ++stage) {
      bno08x::LinuxSpiHal hal(config());
      bool failed = false;
      try { hal.open(); } catch (const std::system_error&) { failed = true; }
      require(failed); hal.close(); hal.close();
      require(!chip_state.live && !lines[0].requested && !lines[1].requested && fd_count == 0);
    }
    stage = 0;
    {
      auto c = config(); c.read_window_bytes = 16;
      bno08x::LinuxSpiHal hal(c); hal.open();
      unsigned char output[1024]; std::memset(output, 0xcc, sizeof(output));
      std::uint32_t stamp = 0;
      advertised = 128;
      bool rejected = false;
      try { hal.read(output, sizeof(output), stamp); } catch (const std::runtime_error&) { rejected = true; }
      require(rejected && message_calls == 1 && output[0] == 0xcc && output[4] == 0xcc);
      advertised = 20;
      require(hal.read(output, sizeof(output), stamp) == 20 && output[4] == 0x5a);
      // Already-low HINTN is immediately ready, even without a queued edge.
      require(!hal.poll(std::chrono::milliseconds(100), 32).timed_out);
      bno08x::LinuxSpiHal replacement(config());
      replacement = std::move(hal);
      replacement.close();
    }
    require(fd_count == 0 && !chip_state.live);
    std::cout << "GPIO acquisition rollback, bounded SPI copy, CS continuity and move cleanup passed\n";
    return 0;
  } catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
}
