/* Standard UART-SHTP bring-up example (not UART-RVC). SPDX-License-Identifier: MIT */
#include <bno08x/bno085.hpp>
#include <bno08x/linux_uart_hal.hpp>
#include <chrono>
#include <array>
#include <cmath>
#include <csignal>
#include <iostream>
#include <string>
#include <thread>
namespace {
volatile std::sig_atomic_t running = 1;
void stop(int) { running = 0; }
void usage() {
  std::cout << "Usage: cpp_uart_imu --tty /dev/your-uart [--seconds 10] [--capture-startup]\n"
      "                    [--allow-missing-bsn-timeout] [--tx-gap-us 100]\n"
      "Standard UART-SHTP: 3000000 baud, 8N1, PS1 HIGH / PS0 LOW at reset.\n"
      "External reset only. The tty opens BEFORE the manual-reset prompt.\n"
      "--capture-startup: continuously receive without Enter or host writes;\n"
      "  --seconds sets the capture duration. Reset externally during capture.\n"
      "--allow-missing-bsn-timeout: opt in to fresh-BSN/immediate-write mode\n"
      "  for valid advertisements lacking UART timeout metadata (expiry unverified).\n"
      "--tx-gap-us: host-side byte gap, 100..10000 us (plus character time).\n"
      "Requires a crystal/external clock on the sensor and a suitable 3.3-V UART.\n"
      "Do not use 115200-baud UART-RVC wiring/settings or an RS-232 interface.\n";
}
}
int main(int argc, char** argv) {
  try {
    std::string path;
    double seconds = 10;
    std::uint32_t tx_gap_us = 100;
    bool capture_startup = false, allow_missing_bsn_timeout = false;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help" || arg == "-h") { usage(); return 0; }
      if (arg == "--capture-startup") { capture_startup = true; continue; }
      if (arg == "--allow-missing-bsn-timeout") { allow_missing_bsn_timeout = true; continue; }
      if (i + 1 >= argc) { usage(); return 2; }
      if (arg == "--tty") path = argv[++i];
      else if (arg == "--seconds") seconds = std::stod(argv[++i]);
      else if (arg == "--tx-gap-us") {
        const std::string value = argv[++i];
        std::size_t end = 0;
        const auto parsed = std::stoul(value,&end);
        if (end != value.size() || parsed < 100 || parsed > 10000) {
          usage(); return 2;
        }
        tx_gap_us = static_cast<std::uint32_t>(parsed);
      }
      else { usage(); return 2; }
    }
    if (path.empty() || !std::isfinite(seconds) || seconds <= 0) { usage(); return 2; }
    std::signal(SIGINT,stop); std::signal(SIGTERM,stop);
    bno08x::LinuxUartHalConfig uart;
    uart.device_path = path; uart.verbose_bring_up = true;
    uart.allow_missing_bsn_timeout = allow_missing_bsn_timeout;
    uart.inter_byte_delay_us = tx_gap_us;
    std::cout << "UART configured host TX gap=" << tx_gap_us
              << " us + character time (not a physical timing measurement)\n" << std::flush;
    auto hal = std::make_unique<bno08x::LinuxUartHal>(uart);
    hal->open(); // preserve startup bytes when Bno085 later calls open again
    if (capture_startup) {
      std::cout << "PASSIVE UART CAPTURE: reset the breakout externally now.\n"
                << "No Enter needed; receiving continuously, no host writes.\n" << std::flush;
      std::array<std::uint8_t,bno08x::shtp::kMaxTransferIn> buffer{};
      std::uint32_t timestamp = 0;
      const auto start = std::chrono::steady_clock::now();
      while (running && std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count() < seconds) {
        if (!hal->read(buffer.data(),static_cast<unsigned>(buffer.size()),timestamp))
          hal->poll(std::chrono::milliseconds(5),1);
      }
      const auto stats = hal->statistics();
      std::cout << "Capture finished: SHTP transfers=" << stats.shtp_transfers_read
                << ", SHTP bytes=" << stats.shtp_bytes_read
                << ", malformed frames/headers=" << stats.malformed_headers
                << ", read errors=" << stats.read_errors << '\n';
      hal->close();
      return stats.shtp_transfers_read ? 0 : 1;
    }
    bno08x::Bno085::Config config;
    config.name = "uart_imu";
    config.hardware_reset_on_open = config.reset_recovery_on_open = false;
    config.advert_timeout = std::chrono::seconds(30);
    config.enable_default_stream_set = false;
    config.sensors = {{bno08x::SensorId::RotationVector,std::chrono::microseconds(10000)}};
    bno08x::Bno085 device(std::move(hal),config);
    if (allow_missing_bsn_timeout)
      std::cerr << "WARNING: opted into fresh-BSN/immediate-write compatibility; firmware expiry is unverified.\n";
    std::cout << "UART open: reset the breakout externally now (PS1 HIGH / PS0 LOW, no host output driving RST).\n"
              << "No Enter needed; startup RX is starting, waiting up to 30 seconds. Do not rewire powered hardware.\n" << std::flush;
    device.open();
    if (const auto ids = device.cachedProductIds()) std::cout << ids->summary() << '\n';
    bool saw_quaternion = false;
    const auto start = std::chrono::steady_clock::now();
    while (running && std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count() < seconds) {
      if (const auto sample = device.quaternion()) {
        saw_quaternion = true;
        const auto& q = sample->quaternion;
        std::cout << "q(w,x,y,z)=" << q.w << ',' << q.x << ',' << q.y << ',' << q.z << '\n';
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    const auto stats = device.statistics();
    std::cout << "UART run summary: SHTP RX=" << stats.shtp_transfers_read
              << ", submitted TX=" << stats.shtp_transfers_written
              << ", decoded sensor events=" << stats.sensor_events
              << ", malformed=" << stats.malformed_headers
              << ", read errors=" << stats.read_errors
              << ", write errors=" << stats.write_errors << '\n';
    device.close();
    if (!saw_quaternion) {
      std::cerr << "UART bring-up failed: no rotation-vector sample decoded; successful host writes are not sensor acknowledgements.\n";
      return 1;
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "UART bring-up failed: " << e.what() << '\n'; return 1;
  }
}
