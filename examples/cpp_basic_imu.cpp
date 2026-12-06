// =============================================================================
//  examples/cpp_basic_imu.cpp
//
//  Minimal but complete C++ usage of libbno08x_sdk: bring a BNO08x up over
//  spidev + libgpiod, stream the rotation vector at 100 Hz together with the
//  calibrated accelerometer and gyroscope, and print everything for a fixed
//  duration.
//
//  Build:
//      cmake -B build -DBUILD_EXAMPLES=ON && cmake --build build
//  Run (Jetson Orin Nano, SPI1 CS1 as HINTN):
//      sudo ./build/examples/cpp_basic_imu --hz 100 --seconds 10
//
//  SPDX-License-Identifier: MIT
//  Copyright (c) 2026 Winston Chou
// =============================================================================
#include <bno08x/bno085.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {

std::atomic<bool> g_running{true};

void onSignal(int) { g_running.store(false); }

struct Options {
  std::string spidev = "/dev/spidev2.1";
  std::string gpio_chip = "/dev/gpiochip0";
  unsigned hintn = 14;
  unsigned nrst = 18;
  int wake = -1;
  std::uint32_t speed_hz = 2000000;
  std::uint32_t reset_wait_ms = 0;
  unsigned read_window_bytes = 1020;
  double hz = 100.0;
  double seconds = 20.0;
  bool identify_only = false;
  bool gyro_integrated_rv = false;
  bool external_reset = false;
  bool fixed_window = false;
  bool verbose_stats = true;
};

void usage(const char* argv0) {
  std::cout
      << "Usage: " << argv0 << " [options]\n"
      << "  --spidev PATH        spidev node              (default /dev/spidev2.1)\n"
      << "  --gpio PATH          gpiochip node            (default /dev/gpiochip0)\n"
      << "  --hintn N            HINTN line offset        (default 14)\n"
      << "  --nrst N             NRST line offset         (default 18)\n"
      << "  --wake N             optional PS0/WAKE offset (default -1, disabled)\n"
      << "  --speed HZ           SPI clock in Hz          (default 2000000, max 3000000)\n"
      << "  --reset-wait-ms MS   settle delay after NRST  (default 0)\n"
      << "  --read-window N      payload bytes in fixed-window mode (4..1020, default 1020)\n"
      << "  --identify-only      verify boot reset notification + product IDs, then exit\n"
      << "  --hz N               report rate in Hz        (default 100)\n"
      << "  --seconds N          run duration             (default 20)\n"
      << "  --external-reset     do not request/drive NRST; reset externally before starting\n"
      << "  --fixed-window       compare single-transfer fixed-window receive\n"
      << "  --girv               use the 1 kHz gyro-integrated RV instead\n"
      << "  --quiet              suppress the final statistics table\n"
      << "  --help               show this text\n";
}

bool parseArgs(int argc, char** argv, Options& o) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const auto next = [&](std::string& dst) {
      if (i + 1 >= argc) {
        std::cerr << "missing value for " << arg << '\n';
        return false;
      }
      dst = argv[++i];
      return true;
    };
    const auto nextNum = [&](auto& dst) {
      std::string v;
      if (!next(v)) return false;
      try {
        using T = std::remove_reference_t<decltype(dst)>;
        dst = static_cast<T>(std::stoull(v));
      } catch (...) {
        std::cerr << "invalid number for " << arg << ": " << v << '\n';
        return false;
      }
      return true;
    };

    const auto nextDouble = [&](double& dst) {
      std::string v;
      if (!next(v)) return false;
      try {
        dst = std::stod(v);
      } catch (...) {
        std::cerr << "invalid number for " << arg << ": " << v << '\n';
        return false;
      }
      return true;
    };

    if (arg == "--help" || arg == "-h") {
      usage(argv[0]);
      std::exit(0);
    } else if (arg == "--spidev") {
      if (!next(o.spidev)) return false;
    } else if (arg == "--gpio") {
      if (!next(o.gpio_chip)) return false;
    } else if (arg == "--hintn") {
      if (!nextNum(o.hintn)) return false;
    } else if (arg == "--nrst") {
      if (!nextNum(o.nrst)) return false;
    } else if (arg == "--wake") {
      unsigned w = 0;
      if (!nextNum(w)) return false;
      o.wake = static_cast<int>(w);
    } else if (arg == "--speed") {
      if (!nextNum(o.speed_hz)) return false;
    } else if (arg == "--reset-wait-ms") {
      if (!nextNum(o.reset_wait_ms)) return false;
    } else if (arg == "--read-window") {
      if (!nextNum(o.read_window_bytes)) return false;
    } else if (arg == "--identify-only") {
      o.identify_only = true;
    } else if (arg == "--hz") {
      if (!nextDouble(o.hz)) return false;
    } else if (arg == "--seconds") {
      if (!nextDouble(o.seconds)) return false;
    } else if (arg == "--external-reset") {
      o.external_reset = true;
    } else if (arg == "--fixed-window") {
      o.fixed_window = true;
    } else if (arg == "--girv") {
      o.gyro_integrated_rv = true;
    } else if (arg == "--quiet") {
      o.verbose_stats = false;
    } else {
      std::cerr << "unknown option: " << arg << "\n\n";
      usage(argv[0]);
      return false;
    }
  }
  return true;
}

void printSample(const bno08x::Bno085& dev, std::uint64_t& sample) {
  const auto q = dev.quaternion();
  const auto e = dev.euler();
  const auto a = dev.accelerometer();
  const auto g = dev.gyroscope();

  std::cout << std::fixed << std::setprecision(4) << "  #" << std::setw(7) << ++sample << "  ";

  if (q) {
    std::cout << "q=(" << q->quaternion.w << ", " << q->quaternion.x << ", "
              << q->quaternion.y << ", " << q->quaternion.z << ")  ";
  } else {
    std::cout << "q=(      -      )  ";
  }
  if (e) {
    std::cout << "rpy=[" << std::setw(8) << e->roll << ", " << std::setw(8) << e->pitch << ", "
              << std::setw(8) << e->yaw << "]deg  ";
  }
  if (a) {
    std::cout << "acc=[" << std::setw(8) << a->value.x << ", " << std::setw(8) << a->value.y
              << ", " << std::setw(8) << a->value.z << "]m/s^2  ";
  }
  if (g) {
    std::cout << "gyr=[" << std::setw(8) << g->value.x << ", " << std::setw(8) << g->value.y
              << ", " << std::setw(8) << g->value.z << "]rad/s";
  }
  std::cout << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  if (!parseArgs(argc, argv, opt)) {
    return 2;
  }

  if (opt.hz <= 0.0 || opt.hz > 1000.0) {
    std::cerr << "--hz must be in (0, 1000]\n";
    return 2;
  }
  const auto interval = std::chrono::microseconds(
      static_cast<long long>(std::llround(1000000.0 / opt.hz)));

  bno08x::LinuxSpiHalConfig spi;
  spi.spidev_path = opt.spidev;
  spi.gpio_chip_path = opt.gpio_chip;
  spi.hintn_line_offset = opt.hintn;
  spi.nrst_line_offset = opt.nrst;
  spi.wake_line_offset = opt.wake;
  spi.max_speed_hz = opt.speed_hz;
  spi.reset_release_wait_ms = opt.reset_wait_ms;
  spi.read_window_bytes = opt.read_window_bytes;
  spi.verbose_bring_up = true;
  spi.control_reset = !opt.external_reset;
  spi.read_mode = opt.fixed_window ? bno08x::SpiReadMode::FixedWindow :
                                     bno08x::SpiReadMode::HeaderPeek;

  bno08x::Bno085::Config cfg;
  cfg.name = "cpp_basic_imu";
  cfg.hardware_reset_on_open = !opt.external_reset;
  cfg.reset_recovery_on_open = !opt.external_reset && !opt.identify_only;
  cfg.read_product_ids_on_open = !opt.identify_only;
  cfg.enable_default_stream_set = false;
  cfg.default_report_interval = interval;
  cfg.use_internal_service_thread = !opt.identify_only;
  cfg.auto_start_service_thread = !opt.identify_only;
  cfg.advert_timeout = opt.external_reset ? std::chrono::milliseconds(30000)
                                          : std::chrono::milliseconds(5000);
  if (opt.identify_only) {
    cfg.sensors.clear();
  } else if (opt.gyro_integrated_rv) {
    cfg.sensors = {
        {bno08x::SensorId::GyroIntegratedRotationVector, std::chrono::microseconds(1000)},
        {bno08x::SensorId::AccelerometerCalibrated, interval},
        {bno08x::SensorId::GyroscopeCalibrated, interval},
    };
  } else {
    cfg.sensors = {
        {bno08x::SensorId::RotationVector, interval},
        {bno08x::SensorId::AccelerometerCalibrated, interval},
        {bno08x::SensorId::GyroscopeCalibrated, interval},
        {bno08x::SensorId::MagneticFieldCalibrated, interval},
    };
  }
  if (!opt.identify_only) {
    cfg.dynamic_calibration = [] {
      bno08x::DynamicCalibrationConfig c;
      c.accel = true;
      c.gyro = true;
      c.mag = false;
      return c;
    }();
  }

  std::cout << "bno08x_sdk " << BNO08X_VERSION_STRING << " - basic IMU example\n";
  std::cout << "  transport : " << spi.spidev_path << " @ " << spi.max_speed_hz
            << " Hz (SPI mode 3), " << spi.gpio_chip_path << " HINTN=" << spi.hintn_line_offset
            << " NRST=" << spi.nrst_line_offset;
  if (spi.wake_line_offset >= 0) {
    std::cout << " WAKE=" << spi.wake_line_offset;
  }
  std::cout << '\n';
  std::cout << "  receive   : " << (opt.fixed_window ? "fixed-window/one-transfer" : "header-peek/repeated packet")
            << ", reset=" << (opt.external_reset ? "external (NRST untouched)" : "SDK-controlled") << '\n';
  if (!opt.identify_only) {
    std::cout << "  rate      : " << opt.hz << " Hz  (" << interval.count() << " us)\n";
  }
  std::cout << '\n';

  bno08x::Bno085 dev(std::make_unique<bno08x::LinuxSpiHal>(spi), std::move(cfg));

  dev.setOnSensorEvent([](const bno08x::SensorEvent& e) {
    // A real control application would publish this on a DDS/ROS 2 topic; the
    // callback runs on the SDK service thread, so keep it short and non-blocking.
    (void)e;
  });

  try {
    dev.open();
  } catch (const std::exception& ex) {
    std::cerr << "\nstart failed: " << ex.what() << '\n';
    std::cerr << "checklist: 1) SPI enabled (jetson-io.py / raspi-config) "
                 "2) udev rules installed 3) correct HINTN/NRST offsets "
                 "(see `gpioinfo " << opt.gpio_chip << "`) 4) PS0 and PS1 tied high\n";
    return 1;
  }

  if (opt.identify_only) {
    std::cout << "  boot      : EXEC reset-complete received\n";
    try {
      const auto ids = dev.getProductIds();
      std::cout << "  hub       : " << ids.summary() << '\n';
      dev.close();
      return 0;
    } catch (const std::exception& ex) {
      std::cerr << "\nproduct-ID query failed after boot: " << ex.what() << '\n';
      dev.close();
      return 1;
    }
  }

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  const auto ids = dev.cachedProductIds();
  if (ids) {
    std::cout << "  hub       : " << ids->summary() << '\n';
  }
  std::cout << "  sensors   : ";
  for (const auto id : dev.enabledSensors()) {
    std::cout << bno08x::toString(id) << ' ';
  }
  std::cout << "\n\n";

  std::uint64_t sample = 0;
  const auto started = std::chrono::steady_clock::now();
  const auto deadline =
      started + std::chrono::microseconds(static_cast<long long>(opt.seconds * 1e6));

  while (g_running.load() && std::chrono::steady_clock::now() < deadline) {
    printSample(dev, sample);
    // The SDK's own service thread keeps the cache fresh; the application only
    // paces its console output here.
    std::this_thread::sleep_for(interval);
  }

  const auto elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  const std::uint64_t events = dev.statistics().sensor_events;

  std::cout << '\n';
  std::cout << "read " << sample << " samples in " << std::fixed << std::setprecision(2)
            << elapsed << " s (" << std::setprecision(1) << (sample / (elapsed > 0 ? elapsed : 1))
            << " Hz)\n";
  std::cout << "hub delivered " << events << " decoded events\n";

  if (opt.verbose_stats) {
    const auto s = dev.statistics();
    std::cout << "\n  transport statistics\n";
    std::cout << "    SHTP transfers read       : " << s.shtp_transfers_read << '\n';
    std::cout << "    SHTP bytes read           : " << s.shtp_bytes_read << '\n';
    std::cout << "    SHTP transfers written    : " << s.shtp_transfers_written << '\n';
    std::cout << "    HINTN edge events         : " << s.irq_events << '\n';
    std::cout << "    spurious wake-ups         : " << s.irq_spurious << '\n';
    std::cout << "    malformed headers         : " << s.malformed_headers << '\n';
    std::cout << "    read/write errors         : " << s.read_errors << '/' << s.write_errors
              << '\n';
    std::cout << "    service cycles            : " << s.service_cycles << '\n';
    if (s.malformed_headers > 0) {
      std::cout << "    NOTE: malformed headers usually mean an SPI mode/clock "
                   "mismatch or a missing pull-up on HINTN.\n";
    }
  }

  dev.close();
  return 0;
}
