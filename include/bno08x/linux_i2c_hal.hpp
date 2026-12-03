/* Linux I2C-SHTP transport for BNO08x. SPDX-License-Identifier: MIT */
#ifndef BNO08X_LINUX_I2C_HAL_HPP
#define BNO08X_LINUX_I2C_HAL_HPP

#include <bno08x/hal_interface.hpp>

#include <memory>

namespace bno08x {

struct BNO08X_API LinuxI2cHalConfig {
  /// Required Linux i2c-dev adapter path, e.g. /dev/i2c-7. No bus is assumed.
  std::string device_path;
  /// Unshifted 7-bit address: 0x4a (SA0 low) or 0x4b (SA0 high).
  unsigned address{0x4a};
  std::string gpio_chip_path{"/dev/gpiochip0"};
  /// Required chip-local GPIO offset of the active-low HINTN input.
  int hintn_line_offset{-1};
  /// Optional active-low NRST output on the same gpiochip. -1 never requests
  /// NRST. Defaults to push-pull (required on TXB0108-buffered headers such as
  /// Jetson Orin Nano); set reset_open_drain=true only for open-drain lines.
  int nrst_line_offset{-1};
  /// NRST output drive mode (false = push-pull, true = open-drain).
  bool reset_open_drain{false};
  /// Optional settle delay after releasing NRST before sampling HINTN.
  /// Defaults to 0 ms because HINTN is idle HIGH on release and BNO085 times
  /// out unanswered H_INTN assertions after ~10 ms (datasheet §1.2.4.1); sleeping
  /// across the ~94 ms boot assertion can miss startup.
  std::chrono::milliseconds reset_release_wait{0};
  /// Maximum interval to obtain the second read after a header-only read.
  /// Does not bound an in-flight kernel I2C transaction (e.g. clock stretching).
  std::chrono::milliseconds continuation_timeout{125};
  bool verbose_bring_up{false};  ///< Capped diagnostics per open session.

  void validate() const;
};

/**
 * Experimental I2C-SHTP using raw I2C messages, each terminated by STOP.
 * Reads require HINTN; no blind I2C polling, register reads or SMBus fallback.
 * Uses an adapter with clock-stretch support; does not change adapter settings.
 * Receive timestamps are host I2C read-start times, not hardware edge times.
 *
 * open() does not pulse reset. When NRST is configured, reset() pulses it
 * active-low (push-pull by default, or open-drain when reset_open_drain=true);
 * Bno085::Config::hardware_reset_on_open calls it at startup. Otherwise no
 * NRST line is requested: disable both hardware_reset_on_open and
 * reset_recovery_on_open and reset externally. PS0/PS1 must be LOW at reset.
 */
class BNO08X_API LinuxI2cHal final : public HalInterface {
 public:
  using Config = LinuxI2cHalConfig;
  explicit LinuxI2cHal(Config config);
  ~LinuxI2cHal() override;

  const Config& config() const noexcept;
  void open() override;
  void close() noexcept override;
  bool isOpen() const noexcept override;
  int read(std::uint8_t*, unsigned, std::uint32_t&) override;
  int write(const std::uint8_t*, unsigned) override;
  std::uint32_t getTimeUs() const noexcept override;
  void reset() override;
  PollResult poll(std::chrono::milliseconds, unsigned) override;
  bool dataReady() const noexcept override;
  const char* name() const noexcept override { return "linux_i2c_shtp"; }
  std::string describe() const override;
  Statistics statistics() const override;
  void resetStatistics() noexcept override;
  int lastErrno() const noexcept;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace bno08x
#endif
