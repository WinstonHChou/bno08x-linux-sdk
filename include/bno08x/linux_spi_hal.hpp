/*
 * bno08x/linux_spi_hal.hpp - Linux SPI transport for the BNO08x, built on
 * spidev (SPI_IOC_MESSAGE) and libgpiod.
 *
 * Wiring assumptions (PS0/PS1 high for SPI boot mode) use a 4-wire SPI link
 * plus HINTN and, optionally, a host-controlled NRST line:
 *
 *   HINTN  active-low interrupt input, internal pull-up configured by the SDK
 *   NRST   active-low system reset output
 *
 * By default, read a 4-byte header, release CS, wait for HINTN, then repeat
 * the read for the advertised length (including its repeated header), as
 * documented in BNO08x datasheet section 1.3.1. Fixed-window continuous-CS
 * receive remains available for comparison. PS0/WAKE is not driven by this HAL;
 * writes require HINTN LOW and fail with a bounded timeout if it stays HIGH.
 *
 * The implementation is source-compatible with libgpiod v1.5/v1.6 and v2.x;
 * the version shim lives in the translation unit so no libgpiod symbol appears
 * in this header (users can compile the SDK without libgpiod headers present).
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_LINUX_SPI_HAL_HPP
#define BNO08X_LINUX_SPI_HAL_HPP

#include <bno08x/export.hpp>
#include <bno08x/hal_interface.hpp>
#include <bno08x/types.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace bno08x {

/// Physical SPI receive transaction strategy (both require target validation).
enum class SpiReadMode { HeaderPeek, FixedWindow };

/**
 * @brief Construction parameters for LinuxSpiHal.
 *
 * Every field is validated in validate() and again at open() time; invalid
 * values throw std::invalid_argument with a message that names the offending
 * field, so a mis-wired setup fails fast at start-up rather than mid-stream.
 */
struct BNO08X_API LinuxSpiHalConfig {
  /// Character device for the SPI bus, e.g. /dev/spidev2.1 (Jetson) or
  /// /dev/spidev0.0 (Raspberry Pi).
  std::string spidev_path{"/dev/spidev2.1"};

  /// libgpiod chip character device, e.g. /dev/gpiochip0.
  std::string gpio_chip_path{"/dev/gpiochip0"};

  /// Offset of the HINTN line inside @c gpio_chip_path (active-low input).
  unsigned int hintn_line_offset{14};

  /// Offset of the NRST line inside @c gpio_chip_path (active-low output).
  unsigned int nrst_line_offset{18};

  /// Optional active-low PS0/WAKE output on the same gpiochip (-1 disables).
  /// Held HIGH across reset for SPI boot selection, then pulsed LOW before
  /// host-initiated SPI writes when HINTN is HIGH (datasheet §1.2.4.3).
  int wake_line_offset{-1};

  /// Optional: resolve the offsets above by line *name* instead (libgpiod v2
  /// only, e.g. "PA.06").  When non-empty the name wins and the offset must be
  /// a legal fallback.
  std::string hintn_line_name;
  std::string nrst_line_name;
  std::string wake_line_name;

  /// SPI clock in Hz.  The BNO08x datasheet allows up to 7.8 MHz but signal
  /// integrity on jumper wires makes > 3 MHz unreliable, so the SDK refuses it.
  std::uint32_t max_speed_hz{2000000};

  /// HeaderPeek uses two separate, length-sized transactions, not a tail read.
  SpiReadMode read_mode{SpiReadMode::HeaderPeek};

  /// FixedWindow only: payload clocks after the header in one contiguous
  /// full-duplex SPI transfer (4 + read_window_bytes total clocks in bytes).
  /// Advertised payloads beyond this window fail before copying.
  unsigned read_window_bytes{1020};

  /// Maximum HINTN wait before a write or the repeated packet read. If no WAKE
  /// GPIO is configured, a sleeping sensor cannot be woken for host writes.
  std::chrono::milliseconds io_ready_timeout{125};

  /// SPI mode 0..3.  The BNO08x requires mode 3 (CPOL=1, CPHA=1); values other
  /// than 3 are accepted only when @c allow_non_mode3 is set, and then only for
  /// bring-up on custom carrier boards.
  std::uint8_t spi_mode{3};
  bool allow_non_mode3{false};

  std::uint8_t bits_per_word{8};

  /// Least-significant-bit first (true) or most-significant-bit first (false).
  /// The BNO08x is MSB-first; exposed for exotic board bring-up only.
  bool lsb_first{false};

  /// Consumer string recorded by the kernel for both GPIO line requests.
  std::string gpio_consumer{"bno08x"};

  /// Debounce window applied to HINTN edges, in microseconds.  Zero disables
  /// software-independent debouncing (hardware debounce is preferred).
  std::uint32_t hintn_debounce_us{0};

  /// When false, NRST is never requested or driven; reset() throws. Also set
  /// Bno085::Config hardware_reset_on_open and reset_recovery_on_open false
  /// when an external circuit/person owns reset.
  bool control_reset{true};

  /// NRST output drive mode (not a drive-strength setting).
  bool reset_open_drain{false};

  /// How long NRST is held asserted, in milliseconds.  Must be >= 18 ms.
  std::uint32_t reset_assert_ms{20};

  /// Optional settle delay after releasing NRST before waiting for boot HINTN.
  /// Defaults to 0 ms so reset() immediately guards against a stale latched-LOW
  /// HINTN and catches the ~94 ms boot assertion without sleeping past it.
  std::uint32_t reset_release_wait_ms{0};

  /// Maximum HINTN wait after reset(). HINTN readiness alone is not decoded
  /// SH-2 reset completion; Bno085 separately waits for the EXEC notification.
  std::chrono::milliseconds boot_wait_timeout{2000};

  /// Idle sleep inside read() when no transfer is pending, in microseconds.
  /// Keeps the CEVA command loops from spinning a core while still bounding
  /// per-command latency.  0 selects strict non-blocking behaviour.
  std::uint32_t idle_sleep_us{100};

  /// Extra delay inserted after every SPI write, in microseconds.  Some
  /// carrier boards need a small gap for the hub to latch the SHTP header
  /// before the next transaction; 0 disables it.
  std::uint32_t write_guard_us{0};

  /// Depth of the kernel edge-event queue drained by poll().
  unsigned int event_batch_size{64};

  /// Extra flags passed to open() on the spidev node (e.g. O_CLOEXEC is always
  /// added by the SDK).
  std::string device_open_hint;

  /// Log reset, raw headers and transfer errors to stderr; capped at 32 lines
  /// plus a suppression notice per open() session.
  bool verbose_bring_up{false};

  /// Compile-time ceiling imposed by the build (BNO08X_MAX_SPI_SPEED_HZ).
  static constexpr std::uint32_t kSpeedHardLimitHz = BNO08X_MAX_SPI_SPEED_HZ;
  /// Practical minimum: below this the hub's SHTP timing cannot be met.
  static constexpr std::uint32_t kSpeedFloorHz = 100000;

  /// Validate all fields, throwing std::invalid_argument with the offending
  /// field named in the message.  Returns true when a fallback warning was produced.
  bool validate(std::string& warnings) const;
};

/**
 * @brief Concrete spidev + libgpiod HAL used on NVIDIA Jetson and Raspberry Pi.
 *
 * Exception behaviour:
 *   - std::invalid_argument  invalid configuration
 *   - std::system_error      open/ioctl/GPIO failure, with errno and the path
 *   - std::runtime_error     protocol-level impossibility (bad header, too-large
 *                            payload) that cannot be represented as an errno
 *
 * Every resource (spidev descriptor, gpiochip descriptor, both line requests,
 * the edge-event buffer) is owned by the instance and released by the
 * destructor, which is safe to call from any thread that is not inside a
 * transfer.
 */
class BNO08X_API LinuxSpiHal final : public HalInterface {
 public:  // NOLINT(readability-identifier-naming)
  struct Impl;  ///< Opaque; defined in src/linux_spi_hal.cpp.

  /// Shorthand so call sites may write `LinuxSpiHal::Config`.
  using Config = LinuxSpiHalConfig;

  explicit LinuxSpiHal(Config cfg = defaultConfig());
  ~LinuxSpiHal() override;

  LinuxSpiHal(const LinuxSpiHal&) = delete;
  LinuxSpiHal& operator=(const LinuxSpiHal&) = delete;
  LinuxSpiHal(LinuxSpiHal&&) noexcept;
  LinuxSpiHal& operator=(LinuxSpiHal&&) noexcept;

  /// Sensible Jetson Orin Nano / JetPack defaults (SPI1 CS1 as HINTN).
  static Config defaultConfig() noexcept;
  /// Sensible Raspberry Pi 4/5 defaults (SPI0 CS0, GPIO17/27).
  static Config raspberryPiConfig() noexcept;

  /// The configuration in use (may differ from the one supplied if validate()
  /// clamped a value).
  const Config& config() const noexcept;

  // ---- HalInterface -------------------------------------------------------
  /// Acquire resources; do not pulse reset. NRST is initially HIGH when owned.
  /// Bno085::Config::hardware_reset_on_open owns the startup reset decision.
  void open() override;
  void close() noexcept override;
  bool isOpen() const noexcept override;
  int read(std::uint8_t* buffer, unsigned len, std::uint32_t& timestamp_us) override;
  int write(const std::uint8_t* data, unsigned len) override;
  std::uint32_t getTimeUs() const noexcept override;
  void reset() override;
  PollResult poll(std::chrono::milliseconds timeout, unsigned max_messages) override;
  bool dataReady() const noexcept override;
  const char* name() const noexcept override { return "linux_spi"; }
  std::string describe() const override;

  // ---- diagnostics --------------------------------------------------------
  /// Snapshot of all transport counters collected so far.
  Statistics statistics() const;
  void resetStatistics() noexcept;
  /// errno of the most recent failing ioctl, or 0 when none is pending.
  int lastErrno() const noexcept;

 private:
  std::unique_ptr<Impl> impl_;
};

}  // namespace bno08x

#endif  // BNO08X_LINUX_SPI_HAL_HPP
