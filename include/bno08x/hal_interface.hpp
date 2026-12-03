/*
 * bno08x/hal_interface.hpp - Transport abstraction used by the Bno085 driver.
 *
 * The abstract HAL exists so the SDK core never knows whether bytes travelled
 * over spidev, i2c-dev, a UART, a simulator, or straight out of a recorded
 * transcript. It is also the seam for hardware-free unit testing.
 *
 * The contract is a C++ restatement of the CEVA @c sh2_Hal_t callback set
 * (sh2_hal.h); implementations therefore have to honour exactly the same
 * invariants.  sh2_err.h return codes are mirrored in bno08x::status so this
 * header can be included without exposing any CEVA symbol.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_HAL_INTERFACE_HPP
#define BNO08X_HAL_INTERFACE_HPP

#include <bno08x/export.hpp>
#include <bno08x/types.hpp>

#include <chrono>
#include <cstdint>
#include <string>

namespace bno08x {

/// Return codes mirrored from the upstream @c sh2_err.h (never redefined there).
namespace status {
inline constexpr int kOk = 0;          ///< success
inline constexpr int kError = -1;      ///< general error
inline constexpr int kBadParam = -2;   ///< bad parameter
inline constexpr int kInProgress = -3; ///< operation in progress
inline constexpr int kIo = -4;         ///< physical communication error
inline constexpr int kHub = -5;        ///< error reported by the sensor hub
inline constexpr int kTimeout = -6;    ///< operation timed out
}  // namespace status

/// Wire-format constants of the Sensor Hub Transport Protocol.
namespace shtp {
inline constexpr unsigned kHeaderLength = 4;      ///< bytes in front of every transfer
inline constexpr unsigned kMaxTransferIn = 1024;  ///< longest inbound SPI transfer
inline constexpr unsigned kMaxPayloadIn = 1024;
inline constexpr unsigned kMaxTransferOut = 128;  ///< longest outbound SPI transfer
inline constexpr unsigned kMaxPayloadOut = 128;
}  // namespace shtp

/**
 * @brief Outcome of a HAL::poll() batching call.
 */
struct BNO08X_API PollResult {
  /// Readiness events: HINTN edges for GPIO transports, tty readability for
  /// UART (at most one per poll). This is not a decoded report count.
  unsigned events{0};
  /// True if @c timeout elapsed before @c max_messages events were seen.
  bool timed_out{false};
  /// Wall time spent inside the call, for latency telemetry.
  std::chrono::microseconds elapsed{0};
};

/**
 * @brief Abstract byte-level transport towards an SH-2 sensor hub.
 *
 * Thread-safety: a HAL instance is driven by a single service thread plus the
 * thread performing a synchronous SH-2 command.  Implementations must therefore
 * serialise physical access internally (the Linux SPI HAL does so with a
 * dedicated transfer mutex).
 *
 * Lifecycle: open() ... [read/write/poll] ... close().  The destructor must be
 * safe to call on a still-open instance.
 */
class BNO08X_API HalInterface {
 public:
  HalInterface() = default;
  virtual ~HalInterface();

  HalInterface(const HalInterface&) = delete;
  HalInterface& operator=(const HalInterface&) = delete;
  // Concrete HALs are moved by value in some embedding patterns (for example
  // when a factory builds the transport and hands it to the device), so the
  // base has to stay movable; derived classes rely on this.
  HalInterface(HalInterface&&) noexcept = default;
  HalInterface& operator=(HalInterface&&) noexcept = default;

  /// Open the transport.  Must throw std::system_error / std::runtime_error on
  /// failure rather than returning a status.
  virtual void open() = 0;

  /// Release every kernel resource.  Idempotent and never throwing.
  virtual void close() noexcept = 0;

  /// True between a successful open() and the following close().
  virtual bool isOpen() const noexcept = 0;

  /**
   * @brief Read one complete SHTP transfer, if any is pending.
   *
   * Contract inherited from @c sh2_Hal_t::read:
   *   - On success the caller's buffer holds one transfer (4-byte header +
   *     any payload bytes in this fragment) and the number of bytes is returned
   *     (> 0). A logical SHTP cargo may span multiple transfers.
   *   - When no transfer is complete the function returns 0 without blocking
   *     indefinitely; implementations may apply a short internal sleep to keep
   *     the CEVA service loops off the CPU.
   *   - @p timestamp_us is loaded with the host microsecond stamp closest to
   *     the moment the data was sampled, which the SH-2 layer uses to build
   *     64-bit event timestamps.
   *
   * @throws std::system_error on an unrecoverable ioctl/transfer failure.
   */
  virtual int read(std::uint8_t* buffer, unsigned len, std::uint32_t& timestamp_us) = 0;

  /**
   * @brief Write one complete SHTP transfer (header included by the caller).
   *
   * @return number of bytes accepted (normally @p len), 0 when the device is
   *         not ready and the write should be retried, or a negative
   *         bno08x::status code on failure.  Implementations must not report 0
   *         for an error condition, otherwise the CEVA layer spins.
   */
  virtual int write(const std::uint8_t* data, unsigned len) = 0;

  /// Monotonic microsecond counter (may wrap; the SH-2 layer handles rollover).
  virtual std::uint32_t getTimeUs() const noexcept = 0;

  /**
   * @brief Request the transport's reset mechanism, if supported.
   *
   * Linux SPI and I2C can pulse NRST if the HAL owns the line. This does not
   * prove decoded reset completion. In external-reset configurations (always
   * for UART-SHTP), reset() throws; disable Bno085 startup/recovery hardware reset.
   */
  virtual void reset() = 0;

  /**
   * @brief Wait for transport readiness, with a global timeout and event cap.
   * GPIO transports report HINTN edges; UART reports tty readability.
   *
   * This is the batching primitive the service loop uses to drain bursts
   * (up to 1 kHz) without busy-waiting.  It must return as soon as an event
   * arrives and must never consume the pending SHTP data itself.
   */
  virtual PollResult poll(std::chrono::milliseconds timeout, unsigned max_messages) = 0;

  /// True when the hub is currently asserting the active-low HINTN line.
  virtual bool dataReady() const noexcept = 0;

  /// Short transport identifier for logs and diagnostics ("linux_spi", "mock", ...).
  virtual const char* name() const noexcept = 0;

  /**
   * @brief Transport counters.
   *
   * Optional: a minimal transport may leave the defaults, in which case the
   * SDK still runs, only without bus-level telemetry.
   */
  virtual Statistics statistics() const { return Statistics{}; }

  /// Return every counter to zero.
  virtual void resetStatistics() noexcept {}

  /**
   * @brief Optional hook for transports that can surface extra diagnostics.
   *
   * Default implementation returns a placeholder description.  Override to
   * expose bus/chip/line coordinates in error messages.
   */
  virtual std::string describe() const;
};

}  // namespace bno08x

#endif  // BNO08X_HAL_INTERFACE_HPP
