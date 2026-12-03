/* Linux standard UART-SHTP transport (not UART-RVC). SPDX-License-Identifier: MIT */
#ifndef BNO08X_LINUX_UART_HAL_HPP
#define BNO08X_LINUX_UART_HAL_HPP
#include <bno08x/export.hpp>
#include <bno08x/hal_interface.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

namespace bno08x {
struct BNO08X_API LinuxUartHalConfig {
  /// Required explicit tty path; no board-specific UART node is assumed.
  std::string device_path;
  /// BNO08x standard UART-SHTP is 3 Mbaud, 8N1, no RTS/CTS or XON/XOFF.
  std::uint32_t baud_rate{3000000};
  /// Deadline for a complete BSQ/BSN negotiation and paced frame transmission.
  std::chrono::milliseconds write_timeout{1000};
  /// Minimum gap after a byte, plus its calculated wire duration. >=100 us.
  /// This is host-side pacing, NOT a physical timing guarantee on USB bridges.
  std::uint32_t inter_byte_delay_us{100};
  /// Bound the receive queue while negotiating writes. Overflow is an error.
  unsigned max_queued_transfers{64};
  /// 0 learns BSN validity from SHTP GUID 0 advertisement tag 0x81 (preferred).
  /// A nonzero explicit override is only for a hub with a known timeout.
  std::chrono::milliseconds bsn_validity_override{0};
  /// Explicit compatibility mode for valid SHTP advertisements lacking tag 0x81.
  /// Request a fresh BSN for EACH write and submit the first byte immediately,
  /// without waiting/reusing the grant. Known advertised/override expiry still
  /// takes precedence. This cannot verify an unadvertised firmware timeout or
  /// protect against scheduler/driver latency; default remains strict/false.
  bool allow_missing_bsn_timeout{false};
  /// Ask the tty driver to reject subsequent opens (TIOCEXCL).
  bool exclusive{true};
  /// Capped transport diagnostics, at most 32 lines plus a suppression notice.
  bool verbose_bring_up{false};
  void validate() const;
};

/**
 * Experimental standard UART-SHTP foundation. Owns a raw nonblocking tty and a
 * bounded escaped-frame decoder. No SPI, GPIO, HINTN or UART-RVC handling.
 *
 * External reset only: reset() throws. Disable Bno085 hardware_reset_on_open
 * AND reset_recovery_on_open. Open this transport BEFORE externally resetting
 * the hub, so its unsolicited startup advertisement is captured. open() is
 * idempotent and never flushes an already-open transport.
 *
 * Receive timestamps mark host frame receipt, not a hardware HINTN edge.
 * BSQ/BSN is mandatory for writes; a fresh grant is requested for every frame.
 * A partially transmitted frame poisons writes until close/open and a hub reset.
 * Physical 3-Mbaud behavior and >=100-us byte gaps require target validation.
 */
class BNO08X_API LinuxUartHal final : public HalInterface {
 public:
  using Config = LinuxUartHalConfig;
  explicit LinuxUartHal(Config config);
  ~LinuxUartHal() override;
  LinuxUartHal(const LinuxUartHal&) = delete;
  LinuxUartHal& operator=(const LinuxUartHal&) = delete;
  LinuxUartHal(LinuxUartHal&&) noexcept;
  LinuxUartHal& operator=(LinuxUartHal&&) noexcept;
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
  const char* name() const noexcept override { return "linux_uart_shtp"; }
  std::string describe() const override;
  Statistics statistics() const override;
  void resetStatistics() noexcept override;
  int lastErrno() const noexcept;
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
} // namespace bno08x
#endif
