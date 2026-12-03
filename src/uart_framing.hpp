/* Standard UART-SHTP wire framing. SPDX-License-Identifier: MIT */
#ifndef BNO08X_UART_FRAMING_HPP
#define BNO08X_UART_FRAMING_HPP
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>
namespace bno08x::detail {
inline constexpr std::uint8_t kUartFlag = 0x7e;
inline constexpr std::uint8_t kUartEscape = 0x7d;
inline constexpr std::uint8_t kUartControl = 0;
inline constexpr std::uint8_t kUartShtp = 1;
struct UartFrame {
  std::uint8_t protocol;
  std::vector<std::uint8_t> payload;
};
std::vector<std::uint8_t> encodeUartFrame(std::uint8_t protocol,
                                        const std::uint8_t* data, std::size_t size);
class UartFrameDecoder {
 public:
  std::optional<UartFrame> feed(std::uint8_t byte);
  void reset() noexcept;
  std::uint64_t errors() const noexcept { return errors_; }
 private:
  bool inside_{false}, escaped_{false}, overflow_{false};
  std::vector<std::uint8_t> bytes_;
  std::uint64_t errors_{0};
};
struct UartAdvertisementInfo {
  bool well_formed{false};
  bool shtp_guid_seen{false};
  bool timeout_tag_seen{false};
  std::optional<std::uint32_t> timeout;
};
/// Parse a complete channel-0 advertisement cargo (without its SHTP header).
UartAdvertisementInfo inspectUartAdvertisement(const std::uint8_t*, std::size_t);
std::optional<std::uint32_t> uartAdvertisedTimeout(const std::uint8_t*, std::size_t);
} // namespace bno08x::detail
#endif
