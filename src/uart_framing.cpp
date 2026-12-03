/* Original implementation of SHTP v1.10 section 4. SPDX-License-Identifier: MIT */
#include "uart_framing.hpp"
#include <bno08x/hal_interface.hpp>
#include <stdexcept>
namespace bno08x::detail {
std::vector<std::uint8_t> encodeUartFrame(std::uint8_t protocol,
                                        const std::uint8_t* data, std::size_t size) {
  if (size > shtp::kMaxTransferIn || (!data && size))
    throw std::invalid_argument("UART frame exceeds bounded capacity or has null data");
  std::vector<std::uint8_t> out;
  out.reserve(2 * (size + 1) + 2);
  out.push_back(kUartFlag);
  const auto append = [&out](std::uint8_t c) {
    if (c == kUartFlag || c == kUartEscape) {
      out.push_back(kUartEscape); out.push_back(static_cast<std::uint8_t>(c ^ 0x20u));
    } else out.push_back(c);
  };
  append(protocol);
  for (std::size_t i = 0; i < size; ++i) append(data[i]);
  out.push_back(kUartFlag);
  return out;
}
void UartFrameDecoder::reset() noexcept {
  inside_ = escaped_ = overflow_ = false;
  bytes_.clear(); errors_ = 0;
}
std::optional<UartFrame> UartFrameDecoder::feed(std::uint8_t byte) {
  if (byte == kUartFlag) {
    std::optional<UartFrame> result;
    if (inside_ && (escaped_ || overflow_)) ++errors_;
    else if (inside_ && !bytes_.empty())
      result = UartFrame{bytes_[0], {bytes_.begin() + 1, bytes_.end()}};
    // A flag also starts the next frame; repeated/shared flags are harmless.
    inside_ = true; escaped_ = overflow_ = false; bytes_.clear();
    return result;
  }
  if (!inside_ || overflow_) return std::nullopt;
  if (escaped_) { byte ^= 0x20u; escaped_ = false; }
  else if (byte == kUartEscape) { escaped_ = true; return std::nullopt; }
  if (bytes_.size() >= shtp::kMaxTransferIn + 1) {
    overflow_ = true; bytes_.clear();
  } else bytes_.push_back(byte);
  return std::nullopt;
}
UartAdvertisementInfo inspectUartAdvertisement(const std::uint8_t* data, std::size_t size) {
  if (!data || size < 1 || data[0] != 0) return {};
  bool shtp_guid = false;
  UartAdvertisementInfo info;
  for (std::size_t i = 1; i < size;) {
    if (size - i < 2) return {};
    const unsigned tag = data[i++];
    const unsigned n = data[i++];
    if (n > size - i) return {};
    if (tag == 1) {
      if (n != 4) return {};
      shtp_guid = data[i] == 0 && data[i+1] == 0 && data[i+2] == 0 && data[i+3] == 0;
      info.shtp_guid_seen = info.shtp_guid_seen || shtp_guid;
    } else if (tag == 0x81 && shtp_guid) {
      // An invalid or duplicate timeout must not qualify as a missing tag.
      if (info.timeout_tag_seen) return {};
      info.timeout_tag_seen = true;
      if (n != 4) { i += n; continue; }
      const auto value = static_cast<std::uint32_t>(data[i]) |
          (static_cast<std::uint32_t>(data[i+1]) << 8) |
          (static_cast<std::uint32_t>(data[i+2]) << 16) |
          (static_cast<std::uint32_t>(data[i+3]) << 24);
      if (value) info.timeout = value;
    }
    i += n;
  }
  info.well_formed = true;
  return info;
}
std::optional<std::uint32_t> uartAdvertisedTimeout(const std::uint8_t* data, std::size_t size) {
  return inspectUartAdvertisement(data,size).timeout;
}
} // namespace bno08x::detail
