/*
 * src/shtp_framing.hpp - Transport-protocol framing helpers shared by the
 * Linux SPI HAL, MockHal and the unit tests.
 *
 * Keeping the header decode/encode in one place means a single, independently
 * tested implementation of the SHTP byte layout is used everywhere.
 *
 * Header layout (little endian, 4 bytes):
 *   byte 0..1  total transfer length, including these 4 bytes
 *   bit 15     continuation flag
 *   byte 2     channel
 *   byte 3     sequence number
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_SRC_SHTP_FRAMING_HPP
#define BNO08X_SRC_SHTP_FRAMING_HPP

#include <bno08x/hal_interface.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace bno08x {
namespace detail {

/// Decoded view of a 4-byte SHTP header.
struct ShtpHeader {
  std::uint16_t length{0};       ///< total transfer length including the header
  bool continuation{false};      ///< true when this is not the first fragment
  std::uint8_t channel{0};       ///< SHTP channel (0..7; BNO08x uses 0..5)
  std::uint8_t sequence{0};      ///< per-channel sequence number
  bool well_formed{false};       ///< false when the bytes cannot describe a transfer

  /// Payload bytes carried by this fragment (length - header).
  std::uint16_t payloadLength() const noexcept {
    return (length > shtp::kHeaderLength)
               ? static_cast<std::uint16_t>(length - shtp::kHeaderLength)
               : 0;
  }
};

/// Decode a 4-byte header.  Never throws; malformed input yields
/// well_formed == false.
ShtpHeader decodeHeader(const std::uint8_t bytes[shtp::kHeaderLength]) noexcept;

/// Encode a header for a fragment carrying @p payload_bytes of @p channel.
std::array<std::uint8_t, shtp::kHeaderLength> encodeHeader(std::uint16_t total_length,
                                                           bool continuation,
                                                           std::uint8_t channel,
                                                           std::uint8_t sequence) noexcept;

/**
 * @brief Split a hub payload into on-the-wire transfers, exactly the way
 *        shtp.c fragments cargo in txProcess().
 *
 * @return one entry per SPI transfer, each already carrying its 4-byte header.
 */
std::vector<std::vector<std::uint8_t>> fragmentPayload(const std::vector<std::uint8_t>& payload,
                                                       std::uint8_t channel,
                                                       std::uint8_t first_sequence = 0);

/// True when a header length is plausible for the SH-2 (>= header, <= max in).
bool isSaneLength(std::uint16_t length) noexcept;

}  // namespace detail
}  // namespace bno08x

#endif  // BNO08X_SRC_SHTP_FRAMING_HPP
