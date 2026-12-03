/*
 * src/shtp_framing.cpp - SHTP header decode/encode and fragmentation logic.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "shtp_framing.hpp"

#include <algorithm>

namespace bno08x {
namespace detail {

namespace {

/// Largest payload that fits in one outbound transfer, as enforced by shtp.c
/// (`SH2_HAL_MAX_TRANSFER_OUT - SHTP_HDR_LEN`).
constexpr std::uint16_t kMaxFragmentPayload =
    static_cast<std::uint16_t>(shtp::kMaxTransferOut - shtp::kHeaderLength);

}  // namespace

ShtpHeader decodeHeader(const std::uint8_t bytes[shtp::kHeaderLength]) noexcept {
  ShtpHeader h;
  if (bytes == nullptr) {
    return h;
  }
  // shtp.c computes: payloadLen = (in[0] + (in[1] << 8)) & (~0x8000)
  const std::uint16_t raw =
      static_cast<std::uint16_t>(bytes[0] | (static_cast<std::uint16_t>(bytes[1]) << 8));
  h.length = static_cast<std::uint16_t>(raw & 0x7FFFu);
  h.continuation = (bytes[1] & 0x80u) != 0u;
  h.channel = bytes[2];
  h.sequence = bytes[3];

  // Channel 0 carries valid SHTP control/advertisement traffic.
  const bool channel_ok = h.channel < 8u;
  h.well_formed = channel_ok && isSaneLength(h.length) &&
                  (!h.continuation || h.length >= shtp::kHeaderLength);
  return h;
}

std::array<std::uint8_t, shtp::kHeaderLength> encodeHeader(std::uint16_t total_length,
                                                            bool continuation,
                                                            std::uint8_t channel,
                                                            std::uint8_t sequence) noexcept {
  std::uint16_t len_field = static_cast<std::uint16_t>(total_length & 0x7FFFu);
  if (continuation) {
    len_field = static_cast<std::uint16_t>(len_field | 0x8000u);
  }
  std::array<std::uint8_t, shtp::kHeaderLength> out{};
  out[0] = static_cast<std::uint8_t>(len_field & 0x00FFu);
  out[1] = static_cast<std::uint8_t>((len_field >> 8) & 0xFFu);
  out[2] = channel;
  out[3] = sequence;
  return out;
}

bool isSaneLength(std::uint16_t length) noexcept {
  return (length >= shtp::kHeaderLength) && (length <= shtp::kMaxTransferIn);
}

std::vector<std::vector<std::uint8_t>> fragmentPayload(const std::vector<std::uint8_t>& payload,
                                                       std::uint8_t channel,
                                                       std::uint8_t first_sequence) {
  std::vector<std::vector<std::uint8_t>> transfers;
  if (payload.empty() || payload.size() > shtp::kMaxTransferIn - 4 || channel == 0u || channel >= 8u) {
    return transfers;
  }

  std::size_t remaining = payload.size();
  std::size_t cursor = 0;
  bool continuation = false;
  std::uint8_t seq = first_sequence;

  while (remaining > 0u) {
    const std::size_t chunk = std::min<std::size_t>(remaining, kMaxFragmentPayload);
    const std::uint16_t total = static_cast<std::uint16_t>(chunk + shtp::kHeaderLength);

    std::vector<std::uint8_t> transfer;
    transfer.reserve(total);
    const auto hdr = encodeHeader(static_cast<std::uint16_t>(remaining + 4), continuation, channel, seq);
    transfer.insert(transfer.end(), hdr.begin(), hdr.end());
    transfer.insert(transfer.end(), payload.begin() + static_cast<std::ptrdiff_t>(cursor),
                    payload.begin() + static_cast<std::ptrdiff_t>(cursor + chunk));

    transfers.push_back(std::move(transfer));

    remaining -= chunk;
    cursor += chunk;
    continuation = true;  // every later fragment is a continuation
    ++seq;
  }
  return transfers;
}

}  // namespace detail
}  // namespace bno08x
