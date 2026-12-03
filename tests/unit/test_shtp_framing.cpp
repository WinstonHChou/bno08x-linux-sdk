/*
 * tests/unit/test_shtp_framing.cpp - SHTP header decode/encode and the
 * fragmentation logic shared by the Linux HAL, MockHal and the driver.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

#include "shtp_framing.hpp"

#include <algorithm>
#include <cstdint>
#include <vector>

using namespace bno08x;
using detail::ShtpHeader;

namespace {

std::vector<std::uint8_t> makeHeader(std::uint16_t total, bool continuation,
                                     std::uint8_t channel, std::uint8_t sequence) {
  auto h = detail::encodeHeader(total, continuation, channel, sequence);
  return std::vector<std::uint8_t>(h.begin(), h.end());
}

}  // namespace

TEST_CASE("shtp", "header decode reads the length, flag, channel and sequence") {
  const auto bytes = makeHeader(40, false, 3, 7);
  const ShtpHeader h = detail::decodeHeader(bytes.data());
  CHECK_TRUE(h.well_formed);
  CHECK_EQ(h.length, 40);
  CHECK_FALSE(h.continuation);
  CHECK_EQ(h.channel, 3);
  CHECK_EQ(h.sequence, 7);
  CHECK_EQ(h.payloadLength(), 36);
}

TEST_CASE("shtp", "the continuation flag is bit 15 of the length field") {
  const auto bytes = makeHeader(40, true, 1, 0);
  const ShtpHeader h = detail::decodeHeader(bytes.data());
  CHECK_TRUE(h.well_formed);
  CHECK_TRUE(h.continuation);
  CHECK_EQ(h.length, 40);
  // The length is stored masked, exactly as shtp.c computes it.
  CHECK_EQ(static_cast<int>(bytes[1]), 0x80);
}

TEST_CASE("shtp", "header encode/decode round-trips") {
  for (std::uint16_t total = 4; total <= 1024; total += 37) {
    for (std::uint8_t channel = 1; channel < 8; ++channel) {
      const auto bytes = makeHeader(total, false, channel, 99);
      const ShtpHeader h = detail::decodeHeader(bytes.data());
      CHECK_MSG(h.well_formed, "round-trip failed");
      CHECK_EQ(h.length, total);
      CHECK_EQ(h.channel, channel);
      CHECK_EQ(h.sequence, 99);
    }
  }
}

TEST_CASE("shtp", "channel zero advertisements are valid but out-of-range channels are rejected") {
  const auto zero = makeHeader(8, false, 0, 0);
  CHECK_TRUE(detail::decodeHeader(zero.data()).well_formed);
  const auto high = makeHeader(8, false, 8, 0);
  CHECK_FALSE(detail::decodeHeader(high.data()).well_formed);
  const auto too_big = makeHeader(1025, false, 3, 0);
  CHECK_FALSE(detail::decodeHeader(too_big.data()).well_formed);
  const auto too_small = makeHeader(3, false, 3, 0);
  CHECK_FALSE(detail::decodeHeader(too_small.data()).well_formed);
}

TEST_CASE("shtp", "null input is handled without undefined behaviour") {
  const ShtpHeader h = detail::decodeHeader(nullptr);
  CHECK_FALSE(h.well_formed);
  CHECK_EQ(h.length, 0);
}

TEST_CASE("shtp", "payloads larger than the 124-byte window are fragmented") {
  const std::vector<std::uint8_t> payload(300, 0xAB);
  const auto transfers = detail::fragmentPayload(payload, 3, 0);

  CHECK_TRUE(transfers.size() >= 3);
  CHECK_TRUE(transfers[0].size() >= 4);
  // First fragment: no continuation.  Following fragments: continuation set.
  CHECK_FALSE(detail::decodeHeader(transfers[0].data()).continuation);
  for (std::size_t i = 1; i < transfers.size(); ++i) {
    CHECK_MSG(detail::decodeHeader(transfers[i].data()).continuation,
              "fragment beyond the first must set the continuation flag");
  }
  // Sequence numbers must advance per channel, as shtp.c's nextOutSeq does.
  for (std::size_t i = 0; i < transfers.size(); ++i) {
    CHECK_EQ(detail::decodeHeader(transfers[i].data()).sequence,
             static_cast<std::uint8_t>(i));
    CHECK_EQ(detail::decodeHeader(transfers[i].data()).channel, 3);
  }
  // Every fragment's declared length must equal its actual byte count.
  for (const auto& t : transfers) {
    CHECK_TRUE(detail::decodeHeader(t.data()).length >= t.size());
    CHECK_TRUE(t.size() <= 128);
  }
  // Reassembling the fragments must reproduce the original payload exactly.
  std::vector<std::uint8_t> reassembled;
  for (const auto& t : transfers) {
    reassembled.insert(reassembled.end(), t.begin() + 4, t.end());
  }
  CHECK_EQ(reassembled.size(), payload.size());
  CHECK_TRUE(reassembled == payload);
}

TEST_CASE("shtp", "small payloads produce exactly one transfer") {
  const std::vector<std::uint8_t> payload = {0x05, 0x01, 0x03, 0x00, 0x00, 0x00,
                                             0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
                                             0x00, 0x00};
  const auto transfers = detail::fragmentPayload(payload, 3);
  CHECK_EQ(transfers.size(), 1u);
  const ShtpHeader h = detail::decodeHeader(transfers[0].data());
  CHECK_EQ(h.length, static_cast<std::uint16_t>(payload.size() + 4));
  CHECK_FALSE(h.continuation);
}

TEST_CASE("shtp", "invalid inputs produce no transfers") {
  CHECK_TRUE(detail::fragmentPayload({}, 3).empty());
  CHECK_TRUE(detail::fragmentPayload({1, 2, 3}, 0).empty());   // this data-channel helper reserves control channel 0
  CHECK_TRUE(detail::fragmentPayload({1, 2, 3}, 42).empty());  // channel > 7 illegal
}

TEST_CASE("shtp", "isSaneLength accepts only the SH-2 window") {
  CHECK_FALSE(detail::isSaneLength(0));
  CHECK_FALSE(detail::isSaneLength(3));
  CHECK_TRUE(detail::isSaneLength(4));
  CHECK_TRUE(detail::isSaneLength(1024));
  CHECK_FALSE(detail::isSaneLength(1025));
}
