/*
 * tests/unit/test_hal_config.cpp - Configuration validation and the failure
 * paths a field engineer hits first (missing device nodes, bad clocks).
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

#include <bno08x/hal_interface.hpp>
#include <bno08x/linux_spi_hal.hpp>
#include <bno08x/mock_hal.hpp>

#include <stdexcept>
#include <string>

using namespace bno08x;

TEST_CASE("hal-config", "the shipped defaults are internally consistent") {
  const LinuxSpiHalConfig c;
  CHECK_EQ(c.max_speed_hz, 2000000u);
  CHECK_EQ(static_cast<int>(c.spi_mode), 3);
  CHECK_EQ(c.bits_per_word, 8);
  CHECK_TRUE(c.reset_assert_ms >= 18u);
  CHECK_MSG(c.max_speed_hz <= LinuxSpiHalConfig::kSpeedHardLimitHz,
            "the shipped default must never exceed the hard ceiling");
  CHECK_FALSE(c.allow_non_mode3);
  CHECK_FALSE(c.lsb_first);
  CHECK_NE(c.hintn_line_offset, c.nrst_line_offset);
}

TEST_CASE("hal-config", "SPI mode 3 is enforced") {
  LinuxSpiHalConfig c;
  std::string warnings;
  c.spi_mode = 0;
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.spi_mode = 3;
  CHECK_NO_THROW(c.validate(warnings));

  // Bring-up escape hatch: accepted, but never silently.
  c.spi_mode = 1;
  c.allow_non_mode3 = true;
  CHECK_NO_THROW(c.validate(warnings));
}

TEST_CASE("hal-config", "clock speed is clamped to the supported window") {
  LinuxSpiHalConfig c;
  std::string warnings;

  c.max_speed_hz = 4000000u;  // above the 3 MHz ceiling
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);

  c.max_speed_hz = 50000u;  // below the usable floor
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);

  c.max_speed_hz = LinuxSpiHalConfig::kSpeedHardLimitHz;
  CHECK_NO_THROW(c.validate(warnings));
}

TEST_CASE("hal-config", "a reset pulse shorter than the datasheet minimum is refused") {
  LinuxSpiHalConfig c;
  std::string warnings;
  c.reset_assert_ms = 5;
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);

  c.reset_assert_ms = 18;
  CHECK_NO_THROW(c.validate(warnings));
}

TEST_CASE("hal-config", "GPIO collisions and empty paths are caught") {
  LinuxSpiHalConfig c;
  std::string warnings;

  c.spidev_path.clear();
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.spidev_path = "/dev/spidev0.0";

  c.gpio_chip_path.clear();
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.gpio_chip_path = "/dev/gpiochip0";

  c.nrst_line_offset = c.hintn_line_offset;
  c.hintn_line_name.clear();
  c.nrst_line_name.clear();
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);

  c.event_batch_size = 1;
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.event_batch_size = 64;
  c.nrst_line_offset = c.hintn_line_offset + 1u;
  CHECK_NO_THROW(c.validate(warnings));
}

TEST_CASE("hal-config", "the Raspberry Pi preset is self-consistent") {
  const auto c = LinuxSpiHal::raspberryPiConfig();
  std::string warnings;
  CHECK_NO_THROW(c.validate(warnings));
  CHECK_EQ(c.spidev_path, std::string("/dev/spidev0.0"));
  CHECK_NE(c.hintn_line_offset, c.nrst_line_offset);
}

TEST_CASE("hal-config", "opening a non-existent spidev node throws std::system_error") {
  LinuxSpiHalConfig c = LinuxSpiHal::defaultConfig();
  c.spidev_path = "/dev/definitely-not-an-spidev-node";
  c.gpio_chip_path = "/dev/definitely-not-a-gpiochip";

  LinuxSpiHal hal(c);
  CHECK_FALSE(hal.isOpen());
  CHECK_THROWS_AS(hal.open(), std::system_error);
  CHECK_FALSE(hal.isOpen());
  CHECK_NE(hal.describe().find("linux_spi"), std::string::npos);
}

TEST_CASE("hal-config", "operations on a closed HAL are safe no-ops") {
  LinuxSpiHal hal(LinuxSpiHal::defaultConfig());
  std::uint32_t ts = 0;
  std::uint8_t buf[8] = {0};

  CHECK_EQ(hal.read(buf, sizeof(buf), ts), 0);
  CHECK_EQ(hal.write(buf, sizeof(buf)), 0 - 1);
  CHECK_EQ(static_cast<int>(hal.poll(std::chrono::milliseconds(1), 4).events), 0);
  CHECK_FALSE(hal.dataReady());
  hal.resetStatistics();
  CHECK_EQ(hal.statistics().shtp_transfers_read, 0u);
  // reset() on a closed device is a programming error and must say so loudly.
  CHECK_THROWS_AS(hal.reset(), std::runtime_error);
}

TEST_CASE("hal-config", "MockHal satisfies the HAL contract") {
  MockHal::Config mc;
  mc.auto_open = true;
  mc.clock_step_us = 1000;
  // This test owns the queue byte-for-byte, so the boot advertisement (a
  // transfer of its own) must not be injected.
  mc.advertises = false;
  MockHal hal(mc);

  CHECK_TRUE(hal.isOpen());
  CHECK_EQ(std::string(hal.name()), std::string("mock"));

  const std::vector<std::uint8_t> payload = {0x01, 0x02, 0x03, 0x04};
  hal.pushPayload(payload, 3);
  CHECK_TRUE(hal.pendingTransfers() > 0);
  CHECK_TRUE(hal.dataReady());

  std::uint8_t buffer[64] = {0};
  std::uint32_t timestamp = 0;
  const int n = hal.read(buffer, sizeof(buffer), timestamp);
  CHECK_MSG(n > 0, "a queued transfer must be returned");
  CHECK_EQ(static_cast<std::size_t>(n), payload.size() + 4);
  CHECK_EQ(buffer[2], 3);  // channel byte
  CHECK_EQ(hal.pendingTransfers(), 0u);

  const std::vector<std::uint8_t> out = {0xAA, 0xBB, 0xCC};
  CHECK_EQ(hal.write(out.data(), static_cast<unsigned>(out.size())),
           static_cast<int>(out.size()));
  CHECK_EQ(hal.writtenTransfers().size(), 1u);
  CHECK_EQ(hal.lastWrite(), out);

  hal.setNextWriteStatus(status::kIo);
  CHECK_EQ(hal.write(out.data(), static_cast<unsigned>(out.size())), status::kIo);

  hal.raiseIrq(5);
  const auto pr = hal.poll(std::chrono::milliseconds(10), 8);
  CHECK_MSG(pr.events > 0, "poll must report queued edges");

  hal.setNextReadThrows(true);
  CHECK_THROWS_AS(hal.read(buffer, sizeof(buffer), timestamp), std::system_error);

  hal.reset();
  CHECK_EQ(hal.resetCount(), 1u);
  hal.close();
  CHECK_FALSE(hal.isOpen());
}

TEST_CASE("hal-config", "MockHal rejects transfers that do not fit") {
  MockHal::Config mc;
  mc.advertises = false;
  MockHal hal(mc);
  const std::vector<std::uint8_t> big(200, 0x5A);
  hal.pushPayload(big, 3);
  const auto queued = hal.pendingTransfers();
  CHECK_TRUE(queued >= 1);

  std::uint8_t buffer[8] = {0};
  std::uint32_t ts = 0;
  // Only 8 bytes available: the transfer is refused rather than truncated,
  // matching the contract CEVA relies on.
  const std::size_t before = hal.pendingTransfers();
  CHECK_EQ(hal.read(buffer, sizeof(buffer), ts), 0);
  CHECK_EQ(hal.pendingTransfers(), before);
}

TEST_CASE("hal-config", "MockHal advertises like a real hub unless told not to") {
  MockHal::Config mc;
  mc.auto_open = true;
  MockHal hal(mc);

  // A powered hub sends one EXEC-channel reset-complete notification; the
  // driver depends on it, so the mock must too.
  CHECK_TRUE(hal.hasAdvertised());
  CHECK_EQ(hal.pendingTransfers(), 1u);

  // The advertisement is a 1-byte EXEC payload: 4 header bytes + 1 payload byte.
  std::uint8_t buffer[16] = {0};
  std::uint32_t ts = 0;
  const int n = hal.read(buffer, sizeof(buffer), ts);
  CHECK_EQ(n, 5);
  CHECK_EQ(buffer[2], std::uint8_t{1});  // CHAN_EXECUTABLE_DEVICE
  CHECK_EQ(buffer[4], std::uint8_t{1});  // EXECUTABLE_DEVICE_RESP_RESET_COMPLETE

  // A reset re-advertises, because that is exactly what real silicon does.
  hal.reset();
  CHECK_TRUE(hal.hasAdvertised());
  CHECK_EQ(hal.pendingTransfers(), 1u);

  // A silent hub is what a mis-wired part looks like.
  MockHal::Config silent;
  silent.auto_open = true;
  silent.advertises = false;
  MockHal dead(silent);
  CHECK_FALSE(dead.hasAdvertised());
  CHECK_EQ(dead.pendingTransfers(), 0u);
}

TEST_CASE("hal-config", "receive strategy and readiness bounds are validated") {
  LinuxSpiHalConfig c;
  std::string warnings;
  CHECK_TRUE(c.read_mode == SpiReadMode::HeaderPeek);
  CHECK_TRUE(c.control_reset);
  CHECK_EQ(c.reset_release_wait_ms, 0u);
  CHECK_EQ(c.wake_line_offset, -1);
  CHECK_EQ(c.io_ready_timeout.count(), 125);
  c.io_ready_timeout = std::chrono::milliseconds(-1);
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.io_ready_timeout = std::chrono::milliseconds(1001);
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.io_ready_timeout = std::chrono::milliseconds(0);
  c.read_mode = static_cast<SpiReadMode>(99);
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.read_mode = SpiReadMode::FixedWindow;
  CHECK_NO_THROW(c.validate(warnings));
  c.wake_line_offset = -2;
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.wake_line_offset = 1025;
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.wake_line_offset = static_cast<int>(c.hintn_line_offset);
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.wake_line_offset = static_cast<int>(c.nrst_line_offset);
  CHECK_THROWS_AS(c.validate(warnings), std::invalid_argument);
  c.control_reset = false;
  CHECK_NO_THROW(c.validate(warnings));  // unused NRST does not collide with WAKE
  c.wake_line_offset = 22;
  c.nrst_line_offset = c.hintn_line_offset;
  CHECK_NO_THROW(c.validate(warnings));
}

TEST_CASE("hal-config", "HAL interface description is informative") {
  MockHal hal;
  const std::string d = hal.describe();
  CHECK_TRUE(d.find("mock") != std::string::npos);
}
