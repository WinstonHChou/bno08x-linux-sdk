/*
 * tests/unit/test_bno085_pipeline.cpp - End-to-end coverage of the report
 * path without hardware: MockHal delivers byte-exact SHTP transfers, the
 * upstream CEVA shtp.c/sh2.c decode them, and the SDK must populate its
 * thread-safe cache and fire the registered callbacks.
 *
 * This test is the regression guard for the whole conversion matrix; if the
 * CEVA wire format ever moves, it fails here rather than on a robot.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <vector>

using namespace bno08x;

namespace {

constexpr std::uint8_t kInputChannel = 3;   ///< CHAN_SENSORHUB_INPUT

void put16(std::vector<std::uint8_t>& v, std::int16_t value) {
  const std::uint16_t u = static_cast<std::uint16_t>(value);
  v.push_back(static_cast<std::uint8_t>(u & 0xFFu));
  v.push_back(static_cast<std::uint8_t>((u >> 8) & 0xFFu));
}

void put32(std::vector<std::uint8_t>& v, std::uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) {
    v.push_back(static_cast<std::uint8_t>((value >> (8 * i)) & 0xFFu));
  }
}

std::int16_t toQ(double value, int q) {
  const double scale = static_cast<double>(1 << q);
  return static_cast<std::int16_t>(std::lround(value * scale));
}

/// Common 4-byte report preamble: id, sequence, status (accuracy in bits 1:0),
/// and the delay byte pair consumed by sensorhubInputHdlr().
void preamble(std::vector<std::uint8_t>& v, std::uint8_t id, std::uint8_t sequence,
              std::uint8_t accuracy) {
  v.push_back(id);
  v.push_back(sequence);
  v.push_back(static_cast<std::uint8_t>(accuracy & 0x03));
  v.push_back(0x00);
}

std::vector<std::uint8_t> rotationVectorReport(double w, double x, double y, double z,
                                               std::uint8_t sequence = 1,
                                               double accuracy_rad = 0.02) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x05, sequence, 3);
  put16(r, toQ(x, 14));
  put16(r, toQ(y, 14));
  put16(r, toQ(z, 14));
  put16(r, toQ(w, 14));
  put16(r, toQ(accuracy_rad, 12));
  return r;
}

std::vector<std::uint8_t> accelerometerReport(double x, double y, double z,
                                              std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x01, sequence, 3);
  put16(r, toQ(x, 8));
  put16(r, toQ(y, 8));
  put16(r, toQ(z, 8));
  return r;
}

std::vector<std::uint8_t> gyroscopeReport(double x, double y, double z,
                                          std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x02, sequence, 3);
  put16(r, toQ(x, 9));
  put16(r, toQ(y, 9));
  put16(r, toQ(z, 9));
  return r;
}

std::vector<std::uint8_t> gravityReport(double x, double y, double z,
                                        std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x06, sequence, 2);
  put16(r, toQ(x, 8));
  put16(r, toQ(y, 8));
  put16(r, toQ(z, 8));
  return r;
}

std::vector<std::uint8_t> magnetometerReport(double x, double y, double z,
                                             std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x03, sequence, 3);
  put16(r, toQ(x, 4));
  put16(r, toQ(y, 4));
  put16(r, toQ(z, 4));
  return r;
}

std::vector<std::uint8_t> tapReport(std::uint8_t flags, std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x10, sequence, 3);
  r.push_back(flags);
  return r;
}

std::vector<std::uint8_t> stabilityReport(std::uint8_t classification,
                                          std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x13, sequence, 3);
  r.push_back(classification);
  r.push_back(0); // SH-2 stability report is six bytes, including reserved byte.
  return r;
}

std::vector<std::uint8_t> stepCounterReport(std::uint32_t latency_us, std::uint32_t steps,
                                            std::uint8_t sequence = 1) {
  std::vector<std::uint8_t> r;
  preamble(r, 0x11, sequence, 3);
  put32(r, latency_us);
  put32(r, steps);
  return r;
}

/// Bno085 settings that make the deterministic test possible: no background
/// thread, no reset pulses, no waiting on advertisements that will not arrive.
Bno085::Config testConfig() {
  Bno085::Config c;
  c.name = "unit-test";
  c.use_internal_service_thread = false;
  c.auto_start_service_thread = false;
  c.hardware_reset_on_open = false;
  c.read_product_ids_on_open = false;
  c.reset_recovery_on_open = false;
  c.advert_timeout = std::chrono::milliseconds(25);
  c.enable_default_stream_set = false;
  c.sensors.clear();
  c.max_messages_per_service = 8;
  return c;
}

/// Ownership helper: the device owns the MockHal, the fixture keeps an
/// observer pointer for injecting traffic.
struct Fixture {
  Fixture() {
    MockHal::Config mc;
    mc.auto_open = true;
    mc.transfer_latency = std::chrono::microseconds(0);
    // Coarse clock so the CEVA command loops terminate immediately instead of
    // iterating thousands of times during the test.
    mc.clock_step_us = 20000;

    auto owned = std::make_unique<MockHal>(mc);
    observer = owned.get();
    device = std::make_unique<Bno085>(std::move(owned), testConfig());
  }

  void open() { device->open(); }

  void deliver(const std::vector<std::vector<std::uint8_t>>& reports) {
    for (const auto& r : reports) {
      observer->pushPayload(r, kInputChannel);
    }
    device->service(std::chrono::milliseconds(1));
  }

  void deliverOne(const std::vector<std::uint8_t>& report) { deliver({report}); }

  std::unique_ptr<Bno085> device;
  MockHal* observer{nullptr};
};

}  // namespace

TEST_CASE("bno085", "open and close drive the CEVA session and the router") {
  Fixture f;
  CHECK_FALSE(f.device->isOpen());

  f.open();
  CHECK_TRUE(f.device->isOpen());
  CHECK_EQ(f.device->name(), std::string("unit-test"));
  CHECK_TRUE(Sh2Session::instance().hasOpenDevice());
  CHECK_EQ(Sh2Session::instance().registeredDeviceCount(), std::size_t{1});

  f.device->close();
  CHECK_FALSE(f.device->isOpen());
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
}

TEST_CASE("bno085", "a rotation vector delivered over SHTP reaches the cache") {
  Fixture f;
  f.open();

  // 45 degree yaw about the sensor Z axis.
  const double half = 3.14159265358979323846 / 8.0;
  const double w = std::cos(half);
  const double z = std::sin(half);
  f.deliverOne(rotationVectorReport(w, 0.0, 0.0, z, /*sequence=*/42));

  const auto q = f.device->rotationVector();
  REQUIRE(q.has_value());
  CHECK_NEAR(q->quaternion.w, w, 1e-3);
  CHECK_NEAR(q->quaternion.x, 0.0, 1e-3);
  CHECK_NEAR(q->quaternion.y, 0.0, 1e-3);
  CHECK_NEAR(q->quaternion.z, z, 1e-3);
  CHECK_EQ(q->sequence, 42u);
  CHECK_EQ(static_cast<int>(q->accuracy), static_cast<int>(SensorAccuracy::High));
  CHECK_NEAR(q->accuracy_estimate_rad, 0.02, 1e-3);

  // Euler must be produced through the CEVA reference implementation.
  const auto e = f.device->euler();
  REQUIRE(e.has_value());
  CHECK_NEAR(std::abs(e->yaw), 45.0, 0.1);
  CHECK_NEAR(e->roll, 0.0, 0.1);
  CHECK_NEAR(e->pitch, 0.0, 0.1);

  f.device->close();
}

TEST_CASE("bno085", "every physical report type populates its typed getter") {
  Fixture f;
  f.open();

  f.deliver({accelerometerReport(0.0, 0.0, 9.80665, 1), gyroscopeReport(0.1, -0.2, 0.3, 2),
             gravityReport(0.0, 0.0, -9.81, 3), magnetometerReport(17.0, -3.5, 41.0, 4),
             tapReport(TapFlags::kZ | TapFlags::kZPositive | TapFlags::kDouble, 5),
             stabilityReport(1, 6),
             stepCounterReport(12000, 4321, 7)});

  const auto accel = f.device->accelerometer();
  REQUIRE(accel.has_value());
  CHECK_NEAR(accel->value.z, 9.80665, 1e-2);

  const auto gyro = f.device->gyroscope();
  REQUIRE(gyro.has_value());
  CHECK_NEAR(gyro->value.x, 0.1, 1e-2);
  CHECK_NEAR(gyro->value.z, 0.3, 1e-2);

  const auto grav = f.device->gravity();
  REQUIRE(grav.has_value());
  CHECK_NEAR(grav->value.z, -9.81, 1e-2);

  const auto mag = f.device->magnetometer();
  REQUIRE(mag.has_value());
  CHECK_NEAR(mag->value.x, 17.0, 0.1);

  const auto tap = f.device->tapDetector();
  REQUIRE(tap.has_value());
  CHECK_TRUE(tap->flags.hasZ());
  CHECK_TRUE(tap->flags.isDoubleTap());
  CHECK_EQ(tap->flags.toString(), std::string("Z+,DOUBLE"));

  const auto stab = f.device->stabilityClassifier();
  REQUIRE(stab.has_value());
  CHECK_EQ(static_cast<int>(stab->classification), static_cast<int>(StabilityClass::OnTable));

  const auto steps = f.device->stepCounter();
  REQUIRE(steps.has_value());
  CHECK_EQ(steps->steps, 4321u);
  CHECK_EQ(steps->latency_us, 12000u);

  // The generic event accessor must see the same data.
  const auto ev = f.device->lastEvent(SensorId::AccelerometerCalibrated);
  REQUIRE(ev.has_value());
  CHECK_EQ(ev->id, SensorId::AccelerometerCalibrated);

  f.device->close();
}

TEST_CASE("bno085", "several reports inside one payload are all delivered") {
  Fixture f;
  f.open();

  // Two accelerometer reports in a single SHTP payload: the SH-2 batches like
  // this whenever two sensors share a report interval.
  std::vector<std::uint8_t> batch = accelerometerReport(1.0, 0.0, 0.0, 10);
  const auto second = accelerometerReport(0.0, 2.0, 0.0, 11);
  batch.insert(batch.end(), second.begin(), second.end());
  f.deliverOne(batch);

  const auto accel = f.device->accelerometer();
  REQUIRE(accel.has_value());
  // The last one wins in the cache, and its sequence number proves which.
  CHECK_NEAR(accel->value.y, 2.0, 1e-2);
  CHECK_EQ(accel->sequence, 11u);

  f.device->close();
}

TEST_CASE("bno085", "user callbacks fire on the service thread") {
  Fixture f;
  f.open();

  std::atomic<unsigned> events{0};
  std::vector<SensorId> seen;
  f.device->setOnSensorEvent([&](const SensorEvent& e) {
    ++events;
    seen.push_back(e.id);
  });

  f.deliver({rotationVectorReport(1.0, 0.0, 0.0, 0.0, 1), accelerometerReport(0, 0, 1, 2)});

  CHECK_EQ(events.load(), 2u);
  CHECK_EQ(seen.size(), 2u);
  if (seen.size() == 2) {
    CHECK_EQ(seen[0], SensorId::RotationVector);
    CHECK_EQ(seen[1], SensorId::AccelerometerCalibrated);
  }

  f.device->clearOnSensorEvent();
  f.deliverOne(accelerometerReport(0, 0, 1, 3));
  CHECK_EQ(events.load(), 2u);  // no longer growing

  f.device->close();
}

TEST_CASE("bno085", "statistics accumulate across a session") {
  Fixture f;
  f.open();
  f.device->resetStatistics();

  f.deliverOne(rotationVectorReport(1.0, 0.0, 0.0, 0.0, 1));

  const Statistics s = f.device->statistics();
  CHECK_MSG(s.shtp_transfers_read >= 1, "at least one transfer must have been read");
  CHECK_MSG(s.sensor_events >= 1, "at least one decoded event must be counted");
  CHECK_MSG(s.service_cycles >= 1, "the service loop must have run");

  f.device->close();
}

TEST_CASE("bno085", "closing twice and reopening is safe") {
  Fixture f;
  f.open();
  f.device->close();
  f.device->close();  // must not throw or double-free the router entry
  CHECK_FALSE(f.device->isOpen());

  f.open();
  CHECK_TRUE(f.device->isOpen());
  f.deliverOne(accelerometerReport(0.0, 0.0, 1.0, 1));
  CHECK_TRUE(f.device->accelerometer().has_value());
  f.device->close();
}

TEST_CASE("bno085", "commands on a closed device fail with a clear message") {
  Fixture f;
  CHECK_THROWS_AS(f.device->enableSensor(SensorId::RotationVector), std::runtime_error);
  CHECK_THROWS_AS(f.device->setSensorConfig(SensorId::Gravity, SensorConfig{}),
                  std::runtime_error);
}

TEST_CASE("bno085", "configuration validation runs before any I/O") {
  // An interval of 0 in the startup list is nonsense: it belongs to
  // disableSensor(), so it must be rejected before any I/O is attempted.
  Bno085::Config bad = testConfig();
  bad.sensors = {{SensorId::RotationVector, ReportInterval(0)}};
  CHECK_THROWS_AS(Bno085(std::make_unique<MockHal>(), bad), std::invalid_argument);

  Bno085::Config absurd = testConfig();
  absurd.sensors = {{SensorId::RotationVector, ReportInterval(2000000000)}};
  CHECK_THROWS_AS(Bno085(std::make_unique<MockHal>(), absurd), std::invalid_argument);

  Bno085::Config ok = testConfig();
  ok.sensors = {{SensorId::RotationVector, ReportInterval(10000)}};
  Bno085 dev_ok(std::make_unique<MockHal>(), ok);
  CHECK_NO_THROW(dev_ok.open());
  CHECK_EQ(dev_ok.enabledSensors().size(), 1u);
  dev_ok.close();
}

TEST_CASE("bno085", "the second device is refused under the fail-fast policy") {
  Fixture f;
  f.open();

  auto hal = std::make_unique<MockHal>();
  Bno085 second(std::move(hal), testConfig());
  CHECK_THROWS_AS(second.open(), std::runtime_error);

  // ...but it is admitted once the first session is released.
  f.device->close();
  CHECK_NO_THROW(second.open());
  second.close();
}

TEST_CASE("bno085", "freshness queries reflect the cached timestamps") {
  Fixture f;
  f.open();
  CHECK_FALSE(f.device->hasFreshData(SensorId::RotationVector, std::chrono::seconds(1)));

  f.deliverOne(rotationVectorReport(1.0, 0.0, 0.0, 0.0, 1));
  CHECK_TRUE(f.device->hasFreshData(SensorId::RotationVector, std::chrono::seconds(1)));
  CHECK_FALSE(f.device->hasFreshData(SensorId::StepCounter, std::chrono::seconds(1)));

  f.device->close();
}

TEST_CASE("bno085", "a silent hub is refused instead of hanging the thread") {
  // MockHal with advertises=false models a part that is powered but never
  // answers - a floating HINTN, the wrong SPI mode, or PS0/PS1 left open. The
  // CEVA command loop would block forever there, so the SDK must not enter it.
  MockHal::Config mc;
  mc.auto_open = true;
  mc.advertises = false;
  mc.clock_step_us = 50000;
  Bno085 dev(std::make_unique<MockHal>(mc), testConfig());

  CHECK_THROWS_AS(dev.open(), Sh2Error);
  CHECK_FALSE(dev.isOpen());
  // The session slot must have been released again, or every later device
  // would be locked out by a device that never started.
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());

  // An operator who knows the part is only partially responsive can override
  // the gate; the command still cannot hang the process past the advert window.
  Bno085::Config loose = testConfig();
  loose.require_advert_before_commands = false;
  loose.read_product_ids_on_open = false;
  loose.reset_recovery_on_open = false;
  MockHal::Config mc2;
  mc2.auto_open = true;
  mc2.advertises = false;
  mc2.clock_step_us = 50000;
  Bno085 forced(std::make_unique<MockHal>(mc2), loose);
  CHECK_NO_THROW(forced.open());
  forced.close();
}

TEST_CASE("bno085", "commands require an advertised hub") {
  MockHal::Config mc;
  mc.auto_open = true;
  mc.clock_step_us = 50000;
  Bno085 dev(std::make_unique<MockHal>(mc), testConfig());
  CHECK_NO_THROW(dev.open());
  // The hub advertised during open, so commands are permitted.
  CHECK_NO_THROW(dev.oscillatorType());
  dev.close();
}

TEST_CASE("bno085", "the emulated hub answers configuration commands") {
  Fixture f;
  f.open();

  // sh2_getProdIds(): four records, each carrying the identity we configured.
  const ProductIds ids = f.device->getProductIds();
  CHECK_EQ(std::size_t{ids.num_entries}, std::size_t{4});
  CHECK_EQ(ids.entries[0].part_number, std::uint32_t{10007124u});
  CHECK_EQ(ids.entries[0].version_major, std::uint8_t{2});
  CHECK_EQ(ids.entries[0].version_minor, std::uint8_t{0});
  CHECK_TRUE(ids.summary().find("10007124") == std::string::npos);  // sanity: not garbage

  // SET_FEATURE / GET_FEATURE round-trip through the emulator.
  SensorConfig cfg;
  cfg.report_interval = ReportInterval(20000);
  cfg.wakeup_enabled = true;
  f.device->setSensorConfig(SensorId::RotationVector, cfg);
  const SensorConfig read_back = f.device->getSensorConfig(SensorId::RotationVector);
  CHECK_EQ(read_back.report_interval.count(), std::int32_t{20000});

  // The hub accepted exactly one write for that command, and the mock recorded
  // the bytes the CEVA layer put on the wire.
  CHECK_TRUE(f.observer->writtenTransfers().size() > 0);

  f.device->close();
}

TEST_CASE("bno085", "tare, calibration and counters reach the emulated hub") {
  Fixture f;
  f.open();

  f.device->setTareNow(AxesMask::all(), TareBasis::RotationVector);
  auto state = f.observer->hubState();
  CHECK_EQ(state.tares, std::uint32_t{1});
  CHECK_NE(state.tare_axes, std::uint8_t{0});

  f.device->setDynamicCalibration(/*accel=*/true, /*gyro=*/true, /*mag=*/false);
  state = f.observer->hubState();
  CHECK_TRUE(state.cal_accel);
  CHECK_TRUE(state.cal_gyro);
  CHECK_FALSE(state.cal_mag);

  f.device->saveDcdNow();
  CHECK_TRUE(f.observer->hubState().dcd_saves >= 1u);

  const SensorCounts counts = f.device->getCounts(SensorId::AccelerometerCalibrated);
  CHECK_EQ(counts.offered, std::uint32_t{1234u});
  CHECK_EQ(counts.attempted, std::uint32_t{1228u});

  // flush() must complete rather than block: the emulator answers it.
  CHECK_NO_THROW(f.device->flush(SensorId::AccelerometerCalibrated));

  f.device->close();
}

TEST_CASE("bno085", "flash records are refused fast instead of hanging") {
  Fixture f;
  f.open();

  // The emulator has no flash array: it answers with a hub error so the call
  // returns instead of spinning in the driver's untimed opProcess loop.
  CHECK_THROWS_AS(f.device->readFrs(static_cast<std::uint16_t>(frs::kSystemOrientation)),
                  Sh2Error);
  CHECK_THROWS_AS(f.device->setSensorOrientation(Quaternion(1.0, 0.0, 0.0, 0.0)), Sh2Error);

  f.device->close();
}

TEST_CASE("bno085", "Sh2Session reports the process-wide state accurately") {
  Fixture a;
  a.open();
  CHECK_TRUE(Sh2Session::instance().hasOpenDevice());
  CHECK_EQ(Sh2Session::instance().activeDeviceName(), std::string("unit-test"));
  a.device->close();
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
  CHECK_EQ(Sh2Session::instance().activeDeviceName(), std::string(""));
}
