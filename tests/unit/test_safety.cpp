/* Audit regressions. SPDX-License-Identifier: MIT */
#include "unit_test.hpp"
#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>
#include <atomic>
#include <chrono>
#include <thread>
using namespace bno08x;
namespace {
Bno085::Config cfg() {
  Bno085::Config c;
  c.name = "safety"; c.hardware_reset_on_open = false;
  c.read_product_ids_on_open = false; c.reset_recovery_on_open = false;
  c.use_internal_service_thread = false; c.auto_start_service_thread = false;
  c.enable_default_stream_set = false; c.sensors.clear();
  c.advert_timeout = std::chrono::milliseconds(2);
  c.max_messages_per_service = 32;
  return c;
}
std::vector<std::uint8_t> rotation() {
  return {5, 1, 3, 0, 0, 0, 0, 0, 0, 0, 0, 64, 0, 0};
}
}
TEST_CASE("safety", "inactive objects cannot command the active CEVA session") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 a(std::move(h), cfg()); a.open();
  Bno085 b(std::make_unique<MockHal>(), cfg());
  auto before = observer->hubState().tares;
  CHECK_THROWS_AS(b.clearTare(), std::runtime_error);
  CHECK_THROWS_AS(b.getSensorConfig(SensorId::RotationVector), std::runtime_error);
  CHECK_EQ(observer->hubState().tares, before);
  a.close();
  CHECK_THROWS_AS(a.clearTare(), std::runtime_error);
}
TEST_CASE("safety", "destruction releases the session for an allocated successor") {
  auto first = std::make_unique<Bno085>(std::make_unique<MockHal>(), cfg());
  Bno085 next(std::make_unique<MockHal>(), cfg());
  first->open(); first.reset();
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
  CHECK_NO_THROW(next.open());
}
TEST_CASE("safety", "move assignment stops the destination worker and releases its lease") {
  auto c = cfg(); c.use_internal_service_thread = true; c.auto_start_service_thread = true;
  Bno085 destination(std::make_unique<MockHal>(), c); destination.open();
  Bno085 source(std::make_unique<MockHal>(), cfg());
  destination = std::move(source);
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
  CHECK_NO_THROW(destination.open());
}
TEST_CASE("safety", "advertised then silent commands time out") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  observer->setHubEmulation(false);
  const auto start = std::chrono::steady_clock::now();
  CHECK_THROWS_AS(dev.getProductIds(), Sh2Error);
  CHECK_TRUE(std::chrono::steady_clock::now() - start < std::chrono::seconds(2));
}
TEST_CASE("safety", "zero-progress writes have a finite deadline") {
  class BusyHal final : public HalInterface {
   public:
    void open() override { h.open(); }
    void close() noexcept override { h.close(); }
    bool isOpen() const noexcept override { return h.isOpen(); }
    int read(std::uint8_t* b, unsigned n, std::uint32_t& t) override { return h.read(b,n,t); }
    int write(const std::uint8_t*, unsigned) override { return 0; }
    std::uint32_t getTimeUs() const noexcept override { return h.getTimeUs(); }
    void reset() override { h.reset(); }
    PollResult poll(std::chrono::milliseconds t, unsigned n) override { return h.poll(t,n); }
    bool dataReady() const noexcept override { return h.dataReady(); }
    const char* name() const noexcept override { return "busy"; }
    Statistics statistics() const override { return h.statistics(); }
    MockHal h;
  };
  Bno085 dev(std::make_unique<BusyHal>(), cfg()); dev.open();
  CHECK_THROWS_AS(dev.getProductIds(), Sh2Error);
}
TEST_CASE("safety", "FRS responses cannot exceed caller capacity") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open(); observer->setHubEmulation(false);
  for (unsigned offset = 0; offset <= frs::kMaxFrsWords; offset += 2) {
    std::vector<std::uint8_t> response(16, 0);
    response[0] = 0xf3; response[1] = 0x20;
    response[2] = static_cast<std::uint8_t>(offset);
    response[3] = static_cast<std::uint8_t>(offset >> 8);
    observer->pushPayload(response, 2);
  }
  CHECK_THROWS_AS(dev.readFrs(frs::kSystemOrientation), Sh2Error);
}
TEST_CASE("safety", "truncated reports are discarded before decode") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  observer->pushPayload({5,1,3,0,0}, 3);
  dev.service(std::chrono::milliseconds(0));
  CHECK_FALSE(dev.quaternion().has_value());
}
TEST_CASE("safety", "inbound fragmentation is reconstructed by CEVA") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  std::vector<std::uint8_t> reports;
  for (unsigned i = 0; i < 30; ++i) {
    auto r = rotation(); reports.insert(reports.end(), r.begin(), r.end());
  }
  observer->pushPayload(reports, 3);
  dev.service(std::chrono::milliseconds(0));
  CHECK_EQ(dev.statistics().sensor_events, std::uint64_t{30});
}
TEST_CASE("safety", "throwing callbacks do not poison dispatch or shutdown") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  dev.setOnSensorEvent([](const SensorEvent&) { throw std::runtime_error("intentional callback failure"); });
  observer->pushPayload(rotation(), 3);
  CHECK_NO_THROW(dev.service(std::chrono::milliseconds(0)));
  CHECK_NO_THROW(dev.close());
}
TEST_CASE("safety", "callback commands are rejected before touching CEVA state") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  bool rejected = false;
  dev.setOnSensorEvent([&](const SensorEvent&) {
    try { dev.clearTare(); } catch (const std::runtime_error&) { rejected = true; }
  });
  observer->pushPayload(rotation(), 3); dev.service(std::chrono::milliseconds(0));
  CHECK_TRUE(rejected);
  CHECK_EQ(observer->hubState().tares, std::uint32_t{0});
}
TEST_CASE("safety", "manual callback may destroy its device without dangling state") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  auto dev = std::make_unique<Bno085>(std::move(h), cfg()); dev->open();
  dev->setOnSensorEvent([&](const SensorEvent&) { dev.reset(); });
  observer->pushPayload(rotation(), 3);
  dev->service(std::chrono::milliseconds(0));
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
}
TEST_CASE("safety", "pump callback destruction does not dereference the destroyed public object") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  auto dev = std::make_unique<Bno085>(std::move(h), cfg()); dev->open();
  dev->setOnSensorEvent([&](const SensorEvent&) { dev.reset(); });
  observer->pushPayload(rotation(), 3);
  CHECK_EQ(dev->pumpFor(std::chrono::milliseconds(10)), std::uint64_t{1});
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
}
TEST_CASE("safety", "worker callback may destroy its device safely") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  auto c = cfg(); c.use_internal_service_thread = true; c.auto_start_service_thread = true;
  auto dev = std::make_unique<Bno085>(std::move(h), c);
  std::atomic<bool> destroyed{false};
  dev->setOnSensorEvent([&](const SensorEvent&) { dev.reset(); destroyed.store(true); });
  dev->open(); observer->pushPayload(rotation(), 3);
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (!destroyed.load() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  CHECK_TRUE(destroyed.load());
  while (Sh2Session::instance().hasOpenDevice() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
}
TEST_CASE("safety", "reinitialize permits later commands and close invalidates cache") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), cfg()); dev.open();
  CHECK_NO_THROW(dev.reinitialize()); CHECK_NO_THROW(dev.getProductIds());
  observer->pushPayload(rotation(), 3); dev.service(std::chrono::milliseconds(0));
  CHECK_TRUE(dev.quaternion().has_value());
  dev.close(); CHECK_FALSE(dev.quaternion().has_value()); CHECK_FALSE(dev.cachedProductIds().has_value());
}
