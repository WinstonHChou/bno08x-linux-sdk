/* C callback exception preservation regressions. SPDX-License-Identifier: MIT */
#include "unit_test.hpp"
#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>
#include <cerrno>
#include <system_error>
using namespace bno08x;
namespace {
Bno085::Config config() {
  Bno085::Config c;
  c.name = "transport-errors";
  c.hardware_reset_on_open = c.reset_recovery_on_open = false;
  c.read_product_ids_on_open = false;
  c.use_internal_service_thread = c.auto_start_service_thread = false;
  c.enable_default_stream_set = false; c.sensors.clear();
  c.advert_timeout = std::chrono::milliseconds(5);
  return c;
}
template<class F> void checkReadError(F action) {
  bool caught = false;
  try { action(); } catch (const std::system_error& e) {
    caught = true;
    CHECK_EQ(e.code().value(), EIO);
    CHECK_TRUE(std::string(e.what()).find("injected read failure") != std::string::npos);
  }
  CHECK_TRUE(caught);
}
class FailingHal final : public HalInterface {
 public:
  MockHal mock;
  bool fail_open{false}, fail_write{false}, fail_poll{false}, nonstandard{false};
  void open() override {
    if (fail_open) throw std::runtime_error("original open diagnostic");
    mock.open();
  }
  void close() noexcept override { mock.close(); }
  bool isOpen() const noexcept override { return mock.isOpen(); }
  int read(std::uint8_t* b, unsigned n, std::uint32_t& t) override { return mock.read(b,n,t); }
  int write(const std::uint8_t* b, unsigned n) override {
    if (nonstandard) { nonstandard = false; throw 123; }
    if (fail_write) { fail_write = false; throw std::runtime_error("original SPI write diagnostic"); }
    return mock.write(b,n);
  }
  std::uint32_t getTimeUs() const noexcept override { return mock.getTimeUs(); }
  void reset() override { mock.reset(); }
  PollResult poll(std::chrono::milliseconds t, unsigned n) override {
    if (fail_poll) { fail_poll = false; throw std::runtime_error("original GPIO poll diagnostic"); }
    return mock.poll(t,n);
  }
  bool dataReady() const noexcept override { return mock.dataReady(); }
  const char* name() const noexcept override { return "failing"; }
  Statistics statistics() const override { return mock.statistics(); }
};
}
TEST_CASE("transport-errors", "startup preserves read errno and cleans up a successful CEVA open") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  observer->setNextReadThrows(true);
  Bno085 dev(std::move(h), config());
  checkReadError([&] { dev.open(); });
  CHECK_FALSE(dev.isOpen());
  CHECK_FALSE(Sh2Session::instance().hasOpenDevice());
  CHECK_NO_THROW(dev.open());
  CHECK_NO_THROW(dev.getProductIds());
}
TEST_CASE("transport-errors", "manual service preserves read errno and consumes the failure") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), config()); dev.open();
  observer->setNextReadThrows(true);
  checkReadError([&] { dev.service(std::chrono::milliseconds(0)); });
  CHECK_NO_THROW(dev.service(std::chrono::milliseconds(0)));
  CHECK_NO_THROW(dev.getProductIds());
}
TEST_CASE("transport-errors", "command surfaces an earlier read exception even after a later response") {
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), config()); dev.open();
  observer->setNextReadThrows(true);
  checkReadError([&] { dev.getProductIds(); });
  CHECK_NO_THROW(dev.getProductIds());
}
TEST_CASE("transport-errors", "write and poll failures retain their original messages") {
  auto h = std::make_unique<FailingHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), config()); dev.open();
  observer->fail_write = true;
  bool caught = false;
  try { dev.getProductIds(); } catch (const std::runtime_error& e) {
    caught = std::string(e.what()) == "original SPI write diagnostic";
  }
  CHECK_TRUE(caught);
  CHECK_NO_THROW(dev.getProductIds());
  observer->fail_poll = true; caught = false;
  try { dev.service(std::chrono::milliseconds(0)); } catch (const std::runtime_error& e) {
    caught = std::string(e.what()) == "original GPIO poll diagnostic";
  }
  CHECK_TRUE(caught);
}
TEST_CASE("transport-errors", "nonstandard exceptions are contained in C and rethrown in C++") {
  auto h = std::make_unique<FailingHal>(); auto* observer = h.get();
  Bno085 dev(std::move(h), config()); dev.open(); observer->nonstandard = true;
  bool caught = false;
  try { dev.getProductIds(); } catch (int value) { caught = value == 123; }
  CHECK_TRUE(caught);
  CHECK_NO_THROW(dev.getProductIds());
}
