/* SH-2 Reference Manual v1.2, section 4.3.4/Figure 7 wire-format regression. */
#include "unit_test.hpp"
#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>
using namespace bno08x;
TEST_CASE("safety", "mounting orientation uses signed Q30 X Y Z W words") {
  Bno085::Config c;
  c.hardware_reset_on_open = false; c.read_product_ids_on_open = false;
  c.use_internal_service_thread = false; c.enable_default_stream_set = false; c.sensors.clear();
  auto h = std::make_unique<MockHal>(); auto* observer = h.get();
  Bno085 d(std::move(h), c); d.open(); observer->setHubEmulation(false);
  observer->pushPayload({0xf5,4,0,0}, 2);
  observer->pushPayload({0xf5,4,2,0}, 2);
  observer->pushPayload({0xf5,3,4,0}, 2);
  std::vector<std::uint8_t> initialized(16,0); initialized[0]=0xf1; initialized[2]=4;
  observer->pushPayload(initialized,2);
  CHECK_NO_THROW(d.setSensorOrientation(Quaternion{0.5,-0.5,0.5,-0.5}));
  std::vector<std::vector<std::uint8_t>> data;
  for (const auto& transfer : observer->writtenTransfers())
    if (transfer.size() >= 16 && transfer[4] == 0xf6) data.push_back(transfer);
  REQUIRE(data.size() == 2);
  const std::vector<std::uint8_t> xy{0,0,0,0xe0, 0,0,0,0x20};
  const std::vector<std::uint8_t> zw{0,0,0,0xe0, 0,0,0,0x20};
  CHECK_EQ(std::vector<std::uint8_t>(data[0].begin()+8, data[0].end()), xy);
  CHECK_EQ(std::vector<std::uint8_t>(data[1].begin()+8, data[1].end()), zw);
  // Read the same four words through the real patched CEVA FRS decoder.
  std::vector<std::uint8_t> r(16,0); r[0]=0xf3; r[1]=0x20;
  std::copy(xy.begin(),xy.end(),r.begin()+4); observer->pushPayload(r,2);
  r[1]=0x23; r[2]=2; std::copy(zw.begin(),zw.end(),r.begin()+4); observer->pushPayload(r,2);
  const auto q = d.sensorOrientation();
  REQUIRE(q.has_value());
  CHECK_NEAR(q->w,0.5,1e-8); CHECK_NEAR(q->x,-0.5,1e-8);
  CHECK_NEAR(q->y,0.5,1e-8); CHECK_NEAR(q->z,-0.5,1e-8);
}
