#include <bno08x/bno085.hpp>
#include <bno08x/mock_hal.hpp>
#include <cmath>
#include <memory>
int main() {
  bno08x::Bno085::Config config;
  config.use_internal_service_thread = false;
  config.hardware_reset_on_open = false;
  bno08x::Bno085 device(std::make_unique<bno08x::MockHal>(), config);
  device.open();
  if (device.getProductIds().num_entries == 0) return 1;
  device.close();
  const auto e = bno08x::toEulerDegrees(bno08x::Quaternion{1,0,0,0});
  return std::abs(e.yaw) < 1e-9 ? 0 : 2;
}
