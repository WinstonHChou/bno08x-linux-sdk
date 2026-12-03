/*
 * src/sh2_bridge.hpp - Router that binds CEVA's global @c sh2_Hal_t callback
 * structure to the per-device object that actually owns the hardware.
 *
 * Why this file exists
 * --------------------
 * The CEVA driver reaches the outside world through one struct of C function
 * pointers (sh2_Hal_t).  A naive implementation stores "the" HAL in a
 * file-scope global, which makes two devices on two /dev/spidevX.Y buses
 * trample each other's interrupt context and makes single-instance bugs
 * effectively undebuggable.
 *
 * This bridge avoids that completely:
 *
 *   1. Every Bno085 instance owns its own sh2_Hal_t and its own HalBridge, so
 *      the callbacks are already per-device before any global state is touched.
 *
 *   2. A process-wide Sh2InstanceRouter registers every live bridge.  The
 *      trampolines resolve `sh2_Hal_t *self` through that map, so:
 *        - the callback can never dereference a stale or foreign pointer,
 *        - a callback arriving after close() is rejected with a diagnostic
 *          instead of corrupting memory, and
 *        - unit tests can attach a bridge for a fake device and observe the
 *          exact callbacks CEVA makes.
 *      The map lookup is guarded by a shared_mutex: callbacks take a shared
 *      (fully concurrent) lock, and open()/close() serialise against them.  It
 *      sits on the path of one ioctl per SHTP transfer, i.e. ~10-100 us, so it
 *      is not a bottleneck at any supported report rate.
 *
 *   3. Sh2Session tracks which device currently owns the single CEVA library
 *      session, giving the SDK a checked, reportable answer to "may I open a
 *      second device?".
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_SRC_SH2_BRIDGE_HPP
#define BNO08X_SRC_SH2_BRIDGE_HPP

#include "sh2_headers.hpp"

#include <bno08x/hal_interface.hpp>
#include <bno08x/types.hpp>

#include <atomic>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace bno08x {
namespace detail {

/**
 * @brief Owns the CEVA sh2_Hal_t for one device and routes its callbacks to the
 *        transport supplied by the application.
 *
 * Lifetime: created by Bno085Impl at construction, attached to the router in
 * open() and detached in close().  Only the CEVA layer is supposed to call the
 * public callXxx() entry points, via the static trampolines.
 */
class HalBridge {
 public:
  HalBridge(HalInterface& transport, std::string label) noexcept;
  ~HalBridge() noexcept;

  HalBridge(const HalBridge&) = delete;
  HalBridge& operator=(const HalBridge&) = delete;

  /// The struct to hand to sh2_open().  The address is stable for the lifetime
  /// of the bridge and is used as the router key.
  sh2_Hal_t* hal() noexcept { return &hal_; }
  const sh2_Hal_t* hal() const noexcept { return &hal_; }

  /// The transport this bridge drives.
  HalInterface& transport() noexcept { return *transport_; }
  const std::string& label() const noexcept { return label_; }

  /// (Re)install the function pointers.  Idempotent; called from open().
  void primeCallbacks() noexcept;

  /// True while the transport believes it is open.
  bool isOpen() const noexcept { return opened_.load(std::memory_order_relaxed); }

  // ---- callback entry points, invoked by the static trampolines -----------
  int callOpen();
  void callClose() noexcept;
  int callRead(std::uint8_t* buffer, unsigned len, std::uint32_t* timestamp_us);
  int callWrite(const std::uint8_t* buffer, unsigned len);
  std::uint32_t callGetTimeUs() const noexcept;

  /// Rethrow the first callback failure only after returning from CEVA's C
  /// frames. Consumes the error so a later successful operation is not poisoned.
  void rethrowPendingError();

 private:
  void captureException() noexcept;
  std::mutex error_mutex_;
  std::exception_ptr pending_error_;
  sh2_Hal_t hal_{};
  HalInterface* transport_;
  std::string label_;
  std::atomic<bool> opened_{false};
};

/**
 * @brief Process-wide registry of live HAL bridges (singleton by design).
 *
 * The registry is read on every CEVA callback and written only during
 * open()/close(), so a shared_mutex is the right primitive: the hot path takes
 * a shared (concurrent) lock while teardown serialises against it, which is
 * what prevents the classic "callback after close" use-after-free race.
 */
class Sh2InstanceRouter {
 public:
  /// Meyer singleton: thread-safe first-use construction, destroyed at exit.
  static Sh2InstanceRouter& instance() noexcept;

  /// Attach a live bridge.  Idempotent for the same (self, bridge) pair.
  void attach(sh2_Hal_t* self, HalBridge& bridge) noexcept;

  /// Detach; safe to call with an unknown pointer (double close / shutdown).
  void detach(const sh2_Hal_t* self) noexcept;

  /// Resolve a callback's @c self to its bridge, or nullptr when unregistered.
  HalBridge* lookup(const sh2_Hal_t* self) noexcept;

  std::size_t registeredCount() const noexcept;
  std::vector<std::string> labels() const;

  /// Emit a one-shot diagnostic when CEVA calls back for an unknown bridge.
  void reportOrphanCallback(const sh2_Hal_t* self) noexcept;

 private:
  Sh2InstanceRouter() = default;
  ~Sh2InstanceRouter() = default;
  Sh2InstanceRouter(const Sh2InstanceRouter&) = delete;
  Sh2InstanceRouter& operator=(const Sh2InstanceRouter&) = delete;

  mutable std::shared_mutex mutex_;
  std::unordered_map<const sh2_Hal_t*, HalBridge*> bridges_;
};

}  // namespace detail
}  // namespace bno08x

#endif  // BNO08X_SRC_SH2_BRIDGE_HPP
