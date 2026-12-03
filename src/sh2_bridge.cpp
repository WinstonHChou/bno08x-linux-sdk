/*
 * src/sh2_bridge.cpp - HAL router implementation and the process-wide CEVA
 * session tracker.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "sh2_bridge.hpp"

#include <bno08x/bno085.hpp>

#include <algorithm>
#include <cstdio>
#include <mutex>
#include <utility>

namespace bno08x {
namespace detail {

namespace {

/* The CEVA library never sees an exception: a throwing HAL is converted into a
 * negative status code, and the originating Bno085 re-throws it in a controlled
 * context.  This keeps C++ unwinding out of code compiled as C. */
constexpr int kHalException = SH2_ERR_IO;

void logOrphan(const sh2_Hal_t* self) {
  static std::atomic<unsigned> warnings{0};
  const unsigned n = warnings.fetch_add(1, std::memory_order_relaxed);
  if (n < 8u) {
    std::fprintf(stderr,
                 "bno08x: CEVA sh2 callback for unregistered sh2_Hal_t %p "
                 "(device closed while a transfer was in flight?)\n",
                 static_cast<const void*>(self));
  }
}

/* ---- static trampolines --------------------------------------------------- */

int trampolineOpen(sh2_Hal_t* self) {
  if (auto* bridge = Sh2InstanceRouter::instance().lookup(self)) {
    return bridge->callOpen();
  }
  logOrphan(self);
  return SH2_ERR;
}

void trampolineClose(sh2_Hal_t* self) {
  if (auto* bridge = Sh2InstanceRouter::instance().lookup(self)) {
    bridge->callClose();
    return;
  }
  logOrphan(self);
}

int trampolineRead(sh2_Hal_t* self, uint8_t* buffer, unsigned len, uint32_t* t_us) {
  if (auto* bridge = Sh2InstanceRouter::instance().lookup(self)) {
    return bridge->callRead(buffer, len, t_us);
  }
  logOrphan(self);
  return 0;  // no data; the caller's poll loop simply spins down
}

int trampolineWrite(sh2_Hal_t* self, uint8_t* buffer, unsigned len) {
  if (auto* bridge = Sh2InstanceRouter::instance().lookup(self)) {
    return bridge->callWrite(buffer, len);
  }
  logOrphan(self);
  return SH2_ERR;
}

uint32_t trampolineGetTimeUs(sh2_Hal_t* self) {
  if (auto* bridge = Sh2InstanceRouter::instance().lookup(self)) {
    return bridge->callGetTimeUs();
  }
  // The CEVA timeout loops only use this for elapsed-time arithmetic, so
  // returning a frozen clock is safer than aborting a command mid-flight.
  return 0u;
}

}  // namespace

/* ========================================================================== */
/*  HalBridge                                                                 */
/* ========================================================================== */

HalBridge::HalBridge(HalInterface& transport, std::string label) noexcept
    : hal_{}, transport_(&transport), label_(std::move(label)) {
  primeCallbacks();
}

HalBridge::~HalBridge() noexcept {
  opened_.store(false, std::memory_order_relaxed);
}

void HalBridge::primeCallbacks() noexcept {
  hal_.open = &trampolineOpen;
  hal_.close = &trampolineClose;
  hal_.read = &trampolineRead;
  hal_.write = &trampolineWrite;
  hal_.getTimeUs = &trampolineGetTimeUs;
}

int HalBridge::callOpen() {
  if (opened_.load(std::memory_order_relaxed)) {
    return SH2_OK;  // CEVA may call open() more than once per session
  }
  try {
    transport_->open();
    opened_.store(true, std::memory_order_release);
    return SH2_OK;
  } catch (...) {
    captureException();
    opened_.store(false, std::memory_order_release);
    return SH2_ERR_IO;
  }
}

void HalBridge::callClose() noexcept {
  opened_.store(false, std::memory_order_release);
  try {
    transport_->close();
  } catch (...) {
    // close() is noexcept by contract for HAL implementations; never propagate.
  }
}

int HalBridge::callRead(std::uint8_t* buffer, unsigned len, std::uint32_t* timestamp_us) {
  if (!opened_.load(std::memory_order_relaxed)) {
    return 0;
  }
  try {
    std::uint32_t ts = 0;
    const int n = transport_->read(buffer, len, ts);
    if (timestamp_us != nullptr) {
      *timestamp_us = ts;
    }
    return n;
  } catch (...) {
    captureException();
    return kHalException;
  }
}

int HalBridge::callWrite(const std::uint8_t* buffer, unsigned len) {
  if (!opened_.load(std::memory_order_relaxed)) {
    return SH2_ERR;
  }
  try {
    return transport_->write(buffer, len);
  } catch (...) {
    captureException();
    return kHalException;
  }
}

void HalBridge::captureException() noexcept {
  std::lock_guard<std::mutex> lock(error_mutex_);
  if (!pending_error_) pending_error_ = std::current_exception();
}

void HalBridge::rethrowPendingError() {
  std::exception_ptr error;
  {
    std::lock_guard<std::mutex> lock(error_mutex_);
    error.swap(pending_error_);
  }
  if (error) std::rethrow_exception(error);
}

std::uint32_t HalBridge::callGetTimeUs() const noexcept {
  try {
    return transport_->getTimeUs();
  } catch (...) {
    return 0u;
  }
}

/* ========================================================================== */
/*  Sh2InstanceRouter                                                         */
/* ========================================================================== */

Sh2InstanceRouter& Sh2InstanceRouter::instance() noexcept {
  // Function-local static: thread-safe init, no destruction-order fiasco
  // because nothing else owns the singleton.
  static Sh2InstanceRouter router;
  return router;
}

void Sh2InstanceRouter::attach(sh2_Hal_t* self, HalBridge& bridge) noexcept {
  if (self == nullptr) {
    return;
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  bridges_[self] = &bridge;
}

void Sh2InstanceRouter::detach(const sh2_Hal_t* self) noexcept {
  if (self == nullptr) {
    return;
  }
  std::unique_lock<std::shared_mutex> lock(mutex_);
  bridges_.erase(self);
}

HalBridge* Sh2InstanceRouter::lookup(const sh2_Hal_t* self) noexcept {
  if (self == nullptr) {
    return nullptr;
  }
  std::shared_lock<std::shared_mutex> lock(mutex_);
  const auto it = bridges_.find(self);
  return (it == bridges_.end()) ? nullptr : it->second;
}

std::size_t Sh2InstanceRouter::registeredCount() const noexcept {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  return bridges_.size();
}

std::vector<std::string> Sh2InstanceRouter::labels() const {
  std::shared_lock<std::shared_mutex> lock(mutex_);
  std::vector<std::string> out;
  out.reserve(bridges_.size());
  for (const auto& kv : bridges_) {
    out.push_back(kv.second->label());
  }
  return out;
}

void Sh2InstanceRouter::reportOrphanCallback(const sh2_Hal_t* self) noexcept {
  logOrphan(self);
}

}  // namespace detail

/* ========================================================================== */
/*  Sh2Session (public API, see bno08x/bno085.hpp)                            */
/* ========================================================================== */

struct Sh2Session::Impl {
  /// A device identified by its display name plus the address of its Bno085
  /// instance.  The address is the identity; the name is only for diagnostics.
  struct Entry {
    std::string name;
    const void* owner{nullptr};
  };

  /// True when an entry list already carries this owner token.
  static bool holds(const std::vector<Entry>& entries, const void* owner) {
    for (const auto& e : entries) {
      if (e.owner == owner) {
        return true;
      }
    }
    return false;
  }

  mutable std::recursive_mutex mutex;
  std::vector<Entry> registered;
  std::vector<Entry> opened;
  std::string active_name;
};

Sh2Session& Sh2Session::instance() noexcept {
  // Function-local static inside a member function: thread-safe first use, and
  // the only legal place to construct a type with a private constructor.
  static Sh2Session session;
  return session;
}

Sh2Session::Sh2Session() : impl_(std::make_unique<Impl>()) {}

Sh2Session::~Sh2Session() = default;

std::size_t Sh2Session::registeredDeviceCount() const {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  return impl_->registered.size();
}

std::size_t Sh2Session::openDeviceCount() const {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  return impl_->opened.size();
}

bool Sh2Session::hasOpenDevice() const noexcept {
  return openDeviceCount() > 0u;
}

std::string Sh2Session::activeDeviceName() const {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  return impl_->active_name;
}

bool Sh2Session::acquire(const std::string& name, const void* owner) {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  if (!impl_->opened.empty() && !Impl::holds(impl_->opened, owner)) {
    // The CEVA protocol engine is a process-wide singleton (sh2_t _sh2 in
    // sh2.c plus #define SHTP_INSTANCES (1) in shtp.c), so exactly one device
    // may stream per process.  The caller decides whether to fail fast or wait.
    return false;
  }
  if (!Impl::holds(impl_->opened, owner)) {
    impl_->opened.push_back(Impl::Entry{name, owner});
  }
  impl_->active_name = name;
  if (!Impl::holds(impl_->registered, owner)) {
    impl_->registered.push_back(Impl::Entry{name, owner});
  }
  return true;
}

void Sh2Session::registerDevice(const std::string& name, const void* owner) {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  if (!Impl::holds(impl_->registered, owner)) {
    impl_->registered.push_back(Impl::Entry{name, owner});
  }
}

void Sh2Session::unregisterDevice(const void* owner) noexcept {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  auto& reg = impl_->registered;
  reg.erase(std::remove_if(reg.begin(), reg.end(),
                           [&](const Impl::Entry& e) { return e.owner == owner; }),
            reg.end());
}

bool Sh2Session::canAcquireSession(const void* owner) const {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  return impl_->opened.empty() || Impl::holds(impl_->opened, owner);
}

void Sh2Session::release(const std::string& name, const void* owner) noexcept {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  auto& opened = impl_->opened;
  opened.erase(std::remove_if(opened.begin(), opened.end(),
                              [&](const Impl::Entry& e) { return e.owner == owner; }),
               opened.end());
  if (impl_->active_name == name) {
    impl_->active_name = opened.empty() ? std::string{} : opened.back().name;
  }
}

void Sh2Session::shutdownAll() noexcept {
  std::lock_guard<std::recursive_mutex> lock(impl_->mutex);
  impl_->opened.clear();
  impl_->registered.clear();
  impl_->active_name.clear();
}

}  // namespace bno08x
