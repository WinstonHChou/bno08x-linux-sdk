/*
 * src/bno085.cpp - Core CEVA SH-2 wrapper: session ownership, IRQ-batched
 * service loop, thread-safe report cache, tare / calibration / FRS helpers.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include <bno08x/bno085.hpp>

#include "shtp_framing.hpp"
#include "sh2_bridge.hpp"
#include "sh2_headers.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <shared_mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

namespace {
std::recursive_mutex ceva_mutex;
std::atomic<bool> ceva_cancelled{false};
thread_local bool dispatching_callback = false;
}
extern "C" int bno08x_sh2_cancelled(void) {
  return ceva_cancelled.load(std::memory_order_acquire) ? 1 : 0;
}

namespace bno08x {

namespace {

/* -------------------------------------------------------------------------- */
/*  Internal helpers                                                          */
/* -------------------------------------------------------------------------- */

/// Number of distinct report ids we can cache (0x00 .. 0x2e inclusive).
constexpr std::size_t kCacheSlots = static_cast<std::size_t>(kSensorIdCount) + 1u;

std::chrono::nanoseconds hostNow() noexcept {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch());
}

const char* sh2StatusText(int code) noexcept {
  switch (code) {
    case SH2_OK: return "SH2_OK";
    case SH2_ERR: return "SH2_ERR";
    case SH2_ERR_BAD_PARAM: return "SH2_ERR_BAD_PARAM";
    case SH2_ERR_OP_IN_PROGRESS: return "SH2_ERR_OP_IN_PROGRESS";
    case SH2_ERR_IO: return "SH2_ERR_IO";
    case SH2_ERR_HUB: return "SH2_ERR_HUB";
    case SH2_ERR_TIMEOUT: return "SH2_ERR_TIMEOUT";
    default: return "SH2_ERR_UNKNOWN";
  }
}

/// CEVA calls us from C code compiled without exceptions; every callback is
/// therefore wrapped so nothing can unwind across the CEVA frame.
template <typename Fn>
void guardNoThrow(Fn&& fn, const char* context) noexcept {
  try {
    fn();
  } catch (const std::exception& ex) {
    std::fprintf(stderr, "bno08x: unhandled exception in %s: %s\n", context, ex.what());
  } catch (...) {
    std::fprintf(stderr, "bno08x: unhandled unknown exception in %s\n", context);
  }
}

/// Build the report interval used when a caller leaves SensorConfig unset.
sh2_SensorConfig_t makeSh2Config(const SensorConfig& c) noexcept {
  sh2_SensorConfig_t out {};
  std::memset(&out, 0, sizeof(out));
  out.changeSensitivityEnabled = c.change_sensitivity_enabled;
  out.changeSensitivityRelative = c.change_sensitivity_relative;
  out.wakeupEnabled = c.wakeup_enabled;
  out.alwaysOnEnabled = c.always_on_enabled;
  out.sniffEnabled = c.sniff_enabled;
  out.changeSensitivity = c.change_sensitivity;
  out.reportInterval_us = static_cast<uint32_t>(c.report_interval.count());
  out.batchInterval_us = 0u;
  out.sensorSpecific = c.sensor_specific;
  return out;
}

SensorConfig fromSh2Config(const sh2_SensorConfig_t& c) noexcept {
  SensorConfig out;
  out.change_sensitivity_enabled = c.changeSensitivityEnabled;
  out.change_sensitivity_relative = c.changeSensitivityRelative;
  out.wakeup_enabled = c.wakeupEnabled;
  out.always_on_enabled = c.alwaysOnEnabled;
  out.sniff_enabled = c.sniffEnabled;
  out.change_sensitivity = c.changeSensitivity;
  out.report_interval = ReportInterval(c.reportInterval_us);
  out.sensor_specific = c.sensorSpecific;
  return out;
}

AsyncEvent convertAsyncEvent(const sh2_AsyncEvent_t& ev) noexcept {
  AsyncEvent out;
  out.raw_event_id = ev.eventId;
  switch (static_cast<int>(ev.eventId)) {
    case SH2_RESET:
      out.kind = AsyncEventKind::Reset;
      break;
    case SH2_SHTP_EVENT: {
      const std::uint8_t code = static_cast<std::uint8_t>(ev.shtpEvent);
      out.shtp_code = code;
      switch (code) {
        case SH2_SHTP_TX_DISCARD: out.kind = AsyncEventKind::ShtpTxDiscard; break;
        case SH2_SHTP_SHORT_FRAGMENT: out.kind = AsyncEventKind::ShtpShortFragment; break;
        case SH2_SHTP_TOO_LARGE_PAYLOADS: out.kind = AsyncEventKind::ShtpTooLargePayloads; break;
        case SH2_SHTP_BAD_RX_CHAN: out.kind = AsyncEventKind::ShtpBadRxChan; break;
        case SH2_SHTP_BAD_TX_CHAN: out.kind = AsyncEventKind::ShtpBadTxChan; break;
        case SH2_SHTP_BAD_FRAGMENT: out.kind = AsyncEventKind::ShtpBadFragment; break;
        case SH2_SHTP_BAD_SN: out.kind = AsyncEventKind::ShtpBadSequence; break;
        case SH2_SHTP_INTERRUPTED_PAYLOAD:
          out.kind = AsyncEventKind::ShtpInterruptedPayload;
          break;
        default: out.kind = AsyncEventKind::ShtpTxDiscard; break;
      }
      break;
    }
    case SH2_GET_FEATURE_RESP:
      out.kind = AsyncEventKind::GetFeatureResponse;
      out.sensor_id = static_cast<SensorId>(ev.sh2SensorConfigResp.sensorId);
      break;
    default:
      out.kind = AsyncEventKind::Reset;
      break;
  }
  return out;
}

/// Map one decoded SH-2 value onto our flat SensorEvent.
SensorEvent convertSensorValue(const sh2_SensorValue_t& v) noexcept {
  SensorEvent e;
  e.id = static_cast<SensorId>(v.sensorId);
  e.sequence = v.sequence;
  e.accuracy = accuracyFromStatus(v.status);
  e.device_timestamp = Microseconds(v.timestamp);
  e.host_timestamp = hostNow();
  e.scalar.sequence = e.sequence;
  e.scalar.accuracy = e.accuracy;
  e.scalar.device_timestamp = e.device_timestamp;
  e.scalar.host_timestamp = e.host_timestamp;

  const auto loadQuaternion = [](float real, float i, float j, float k) {
    return Quaternion::fromIJKR(real, i, j, k).normalized();
  };
  const auto loadVector = [](float x, float y, float z) {
    return Vector3{static_cast<double>(x), static_cast<double>(y), static_cast<double>(z)};
  };

  switch (e.id) {
    /* ---- quaternion families -------------------------------------------- */
    case SensorId::RotationVector:
      e.quaternion = loadQuaternion(v.un.rotationVector.real, v.un.rotationVector.i,
                                    v.un.rotationVector.j, v.un.rotationVector.k);
      e.accuracy_estimate_rad = static_cast<double>(v.un.rotationVector.accuracy);
      break;
    case SensorId::GeomagneticRotationVector:
      e.quaternion = loadQuaternion(v.un.geoMagRotationVector.real,
                                    v.un.geoMagRotationVector.i, v.un.geoMagRotationVector.j,
                                    v.un.geoMagRotationVector.k);
      e.accuracy_estimate_rad = static_cast<double>(v.un.geoMagRotationVector.accuracy);
      break;
    case SensorId::ArVrStabilizedRotationVector:
      e.quaternion = loadQuaternion(v.un.arvrStabilizedRV.real, v.un.arvrStabilizedRV.i,
                                    v.un.arvrStabilizedRV.j, v.un.arvrStabilizedRV.k);
      e.accuracy_estimate_rad = static_cast<double>(v.un.arvrStabilizedRV.accuracy);
      break;
    case SensorId::GameRotationVector:
      e.quaternion = loadQuaternion(v.un.gameRotationVector.real, v.un.gameRotationVector.i,
                                    v.un.gameRotationVector.j, v.un.gameRotationVector.k);
      break;
    case SensorId::ArVrStabilizedGeomagneticVector:
      e.quaternion = loadQuaternion(v.un.arvrStabilizedGRV.real, v.un.arvrStabilizedGRV.i,
                                    v.un.arvrStabilizedGRV.j, v.un.arvrStabilizedGRV.k);
      break;
    case SensorId::GyroIntegratedRotationVector: {
      e.quaternion = loadQuaternion(v.un.gyroIntegratedRV.real, v.un.gyroIntegratedRV.i,
                                    v.un.gyroIntegratedRV.j, v.un.gyroIntegratedRV.k);
      e.gyro_integrated.quaternion = e.quaternion;
      e.gyro_integrated.angular_velocity =
          loadVector(v.un.gyroIntegratedRV.angVelX, v.un.gyroIntegratedRV.angVelY,
                     v.un.gyroIntegratedRV.angVelZ);
      e.gyro_integrated.sequence = e.sequence;
      e.gyro_integrated.accuracy = e.accuracy;
      e.gyro_integrated.device_timestamp = e.device_timestamp;
      e.gyro_integrated.host_timestamp = e.host_timestamp;
      break;
    }

    /* ---- calibrated triads ---------------------------------------------- */
    case SensorId::AccelerometerCalibrated:
      e.vector = loadVector(v.un.accelerometer.x, v.un.accelerometer.y, v.un.accelerometer.z);
      break;
    case SensorId::LinearAcceleration:
      e.vector =
          loadVector(v.un.linearAcceleration.x, v.un.linearAcceleration.y, v.un.linearAcceleration.z);
      break;
    case SensorId::Gravity:
      e.vector = loadVector(v.un.gravity.x, v.un.gravity.y, v.un.gravity.z);
      break;
    case SensorId::GyroscopeCalibrated:
      e.vector = loadVector(v.un.gyroscope.x, v.un.gyroscope.y, v.un.gyroscope.z);
      break;
    case SensorId::GyroscopeUncalibrated:
      e.vector = loadVector(v.un.gyroscopeUncal.x, v.un.gyroscopeUncal.y, v.un.gyroscopeUncal.z);
      e.bias = loadVector(v.un.gyroscopeUncal.biasX, v.un.gyroscopeUncal.biasY,
                          v.un.gyroscopeUncal.biasZ);
      e.has_bias = true;
      break;
    case SensorId::MagneticFieldCalibrated:
      e.vector =
          loadVector(v.un.magneticField.x, v.un.magneticField.y, v.un.magneticField.z);
      break;
    case SensorId::MagneticFieldUncalibrated:
      e.vector = loadVector(v.un.magneticFieldUncal.x, v.un.magneticFieldUncal.y,
                            v.un.magneticFieldUncal.z);
      e.bias = loadVector(v.un.magneticFieldUncal.biasX, v.un.magneticFieldUncal.biasY,
                          v.un.magneticFieldUncal.biasZ);
      e.has_bias = true;
      break;

    /* ---- raw triads ------------------------------------------------------ */
    case SensorId::AccelerometerRaw:
      e.raw.x = v.un.rawAccelerometer.x;
      e.raw.y = v.un.rawAccelerometer.y;
      e.raw.z = v.un.rawAccelerometer.z;
      e.raw.device_tick = v.un.rawAccelerometer.timestamp;
      e.raw.has_temperature = false;
      e.raw.sequence = e.sequence;
      e.raw.accuracy = e.accuracy;
      e.raw.device_timestamp = e.device_timestamp;
      e.raw.host_timestamp = e.host_timestamp;
      break;
    case SensorId::GyroscopeRaw:
      e.raw.x = v.un.rawGyroscope.x;
      e.raw.y = v.un.rawGyroscope.y;
      e.raw.z = v.un.rawGyroscope.z;
      e.raw.temperature = v.un.rawGyroscope.temperature;
      e.raw.device_tick = v.un.rawGyroscope.timestamp;
      e.raw.has_temperature = true;
      e.raw.sequence = e.sequence;
      e.raw.accuracy = e.accuracy;
      e.raw.device_timestamp = e.device_timestamp;
      e.raw.host_timestamp = e.host_timestamp;
      break;
    case SensorId::MagnetometerRaw:
      e.raw.x = v.un.rawMagnetometer.x;
      e.raw.y = v.un.rawMagnetometer.y;
      e.raw.z = v.un.rawMagnetometer.z;
      e.raw.device_tick = v.un.rawMagnetometer.timestamp;
      e.raw.has_temperature = false;
      e.raw.sequence = e.sequence;
      e.raw.accuracy = e.accuracy;
      e.raw.device_timestamp = e.device_timestamp;
      e.raw.host_timestamp = e.host_timestamp;
      break;

    /* ---- event classifiers ---------------------------------------------- */
    case SensorId::StepCounter:
      e.step.latency_us = v.un.stepCounter.latency;
      e.step.steps = v.un.stepCounter.steps;
      e.step.sequence = e.sequence;
      e.step.accuracy = e.accuracy;
      e.step.device_timestamp = e.device_timestamp;
      e.step.host_timestamp = e.host_timestamp;
      break;
    case SensorId::TapDetector:
      e.tap.flags = TapFlags(v.un.tapDetector.flags);
      e.tap.sequence = e.sequence;
      e.tap.accuracy = e.accuracy;
      e.tap.device_timestamp = e.device_timestamp;
      e.tap.host_timestamp = e.host_timestamp;
      break;
    case SensorId::StabilityClassifier:
      e.stability.classification =
          static_cast<StabilityClass>(v.un.stabilityClassifier.classification);
      e.stability.sequence = e.sequence;
      e.stability.accuracy = e.accuracy;
      e.stability.device_timestamp = e.device_timestamp;
      e.stability.host_timestamp = e.host_timestamp;
      break;
    case SensorId::PersonalActivityClassifier:
      e.activity.page = v.un.personalActivityClassifier.page;
      e.activity.last_page = v.un.personalActivityClassifier.lastPage;
      e.activity.most_likely_state =
          static_cast<ActivityState>(v.un.personalActivityClassifier.mostLikelyState);
      for (std::size_t i = 0; i < e.activity.confidence.size(); ++i) {
        e.activity.confidence[i] = v.un.personalActivityClassifier.confidence[i];
      }
      e.activity.sequence = e.sequence;
      e.activity.accuracy = e.accuracy;
      e.activity.device_timestamp = e.device_timestamp;
      e.activity.host_timestamp = e.host_timestamp;
      break;

    /* ---- auxiliary scalars ------------------------------------------------ */
    case SensorId::Pressure:
      e.scalar.value = v.un.pressure.value;
      break;
    case SensorId::AmbientLight:
      e.scalar.value = v.un.ambientLight.value;
      break;
    case SensorId::Humidity:
      e.scalar.value = v.un.humidity.value;
      break;
    case SensorId::Proximity:
      e.scalar.value = v.un.proximity.value;
      break;
    case SensorId::Temperature:
      e.scalar.value = v.un.temperature.value;
      break;
    case SensorId::HeartRateMonitor:
      e.scalar.value = static_cast<double>(v.un.heartRateMonitor.heartRate);
      break;
    default:
      break;
  }

  if (e.quaternion.norm() > 0.0 && !e.quaternion.isSane()) {
    e.quaternion = Quaternion::Identity();
  }
  return e;
}

}  // namespace

/* ========================================================================== */
/*  Bno085Impl                                                                */
/* ========================================================================== */

class Bno085Impl : public std::enable_shared_from_this<Bno085Impl> {
 public:
  using Config = Bno085::Config;
  using SensorEventCallback = Bno085::SensorEventCallback;
  using ResetCallback = Bno085::ResetCallback;

  Bno085Impl(Config cfg, std::unique_ptr<HalInterface> transport)
      : config(std::move(cfg)), hal(std::move(transport)) {}

  ~Bno085Impl() noexcept {
    shutdown();
    // Only possible on the last worker-owned reference after serviceLoop exits.
    if (service_thread && service_thread->joinable()) service_thread->detach();
  }

  /// Idempotent teardown used by both close() and the destructor.
  void shutdown() noexcept {
    if (owns_session.load(std::memory_order_acquire)) ceva_cancelled.store(true);
    if (dispatching_callback) {
      deferred_close.store(true);
      opened.store(false);
      stop_service.store(true);
      return;
    }
    std::lock_guard<std::recursive_mutex> control(control_mutex);
    stopServiceThread();
    closeDevice();
    releaseSession();
    forgetSession();
    if (bridge != nullptr) {
      detail::Sh2InstanceRouter::instance().detach(bridge->hal());
    }
  }

  /// Release the CEVA session and the transport; declared here, defined below
  /// the class so the service-thread bookkeeping stays readable.
  void closeDevice() noexcept;

  /* ---- report cache ------------------------------------------------------ */

  void storeEvent(const SensorEvent& e) {
    if (!config.cache_reports) {
      return;
    }
    const std::size_t slot = std::min<std::size_t>(toRaw(e.id), kCacheSlots - 1u);
    std::unique_lock<std::shared_mutex> lock(data_mutex);
    cache[slot] = e;
  }

  std::optional<SensorEvent> loadEvent(SensorId id) const noexcept {
    const std::size_t slot = std::min<std::size_t>(toRaw(id), kCacheSlots - 1u);
    // The writer is the service thread and holds the lock only for the cost of
    // one event copy, so a plain shared lock is both simplest and free of the
    // try_lock fallback logic a reader would otherwise need.
    std::shared_lock<std::shared_mutex> lock(data_mutex);
    return cache[slot];
  }

  /// Called from the CEVA sensor callback (service thread context).
  void handleSensorEvent(sh2_SensorEvent_t* event) noexcept {
    guardNoThrow(
        [&]() {
          sh2_SensorValue_t value {};
          std::memset(&value, 0, sizeof(value));
          const int rc = sh2_decodeSensorEvent(&value, event);
          if (rc != SH2_OK) {
            ++stats_bad_reports;
            return;
          }
          const SensorEvent e = convertSensorValue(value);
          ++stats_events;
          storeEvent(e);

          SensorEventCallback cb;
          {
            std::lock_guard<std::mutex> lock(callback_mutex);
            cb = on_sensor_event;
          }
          if (cb) {
            std::lock_guard<std::mutex> lock(callback_mutex);
            pending_callbacks.emplace_back([cb, e] { cb(e); });
          }
        },
        "sensor callback");
  }

  /// Called from the CEVA async-event callback (service thread context).
  void handleAsyncEvent(sh2_AsyncEvent_t* event) noexcept {
    guardNoThrow(
        [&]() {
          const AsyncEvent e = convertAsyncEvent(*event);
          if (e.kind == AsyncEventKind::Reset) {
            {
              std::unique_lock<std::shared_mutex> lock(data_mutex);
              for (auto& item : cache) item.reset();
              cached_ids.reset();
            }
            {
              std::lock_guard<std::mutex> lock(enabled_mutex);
              enabled.clear(); intervals.clear(); feature_cache.clear();
            }
            reset_complete.store(true, std::memory_order_release);
            ++stats_resets;
          }
          if (e.kind == AsyncEventKind::GetFeatureResponse) {
            // Cache the hub-side answer so reportInterval() stays non-blocking.
            std::lock_guard<std::mutex> lock(enabled_mutex);
            feature_cache[e.sensor_id] = e;
          }

          ResetCallback cb;
          {
            std::lock_guard<std::mutex> lock(callback_mutex);
            cb = on_reset;
          }
          if (cb) {
            std::lock_guard<std::mutex> lock(callback_mutex);
            pending_callbacks.emplace_back([cb, e] { cb(e); });
          }
        },
        "event callback");
  }

  /// One service cycle: batch IRQs, then drain up to max_messages transfers.
  unsigned serviceOnce(std::chrono::milliseconds timeout) {
    const PollResult pr = hal->poll(timeout, config.max_messages_per_service);

    if (!opened.load(std::memory_order_acquire)) return 0;
    std::lock_guard<SessionMutex> api_lock(sh2_mutex);
    unsigned drained = 0;
    while (drained < config.max_messages_per_service) {
      const std::uint64_t before = transfersServed();
      sh2_service();
      bridge->rethrowPendingError();
      ++stats_service_cycles;
      if (transfersServed() == before) {
        break;  // nothing more pending
      }
      ++drained;
    }
    return drained + pr.events;
  }

  std::uint64_t transfersServed() const noexcept {
    return hal->statistics().shtp_transfers_read;
  }

  // User code runs only after leaving CEVA frames and the process-wide lock.
  // Keep Impl alive even if a callback destroys the public Bno085 object.
  void dispatchCallbacks() {
    if (dispatching_callback) return;
    auto keep_alive = shared_from_this();
    std::vector<std::function<void()>> pending;
    {
      std::lock_guard<std::mutex> lock(callback_mutex);
      pending.swap(pending_callbacks);
    }
    struct DispatchScope {
      DispatchScope() { dispatching_callback = true; }
      ~DispatchScope() { dispatching_callback = false; }
    } scope;
    for (auto& cb : pending) {
      if (!opened.load(std::memory_order_acquire)) break;
      guardNoThrow(cb, "user callback");
    }
  }

  /* ---- service thread ---------------------------------------------------- */

  void stopServiceThread() noexcept {
    stop_service.store(true, std::memory_order_release);
    thread_cv.notify_all();
    if (service_thread == nullptr) {
      return;
    }
    // The worker owns shared Impl state. Self-close only requests stop; the
    // thread handle is joined externally or detached by Impl's final destructor
    // after the worker has returned (never while raw state is still in use).
    if (service_thread->get_id() == std::this_thread::get_id()) return;
    if (service_thread->joinable()) {
      service_thread->join();
    }
    service_thread.reset();
  }

  void startServiceThread() {
    if (service_thread && !service_running_.load() && service_thread->joinable() &&
        service_thread->get_id() != std::this_thread::get_id()) {
      service_thread->join();
      service_thread.reset();
    }
    if (service_thread != nullptr || !config.use_internal_service_thread) {
      return;
    }
    stop_service.store(false, std::memory_order_release);
    service_running_.store(true, std::memory_order_release);
    auto self = shared_from_this();
    service_thread = std::make_unique<std::thread>([self]() {
      self->serviceLoop();
    });
  }

  void serviceLoop() noexcept {
    while (!stop_service.load(std::memory_order_acquire)) {
      if (!opened.load(std::memory_order_acquire)) {
        std::unique_lock<std::mutex> lock(thread_mutex);
        thread_cv.wait_for(lock, std::chrono::milliseconds(2),
                           [this] { return stop_service.load(std::memory_order_acquire) ||
                                        opened.load(std::memory_order_acquire); });
        continue;
      }
      guardNoThrow(
          [&]() {
            const unsigned drained = serviceOnce(config.service_timeout);
            dispatchCallbacks();
            if (drained == 0u) {
              // Nothing happened: yield briefly so a stalled bus never burns a
              // core, but keep latency well below one report period.
              std::unique_lock<std::mutex> lock(thread_mutex);
              thread_cv.wait_for(lock, std::chrono::milliseconds(1),
                                 [this] { return stop_service.load(std::memory_order_acquire); });
            }
          },
          "service thread");
    }
    if (deferred_close.exchange(false)) {
      closeDevice();
      releaseSession();
    }
    service_running_.store(false, std::memory_order_release);
    thread_cv.notify_all();
  }

  /* ---- CEVA session ------------------------------------------------------ */

  /// Identity token for the process-wide session: the address of this Impl,
  /// which stays unique even when two devices are configured with the same name.
  const void* sessionOwner() const noexcept { return static_cast<const void*>(this); }

  bool acquireSession() {
    auto& session = Sh2Session::instance();
    session.registerDevice(config.name, sessionOwner());
    if (session.acquire(config.name, sessionOwner())) {
      owns_session.store(true, std::memory_order_release);
      return true;
    }
    if (config.session_policy == Config::SessionPolicy::FailFast) {
      return false;
    }
    const auto deadline = std::chrono::steady_clock::now() + config.session_lease_timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      if (session.acquire(config.name, sessionOwner())) {
        owns_session.store(true, std::memory_order_release);
        return true;
      }
    }
    return false;
  }

  void releaseSession() noexcept {
    std::lock_guard<std::recursive_mutex> lock(ceva_mutex);
    Sh2Session::instance().release(config.name, sessionOwner());
    owns_session.store(false, std::memory_order_release);
  }

  void forgetSession() noexcept {
    Sh2Session::instance().unregisterDevice(sessionOwner());
  }

  /* ---- state ------------------------------------------------------------- */

  Config config;
  std::recursive_mutex control_mutex;
  std::atomic<bool> deferred_close{false};
  std::unique_ptr<HalInterface> hal;
  std::unique_ptr<detail::HalBridge> bridge;

  mutable std::shared_mutex data_mutex;
  std::array<std::optional<SensorEvent>, kCacheSlots> cache;

  std::mutex callback_mutex;
  SensorEventCallback on_sensor_event;
  ResetCallback on_reset;
  std::vector<std::function<void()>> pending_callbacks;

  class SessionMutex {
   public:
    explicit SessionMutex(Bno085Impl& self) : self_(self) {}
    void lock() {
      ceva_mutex.lock();
      if (!self_.owns_session.load(std::memory_order_acquire) || dispatching_callback) {
        ceva_mutex.unlock();
        throw std::runtime_error("CEVA operation requires the active session and must not run from a callback");
      }
    }
    void unlock() noexcept { ceva_mutex.unlock(); }
   private:
    Bno085Impl& self_;
  };
  SessionMutex sh2_mutex{*this};
  std::atomic<bool> owns_session{false};
  std::atomic<bool> opened{false};
  /// True while the CEVA library holds an SHTP session.  Tracked separately
  /// from @c opened so that a failure part-way through open() still releases
  /// the single upstream SHTP instance (shtp.c has exactly one slot).
  std::atomic<bool> sh2_session{false};
  std::atomic<bool> reset_complete{false};

  std::atomic<bool> stop_service{false};
  std::atomic<bool> service_running_{false};
  std::mutex thread_mutex;
  std::condition_variable thread_cv;
  std::unique_ptr<std::thread> service_thread;

  mutable std::mutex enabled_mutex;
  std::vector<SensorId> enabled;
  std::unordered_map<SensorId, ReportInterval> intervals;
  std::unordered_map<SensorId, AsyncEvent> feature_cache;

  std::atomic<std::uint64_t> stats_events{0};
  std::atomic<std::uint64_t> stats_resets{0};
  std::atomic<std::uint64_t> stats_bad_reports{0};
  std::atomic<std::uint64_t> stats_service_cycles{0};

  std::optional<ProductIds> cached_ids;

  /// @brief Guard every CEVA command against a silent hub.
  ///
  /// The startup proof-of-life gate is independent of the generated CEVA
  /// deadline/cancellation patches and does not substitute for a timeout.
  void requireAdvertised(const char* what) const {
    if (!owns_session.load(std::memory_order_acquire) || dispatching_callback) {
      throw std::runtime_error("Command requires the active CEVA session outside user callbacks");
    }
    if (!config.require_advert_before_commands) {
      return;
    }
    if (reset_complete.load(std::memory_order_acquire)) {
      return;
    }
    throw Sh2Error(
        std::string("Bno085[") + config.name + "]: refused to issue " + what +
        " because the hub has never advertised (no reset-complete notification "
        "on the EXEC channel). Commands are gated until startup completes. Check "
        "the selected transport's settings, wiring, protocol straps and reset sequence. "
        "SPI and UART-SHTP use different straps; disabling the startup gate does "
        "not repair a failed transport.",
        SH2_ERR_TIMEOUT);
  }
};

/* ========================================================================== */
/*  Static CEVA callbacks                                                     */
/* ========================================================================== */

namespace {

void sh2SensorCallback(void* cookie, sh2_SensorEvent_t* event) {
  auto* impl = static_cast<Bno085Impl*>(cookie);
  if (impl != nullptr && event != nullptr) {
    impl->handleSensorEvent(event);
  }
}

void sh2AsyncCallback(void* cookie, sh2_AsyncEvent_t* event) {
  auto* impl = static_cast<Bno085Impl*>(cookie);
  if (impl != nullptr && event != nullptr) {
    impl->handleAsyncEvent(event);
  }
}

}  // namespace

/* ========================================================================== */
/*  Bno085 construction / lifecycle                                           */
/* ========================================================================== */

Bno085::Bno085() : Bno085(Config()) {}

Bno085::Bno085(Config config)
    : Bno085(std::make_unique<LinuxSpiHal>(LinuxSpiHal::defaultConfig()), std::move(config)) {}

Bno085::Bno085(std::unique_ptr<HalInterface> hal) : Bno085(std::move(hal), Config()) {}

Bno085::Bno085(Config config, const LinuxSpiHalConfig& spi_config)
    : Bno085(std::make_unique<LinuxSpiHal>(spi_config), std::move(config)) {}

Bno085::Bno085(std::unique_ptr<HalInterface> hal, Config config)
    : impl_(std::make_shared<Bno085Impl>(std::move(config), std::move(hal))) {
  if (impl_->hal == nullptr) {
    throw std::invalid_argument("Bno085 requires a non-null HalInterface");
  }
  for (const auto& entry : impl_->config.sensors) {
    // A pre-listed sensor must actually stream: interval 0 belongs to
    // disableSensor(), and accepting it here would silently produce a device
    // that opens but reports nothing.
    if (entry.second.count() == 0 || !Config::isSaneInterval(entry.second)) {
      throw std::invalid_argument("Bno085::Config: sensor " +
                                  std::string(toString(entry.first)) +
                                  " has an implausible report interval of " +
                                  std::to_string(entry.second.count()) + " us"
                                  " (use disableSensor() to turn one off)");
    }
  }
}

Bno085::~Bno085() {
  if (impl_) {
    impl_->shutdown();
  }
}

Bno085::Bno085(Bno085&& other) noexcept = default;
Bno085& Bno085::operator=(Bno085&& other) noexcept {
  if (this != &other) {
    if (impl_) impl_->shutdown();
    impl_ = std::move(other.impl_);
  }
  return *this;
}

void Bno085::open() {
  if (dispatching_callback) throw std::runtime_error("open is not allowed from a callback");
  std::lock_guard<std::recursive_mutex> control(impl_->control_mutex);
  if (impl_->opened.load(std::memory_order_acquire)) {
    return;
  }

  if (!impl_->acquireSession()) {
    impl_->releaseSession();
    throw std::runtime_error(
        "Bno085[" + impl_->config.name +
        "]: another device ('" + Sh2Session::instance().activeDeviceName() +
        "') already owns the CEVA SH-2 session in this process. The upstream "
        "driver keeps all protocol state in one global (sh2_t _sh2) and only a "
        "single SHTP instance (#define SHTP_INSTANCES 1 in shtp.c), so only one "
        "device can stream per process. Run one process per bus, or set "
        "Config::session_policy = WaitUntilReleased for sequential use.");
  }

  try {
    ceva_cancelled.store(false, std::memory_order_release);
    impl_->hal->open();

    if (impl_->config.hardware_reset_on_open) {
      impl_->hal->reset();
    }

    impl_->bridge = std::make_unique<detail::HalBridge>(*impl_->hal, impl_->config.name);
    impl_->bridge->primeCallbacks();
    detail::Sh2InstanceRouter::instance().attach(impl_->bridge->hal(), *impl_->bridge);

    impl_->reset_complete.store(false, std::memory_order_release);
    {
      std::lock_guard api(impl_->sh2_mutex);
      const int rc = sh2_open(impl_->bridge->hal(), &sh2AsyncCallback, impl_.get());
      // Register ownership before rethrowing: successful sh2_open may have
      // encountered a read error while waiting for its reset notification.
      impl_->sh2_session.store(rc == SH2_OK, std::memory_order_release);
      impl_->bridge->rethrowPendingError();
      if (rc != SH2_OK) {
        throw Sh2Error(std::string("sh2_open failed: ") + sh2StatusText(rc), rc);
      }
      sh2_setSensorCallback(&sh2SensorCallback, impl_.get());
    }

    // The hub advertises itself with an unsolicited reset notification; without
    // it every command would be rejected.
    if (!waitForReset(impl_->config.advert_timeout) && impl_->config.reset_recovery_on_open) {
      // Classic post-brown-out state: the hub is alive but never advertised.
      // One full re-initialisation recovers it (the behaviour shipped in CEVA
      // sh2 v1.4.0's reset-recovery fix).
      impl_->hal->reset();
      if (!waitForReset(impl_->config.advert_timeout)) {
        throw Sh2Error("No reset advertisement after recovery reset", SH2_ERR_TIMEOUT);
      }
    }

    if (impl_->config.require_advert_before_commands &&
        !impl_->reset_complete.load(std::memory_order_acquire)) {
      throw Sh2Error(
          "Bno085[" + impl_->config.name +
          "]: startup notification did not arrive before the handshake deadline. "
          "No decoded EXEC reset-complete notification was received. Verify the "
          "selected transport's settings, wiring, protocol straps and reset sequence. "
          "For UART-SHTP, open the tty before external reset; SPI and UART use "
          "different straps. Disabling the startup gate is not a transport fix.",
          SH2_ERR_TIMEOUT);
    }

    if (impl_->config.read_product_ids_on_open) {
      try {
        getProductIds();
      } catch (const std::exception& error) {
        std::fprintf(stderr, "bno08x: optional startup product-ID query failed: %s\n", error.what());
        std::unique_lock<std::shared_mutex> lock(impl_->data_mutex);
        impl_->cached_ids.reset();
      }
    }

    // Mark the device open *before* pushing the startup configuration: the
    // per-sensor helpers guard on isOpen(), and open() must be able to enable
    // its own sensors.  Any throw from here on still unwinds through close().
    impl_->opened.store(true, std::memory_order_release);
    applyStartupConfiguration();

    if (impl_->config.use_internal_service_thread && impl_->config.auto_start_service_thread) {
      impl_->startServiceThread();
    }
  } catch (...) {
    close();
    throw;
  }
}

void Bno085::close() noexcept {
  if (!impl_) {
    return;
  }
  if (impl_->owns_session.load(std::memory_order_acquire))
    ceva_cancelled.store(true, std::memory_order_release);
  if (dispatching_callback) {
    impl_->deferred_close.store(true);
    impl_->opened.store(false);
    impl_->stop_service.store(true);
    return;
  }
  std::lock_guard<std::recursive_mutex> control(impl_->control_mutex);
  impl_->stopServiceThread();
  impl_->closeDevice();
  impl_->releaseSession();
}

void Bno085Impl::closeDevice() noexcept {
  std::lock_guard<std::recursive_mutex> session_lock(ceva_mutex);
  opened.store(false, std::memory_order_release);
  const bool had_session = sh2_session.exchange(false, std::memory_order_acq_rel);
  {
    std::lock_guard<std::recursive_mutex> api(ceva_mutex);
    if (had_session) {
      try {
        sh2_close();
      } catch (...) {
        // sh2_close cannot throw; defensive only.
      }
    }
  }
  if (bridge != nullptr) {
    detail::Sh2InstanceRouter::instance().detach(bridge->hal());
    bridge.reset();
  }
  try {
    hal->close();
  } catch (...) {
    // close() is noexcept by contract.
  }
  reset_complete.store(false, std::memory_order_release);
  {
    std::unique_lock<std::shared_mutex> lock(data_mutex);
    for (auto& item : cache) item.reset();
    cached_ids.reset();
  }
  {
    std::lock_guard<std::mutex> lock(enabled_mutex);
    enabled.clear(); intervals.clear(); feature_cache.clear();
  }
  {
    std::lock_guard<std::mutex> lock(callback_mutex);
    pending_callbacks.clear();
  }
}

bool Bno085::isOpen() const noexcept { return impl_->opened.load(std::memory_order_acquire); }

HalInterface* Bno085::transport() const noexcept { return impl_->hal.get(); }

const std::string& Bno085::name() const noexcept { return impl_->config.name; }

Bno085::Config Bno085::config() const { return impl_->config; }

bool Bno085::Config::isSaneInterval(ReportInterval interval) noexcept {
  const auto us = interval.count();
  return us == 0 || (us >= 1 && us <= 10000000);
}

void Bno085::throwIfError(int code, const char* op, SensorId id) const {
  if (impl_->bridge) impl_->bridge->rethrowPendingError();
  if (code == SH2_OK) {
    return;
  }
  const std::string msg = std::string("Bno085[") + impl_->config.name + "] " + op +
                          " failed: " + sh2StatusText(code) + " (sensor " +
                          toString(id) + ")";
  if (impl_->config.throw_on_sh2_error) {
    throw Sh2Error(msg, code, id);
  }
  std::fprintf(stderr, "bno08x: %s\n", msg.c_str());
}

/* ========================================================================== */
/*  Service                                                                   */
/* ========================================================================== */

PollResult Bno085::service(std::chrono::milliseconds timeout) {
  if (!isOpen()) {
    return PollResult{0, true, std::chrono::microseconds{0}};
  }
  const auto start = std::chrono::steady_clock::now();
  auto state = impl_;
  const unsigned drained = state->serviceOnce(timeout);
  state->dispatchCallbacks();
  if (state->deferred_close.exchange(false)) {
    state->closeDevice();
    state->releaseSession();
  }
  const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
      std::chrono::steady_clock::now() - start);
  return PollResult{drained, drained == 0u, elapsed};
}

std::uint64_t Bno085::pumpFor(std::chrono::milliseconds duration) {
  // Like service(), retain state independently of the public object's lifetime:
  // a manually dispatched callback may destroy that object.
  auto state = impl_;
  const std::uint64_t before = state->stats_events.load(std::memory_order_acquire);
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (state->opened.load(std::memory_order_acquire) &&
         std::chrono::steady_clock::now() < deadline) {
    state->serviceOnce(std::chrono::milliseconds(5));
    state->dispatchCallbacks();
    if (state->deferred_close.exchange(false)) {
      state->closeDevice();
      state->releaseSession();
    }
  }
  return state->stats_events.load(std::memory_order_acquire) - before;
}

Statistics Bno085::statistics() const {
  Statistics out = impl_->hal->statistics();
  out.sensor_events += impl_->stats_events.load(std::memory_order_relaxed);
  out.reset_count += impl_->stats_resets.load(std::memory_order_relaxed);
  out.service_cycles += impl_->stats_service_cycles.load(std::memory_order_relaxed);
  return out;
}

void Bno085::resetStatistics() noexcept {
  impl_->stats_events.store(0);
  impl_->stats_resets.store(0);
  impl_->stats_bad_reports.store(0);
  impl_->stats_service_cycles.store(0);
  impl_->hal->resetStatistics();
}

/* ========================================================================== */
/*  Sensor configuration                                                     */
/* ========================================================================== */

void Bno085::applyStartupConfiguration() {
  // The default streaming set is what a robotics/control workload wants: a
  // fused attitude, the raw IMU triads, and the magnetometer for heading.
  std::vector<std::pair<SensorId, ReportInterval>> wanted = impl_->config.sensors;
  if (wanted.empty() && impl_->config.enable_default_stream_set) {
    const ReportInterval interval = impl_->config.default_report_interval;
    wanted = {
        {SensorId::RotationVector, interval},
        {SensorId::AccelerometerCalibrated, interval},
        {SensorId::GyroscopeCalibrated, interval},
        {SensorId::MagneticFieldCalibrated, interval},
    };
  }

  for (const auto& entry : wanted) {
    enableSensor(entry.first, entry.second);
  }

  if (impl_->config.dynamic_calibration) {
    setDynamicCalibration(*impl_->config.dynamic_calibration);
  }
  if (impl_->config.system_orientation) {
    writeOrientationRecord(*impl_->config.system_orientation);
  }
}

void Bno085::enableSensor(SensorId id, ReportInterval interval) {
  impl_->requireAdvertised("enableSensor");
  if (!isOpen()) {
    throw std::runtime_error("Bno085::enableSensor: device is not open");
  }
  if (!Config::isSaneInterval(interval)) {
    throw std::invalid_argument("Bno085::enableSensor: implausible interval " +
                                std::to_string(interval.count()) + " us for " + toString(id));
  }

  SensorConfig cfg;
  cfg.report_interval = interval;
  if (id == SensorId::GyroIntegratedRotationVector &&
      interval > impl_->config.default_report_interval) {
    cfg.report_interval = impl_->config.gyro_integrated_rv_interval;
  }
  // setSensorConfig() owns the enabled/intervals bookkeeping; doing it here too
  // would report the same sensor twice from enabledSensors().
  setSensorConfig(id, cfg);
  std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
  impl_->intervals[id] = cfg.report_interval;
}

void Bno085::disableSensor(SensorId id) {
  if (!isOpen()) {
    return;
  }
  SensorConfig cfg;
  cfg.report_interval = kDisabledSensor;
  {
    std::lock_guard api(impl_->sh2_mutex);
    sh2_SensorConfig_t sc = makeSh2Config(cfg);
    const int rc = sh2_setSensorConfig(toRaw(id), &sc);
    throwIfError(rc, "disableSensor", id);
  }
  std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
  std::vector<SensorId>& enabled = impl_->enabled;
  enabled.erase(std::remove(enabled.begin(), enabled.end(), id), enabled.end());
  impl_->intervals.erase(id);
}

void Bno085::configureSensors(const std::vector<std::pair<SensorId, ReportInterval>>& sensors) {
  for (const auto& entry : sensors) {
    if (entry.second.count() == 0) {
      disableSensor(entry.first);
    } else {
      enableSensor(entry.first, entry.second);
    }
  }
}

void Bno085::setSensorConfig(SensorId id, const SensorConfig& config) {
  impl_->requireAdvertised("setSensorConfig");
  if (!isOpen()) {
    throw std::runtime_error("Bno085::setSensorConfig: device is not open");
  }
  if (!Config::isSaneInterval(config.report_interval)) {
    throw std::invalid_argument(std::string("Bno085::setSensorConfig: implausible interval for ") +
                                toString(id));
  }
  sh2_SensorConfig_t sc = makeSh2Config(config);
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setSensorConfig(toRaw(id), &sc);
  throwIfError(rc, "setSensorConfig", id);

  std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
  impl_->intervals[id] = config.report_interval;
  std::vector<SensorId>& enabled = impl_->enabled;
  if (config.report_interval.count() == 0) {
    enabled.erase(std::remove(enabled.begin(), enabled.end(), id), enabled.end());
  } else if (std::find(enabled.begin(), enabled.end(), id) == enabled.end()) {
    enabled.push_back(id);
  }
}

SensorConfig Bno085::getSensorConfig(SensorId id) const {
  SensorConfig out;
  sh2_SensorConfig_t sc {};
  std::memset(&sc, 0, sizeof(sc));
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getSensorConfig(toRaw(id), &sc);
    impl_->bridge->rethrowPendingError();
    if (rc != SH2_OK) {
      // Not fatal: fall back to the interval we last wrote for this sensor.
      std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
      const auto it = impl_->intervals.find(id);
      if (it != impl_->intervals.end()) {
        out.report_interval = it->second;
      }
      return out;
    }
  }
  return fromSh2Config(sc);
}

ReportInterval Bno085::reportInterval(SensorId id) const {
  {
    std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
    const auto it = impl_->intervals.find(id);
    if (it != impl_->intervals.end()) {
      return it->second;
    }
  }
  return getSensorConfig(id).report_interval;
}

void Bno085::flush(SensorId id) {
  impl_->requireAdvertised("flush");
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_flush(toRaw(id));
  throwIfError(rc, "flush", id);
}

void Bno085::disableAllSensors() noexcept {
  std::vector<SensorId> snapshot;
  {
    std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
    snapshot = impl_->enabled;
  }
  for (const auto id : snapshot) {
    try {
      disableSensor(id);
    } catch (const std::exception&) {
      // best effort during teardown
    }
  }
}

std::vector<SensorId> Bno085::enabledSensors() const {
  std::lock_guard<std::mutex> lock(impl_->enabled_mutex);
  return impl_->enabled;
}

bool Bno085::hasFreshData(SensorId id, Microseconds max_age) const {
  const auto e = impl_->loadEvent(id);
  if (!e.has_value()) {
    return false;
  }
  const auto age = std::chrono::duration_cast<Microseconds>(hostNow() - e->host_timestamp);
  return age <= max_age;
}

/* ========================================================================== */
/*  Cached getters                                                            */
/* ========================================================================== */

std::optional<QuaternionSample> Bno085::rotationVector() const {
  const auto e = impl_->loadEvent(SensorId::RotationVector);
  if (!e) return std::nullopt;
  return e->asQuaternion();
}

std::optional<QuaternionSample> Bno085::gameRotationVector() const {
  const auto e = impl_->loadEvent(SensorId::GameRotationVector);
  if (!e) return std::nullopt;
  return e->asQuaternion();
}

std::optional<QuaternionSample> Bno085::geomagneticRotationVector() const {
  const auto e = impl_->loadEvent(SensorId::GeomagneticRotationVector);
  if (!e) return std::nullopt;
  return e->asQuaternion();
}

std::optional<QuaternionSample> Bno085::arVrStabilizedRotationVector() const {
  const auto e = impl_->loadEvent(SensorId::ArVrStabilizedRotationVector);
  if (!e) return std::nullopt;
  return e->asQuaternion();
}

std::optional<QuaternionSample> Bno085::arVrStabilizedGeomagneticVector() const {
  const auto e = impl_->loadEvent(SensorId::ArVrStabilizedGeomagneticVector);
  if (!e) return std::nullopt;
  return e->asQuaternion();
}

std::optional<GyroIntegratedRvSample> Bno085::gyroIntegratedRotationVector() const {
  const auto e = impl_->loadEvent(SensorId::GyroIntegratedRotationVector);
  if (!e) return std::nullopt;
  return e->gyro_integrated;
}

std::optional<QuaternionSample> Bno085::quaternion() const {
  std::optional<SensorEvent> newest;
  std::shared_lock<std::shared_mutex> lock(impl_->data_mutex);
  for (auto id : {SensorId::RotationVector, SensorId::GyroIntegratedRotationVector,
                 SensorId::ArVrStabilizedRotationVector, SensorId::GeomagneticRotationVector,
                 SensorId::GameRotationVector, SensorId::ArVrStabilizedGeomagneticVector}) {
    const auto& value = impl_->cache[toRaw(id)];
    if (value && (!newest || value->host_timestamp > newest->host_timestamp)) newest = value;
  }
  return newest ? std::optional<QuaternionSample>(newest->asQuaternion()) : std::nullopt;
}

std::optional<EulerAnglesDegrees> Bno085::euler() const {
  const auto q = quaternion();
  if (!q) return std::nullopt;
  return toEulerDegrees(q->quaternion);
}

std::optional<EulerAngles> Bno085::eulerRadians() const {
  const auto q = quaternion();
  if (!q) return std::nullopt;
  return toEulerRadians(q->quaternion);
}

std::optional<Vector3Sample> Bno085::accelerometer() const {
  const auto e = impl_->loadEvent(SensorId::AccelerometerCalibrated);
  if (!e) return std::nullopt;
  return e->asVector3();
}

std::optional<RawImuSample> Bno085::rawAccelerometer() const {
  const auto e = impl_->loadEvent(SensorId::AccelerometerRaw);
  if (!e) return std::nullopt;
  return e->raw;
}

std::optional<GyroscopeSample> Bno085::gyroscope() const {
  const auto e = impl_->loadEvent(SensorId::GyroscopeCalibrated);
  if (!e) return std::nullopt;
  return e->asGyroscope();
}

std::optional<GyroscopeSample> Bno085::uncalibratedGyroscope() const {
  const auto e = impl_->loadEvent(SensorId::GyroscopeUncalibrated);
  if (!e) return std::nullopt;
  return e->asGyroscope();
}

std::optional<RawImuSample> Bno085::rawGyroscope() const {
  const auto e = impl_->loadEvent(SensorId::GyroscopeRaw);
  if (!e) return std::nullopt;
  return e->raw;
}

std::optional<Vector3Sample> Bno085::magnetometer() const {
  const auto e = impl_->loadEvent(SensorId::MagneticFieldCalibrated);
  if (!e) return std::nullopt;
  return e->asVector3();
}

std::optional<Vector3Sample> Bno085::uncalibratedMagnetometer() const {
  const auto e = impl_->loadEvent(SensorId::MagneticFieldUncalibrated);
  if (!e) return std::nullopt;
  return e->asVector3();
}

std::optional<RawImuSample> Bno085::rawMagnetometer() const {
  const auto e = impl_->loadEvent(SensorId::MagnetometerRaw);
  if (!e) return std::nullopt;
  return e->raw;
}

std::optional<Vector3Sample> Bno085::linearAcceleration() const {
  const auto e = impl_->loadEvent(SensorId::LinearAcceleration);
  if (!e) return std::nullopt;
  return e->asVector3();
}

std::optional<Vector3Sample> Bno085::gravity() const {
  const auto e = impl_->loadEvent(SensorId::Gravity);
  if (!e) return std::nullopt;
  return e->asVector3();
}

std::optional<StepCounterSample> Bno085::stepCounter() const {
  const auto e = impl_->loadEvent(SensorId::StepCounter);
  if (!e) return std::nullopt;
  return e->step;
}

std::optional<TapSample> Bno085::tapDetector() const {
  const auto e = impl_->loadEvent(SensorId::TapDetector);
  if (!e) return std::nullopt;
  return e->tap;
}

std::optional<StabilitySample> Bno085::stabilityClassifier() const {
  const auto e = impl_->loadEvent(SensorId::StabilityClassifier);
  if (!e) return std::nullopt;
  return e->stability;
}

std::optional<ActivitySample> Bno085::personalActivity() const {
  const auto e = impl_->loadEvent(SensorId::PersonalActivityClassifier);
  if (!e) return std::nullopt;
  return e->activity;
}

std::optional<ScalarSample> Bno085::pressure() const {
  const auto e = impl_->loadEvent(SensorId::Pressure);
  if (!e) return std::nullopt;
  return e->scalar;
}

std::optional<ScalarSample> Bno085::temperature() const {
  const auto e = impl_->loadEvent(SensorId::Temperature);
  if (!e) return std::nullopt;
  return e->scalar;
}

std::optional<ScalarSample> Bno085::ambientLight() const {
  const auto e = impl_->loadEvent(SensorId::AmbientLight);
  if (!e) return std::nullopt;
  return e->scalar;
}

std::optional<ScalarSample> Bno085::humidity() const {
  const auto e = impl_->loadEvent(SensorId::Humidity);
  if (!e) return std::nullopt;
  return e->scalar;
}

std::optional<ScalarSample> Bno085::proximity() const {
  const auto e = impl_->loadEvent(SensorId::Proximity);
  if (!e) return std::nullopt;
  return e->scalar;
}

std::optional<SensorEvent> Bno085::lastEvent(SensorId id) const { return impl_->loadEvent(id); }

/* ========================================================================== */
/*  Callbacks                                                                 */
/* ========================================================================== */

void Bno085::setOnSensorEvent(SensorEventCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->callback_mutex);
  impl_->on_sensor_event = std::move(callback);
}

void Bno085::clearOnSensorEvent() noexcept {
  std::lock_guard<std::mutex> lock(impl_->callback_mutex);
  impl_->on_sensor_event = nullptr;
}

void Bno085::setOnReset(ResetCallback callback) {
  std::lock_guard<std::mutex> lock(impl_->callback_mutex);
  impl_->on_reset = std::move(callback);
}

void Bno085::clearOnReset() noexcept {
  std::lock_guard<std::mutex> lock(impl_->callback_mutex);
  impl_->on_reset = nullptr;
}

bool Bno085::hasObservers() const noexcept {
  std::lock_guard<std::mutex> lock(impl_->callback_mutex);
  return static_cast<bool>(impl_->on_sensor_event) || static_cast<bool>(impl_->on_reset);
}

/* ========================================================================== */
/*  Commands                                                                  */
/* ========================================================================== */

bool Bno085::waitForReset(std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    if (impl_->reset_complete.load(std::memory_order_acquire)) {
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    // Pump before the service thread starts. Preserve GPIO/SPI failures rather
    // than misreporting them as an absent reset notification.
    impl_->hal->poll(std::chrono::milliseconds(2), 1u);
    std::lock_guard api(impl_->sh2_mutex);
    sh2_service();
    impl_->bridge->rethrowPendingError();
  }
}

void Bno085::setTareNow(AxesMask axes, TareBasis basis) {
  impl_->requireAdvertised("setTareNow");
  if (axes.empty()) {
    throw std::invalid_argument("Bno085::setTareNow: at least one of X, Y or Z must be set");
  }
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setTareNow(static_cast<uint8_t>(axes.bits),
                                static_cast<sh2_TareBasis_t>(basis));
  throwIfError(rc, "setTareNow");
}

void Bno085::clearTare() {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_clearTare();
  throwIfError(rc, "clearTare");
}

void Bno085::persistTare() {
  impl_->requireAdvertised("persistTare");
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_persistTare();
  throwIfError(rc, "persistTare");
}

void Bno085::setReorientation(const Quaternion& orientation) {
  const Quaternion q = orientation.normalized();
  sh2_Quaternion_t sq {};
  sq.x = q.x;
  sq.y = q.y;
  sq.z = q.z;
  sq.w = q.w;
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setReorientation(&sq);
  throwIfError(rc, "setReorientation");
}

void Bno085::setDynamicCalibration(const DynamicCalibrationConfig& cal) {
  impl_->requireAdvertised("setDynamicCalibration");
  const uint8_t mask = cal.toCalMask();
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setCalConfig(mask);
  throwIfError(rc, "setCalConfig");
}

void Bno085::setDynamicCalibration(bool accel, bool gyro, bool mag) {
  impl_->requireAdvertised("setDynamicCalibration");
  DynamicCalibrationConfig cal;
  cal.accel = accel;
  cal.gyro = gyro;
  cal.mag = mag;
  setDynamicCalibration(cal);
}

DynamicCalibrationConfig Bno085::dynamicCalibration() const {
  uint8_t mask = 0;
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_getCalConfig(&mask);
  throwIfError(rc, "getCalConfig");
  return DynamicCalibrationConfig::fromCalMask(mask);
}

void Bno085::saveDcdNow() {
  impl_->requireAdvertised("saveDcdNow");
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_saveDcdNow();
  throwIfError(rc, "saveDcdNow");
}

void Bno085::setDcdAutoSave(bool enabled) {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setDcdAutoSave(enabled);
  throwIfError(rc, "setDcdAutoSave");
}

void Bno085::clearDcdAndReset() {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_clearDcdAndReset();
  throwIfError(rc, "clearDcdAndReset");
}

void Bno085::startCalibration(ReportInterval interval) {
  if (!Config::isSaneInterval(interval) || interval.count() == 0) {
    throw std::invalid_argument("Bno085::startCalibration: interval must be > 0 us");
  }
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_startCal(static_cast<uint32_t>(interval.count()));
  throwIfError(rc, "startCal");
}

CalibrationStatus Bno085::finishCalibration() {
  impl_->requireAdvertised("finishCalibration");
  sh2_CalStatus_t status {};
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_finishCal(&status);
  throwIfError(rc, "finishCal");
  return static_cast<CalibrationStatus>(status);
}

void Bno085::writeOrientationRecord(const Quaternion& orientation) {
  if (!orientation.isSane() || orientation.norm() < 1e-12)
    throw std::invalid_argument("Mounting orientation must be a finite nonzero quaternion");
  const Quaternion q = orientation.normalized();
  // SH-2 Reference Manual v1.2 section 4.3.4, Figure 7: four signed
  // Q30 words, in X,Y,Z,W order (NOT the Q14 sensor report representation).
  const auto toQ30 = [](double v) {
    return static_cast<std::uint32_t>(static_cast<std::int32_t>(std::llround(v * 1073741824.0)));
  };
  std::array<std::uint32_t, 4> words{toQ30(q.x), toQ30(q.y), toQ30(q.z), toQ30(q.w)};

  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setFrs(frs::kSystemOrientation, words.data(),
                            static_cast<std::uint16_t>(words.size()));
  throwIfError(rc, "setFrs(system_orientation)");
}

void Bno085::setSensorOrientation(const Quaternion& orientation) {
  impl_->requireAdvertised("setSensorOrientation");
  if (!orientation.isSane()) {
    throw std::invalid_argument("Bno085::setSensorOrientation: quaternion is not finite");
  }
  writeOrientationRecord(orientation);
  reinitialize();
}

std::optional<Quaternion> Bno085::sensorOrientation() const {
  const auto words = readFrs(frs::kSystemOrientation);
  if (words.empty()) {
    return std::nullopt;
  }
  if (words.size() != 4) throw Sh2Error("Orientation record must contain four Q30 words", SH2_ERR_IO);
  const auto fromQ30 = [](std::uint32_t word) {
    const std::int64_t raw = (word & 0x80000000u) ?
        static_cast<std::int64_t>(word) - 4294967296LL : static_cast<std::int64_t>(word);
    return static_cast<double>(raw) / 1073741824.0;
  };
  // The documented all-zero record means no reorientation.
  return Quaternion{fromQ30(words[3]), fromQ30(words[0]), fromQ30(words[1]),
                    fromQ30(words[2])}.normalized();
}

std::vector<std::uint32_t> Bno085::readFrs(std::uint16_t record_id) const {
  impl_->requireAdvertised("vector<std");
  std::vector<std::uint32_t> data(frs::kMaxFrsWords, 0u);
  std::uint16_t words = static_cast<std::uint16_t>(data.size());
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getFrs(record_id, data.data(), &words);
    throwIfError(rc, "getFrs");
  }
  if (words > data.size()) throw Sh2Error("FRS response exceeded capacity", SH2_ERR_IO);
  data.resize(words);
  return data;
}

void Bno085::writeFrs(std::uint16_t record_id, const std::vector<std::uint32_t>& words) {
  impl_->requireAdvertised("writeFrs");
  if (words.size() > frs::kMaxFrsWords) {
    throw std::invalid_argument("Bno085::writeFrs: record exceeds " +
                                std::to_string(frs::kMaxFrsWords) + " words");
  }
  std::vector<std::uint32_t> copy = words;
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setFrs(record_id, copy.data(),
                            static_cast<std::uint16_t>(copy.size()));
  throwIfError(rc, "setFrs");
}

void Bno085::deleteFrs(std::uint16_t record_id) {
  impl_->requireAdvertised("deleteFrs");
  std::vector<std::uint32_t> empty;
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_setFrs(record_id, empty.data(), 0);
  throwIfError(rc, "setFrs(delete)");
}

ProductIds Bno085::getProductIds() {
  impl_->requireAdvertised("getProductIds");
  std::lock_guard session(impl_->sh2_mutex);
  sh2_ProductIds_t ids {};
  std::memset(&ids, 0, sizeof(ids));
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getProdIds(&ids);
    throwIfError(rc, "getProdIds");
  }
  ProductIds out;
  out.num_entries = std::min<std::uint8_t>(ids.numEntries,
                                           static_cast<std::uint8_t>(out.entries.size()));
  for (std::size_t i = 0; i < out.num_entries; ++i) {
    auto& dst = out.entries[i];
    const auto& src = ids.entry[i];
    dst.reset_cause = src.resetCause;
    dst.version_major = src.swVersionMajor;
    dst.version_minor = src.swVersionMinor;
    dst.version_patch = src.swVersionPatch;
    dst.part_number = src.swPartNumber;
    dst.build_number = src.swBuildNumber;
  }
  {
    std::unique_lock<std::shared_mutex> lock(impl_->data_mutex);
    impl_->cached_ids = out;
  }
  return out;
}

std::optional<ProductIds> Bno085::cachedProductIds() const {
  std::shared_lock<std::shared_mutex> lock(impl_->data_mutex);
  return impl_->cached_ids;
}

OscillatorType Bno085::oscillatorType() const {
  impl_->requireAdvertised("oscillatorType");
  sh2_OscType_t type {};
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_getOscType(&type);
  throwIfError(rc, "getOscType");
  return static_cast<OscillatorType>(type);
}

SensorCounts Bno085::getCounts(SensorId id) const {
  impl_->requireAdvertised("getCounts");
  sh2_Counts_t counts {};
  std::memset(&counts, 0, sizeof(counts));
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getCounts(toRaw(id), &counts);
    throwIfError(rc, "getCounts", id);
  }
  SensorCounts out;
  out.offered = counts.offered;
  out.accepted = counts.accepted;
  out.on = counts.on;
  out.attempted = counts.attempted;
  return out;
}

void Bno085::clearCounts(SensorId id) {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_clearCounts(toRaw(id));
  throwIfError(rc, "clearCounts", id);
}

std::vector<ErrorRecord> Bno085::getErrors(std::uint8_t severity) const {
  impl_->requireAdvertised("vector<ErrorRecord> Bno085");
  std::vector<sh2_ErrorRecord_t> raw(8, sh2_ErrorRecord_t {});
  std::uint16_t n = static_cast<std::uint16_t>(raw.size());
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getErrors(severity, raw.data(), &n);
    throwIfError(rc, "getErrors");
  }
  std::vector<ErrorRecord> out;
  out.reserve(n);
  for (std::uint16_t i = 0; i < n; ++i) {
    ErrorRecord r;
    r.severity = raw[i].severity;
    r.sequence = raw[i].sequence;
    r.source = raw[i].source;
    r.error = raw[i].error;
    r.module = raw[i].module;
    r.code = raw[i].code;
    out.push_back(r);
  }
  return out;
}

SensorMetadata Bno085::getMetadata(SensorId id) const {
  impl_->requireAdvertised("getMetadata");
  sh2_SensorMetadata_t meta {};
  std::memset(&meta, 0, sizeof(meta));
  {
    std::lock_guard api(impl_->sh2_mutex);
    const int rc = sh2_getMetadata(toRaw(id), &meta);
    throwIfError(rc, "getMetadata", id);
  }
  SensorMetadata out;
  out.motion_engine_version = meta.meVersion;
  out.motion_hub_version = meta.mhVersion;
  out.sensor_hub_version = meta.shVersion;
  out.range = meta.range;
  out.resolution = meta.resolution;
  out.revision = meta.revision;
  out.power_ma = meta.power_mA;
  out.min_period_us = meta.minPeriod_uS;
  out.max_period_us = meta.maxPeriod_uS;
  out.q_point1 = meta.qPoint1;
  out.q_point2 = meta.qPoint2;
  out.q_point3 = meta.qPoint3;
  out.vendor_id = std::string(meta.vendorId, strnlen(meta.vendorId, sizeof(meta.vendorId)));
  for (std::size_t i = 0; i < out.sensor_specific.size() && i < sizeof(meta.sensorSpecific); ++i) {
    out.sensor_specific[i] = meta.sensorSpecific[i];
  }
  out.sensor_specific_len = meta.sensorSpecificLen;
  return out;
}

void Bno085::reinitialize() {
  impl_->requireAdvertised("reinitialize");
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_reinitialize();
  throwIfError(rc, "reinitialize");
  // INITIALIZE is completed by its command response, not a new EXEC reset.
  impl_->reset_complete.store(rc == SH2_OK, std::memory_order_release);
}

void Bno085::devReset() {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_devReset();
  throwIfError(rc, "devReset");
}

void Bno085::devOn() {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_devOn();
  throwIfError(rc, "devOn");
}

void Bno085::devSleep() {
  std::lock_guard api(impl_->sh2_mutex);
  const int rc = sh2_devSleep();
  throwIfError(rc, "devSleep");
}

}  // namespace bno08x
