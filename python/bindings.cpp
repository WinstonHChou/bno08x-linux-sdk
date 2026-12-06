/*
 * python/bindings.cpp - pybind11 extension module exposing the bno08x SDK to
 * Python 3.8+.
 *
 * Concurrency contract
 * --------------------
 * Every entry point that can block - opening the device, waiting on a GPIO
 * edge, driving an SHTP command, completing a flash-record round trip - is
 * bound with `py::call_guard<py::gil_scoped_release>()`.  A Python control loop
 * therefore never serialises behind the interpreter while the SDK service
 * thread owns the bus, and Ctrl-C in the main thread is still honoured.
 *
 * The inverse direction (SDK service thread -> Python callback) acquires the
 * GIL explicitly around each invocation and resolves the callable through a
 * module-level registry, so a py::function can never be created or destroyed
 * without the interpreter lock and cannot outlive interpreter shutdown.
 *
 * Durations are exposed as plain integers (microseconds / milliseconds) rather
 * than pybind11's chrono caster, which interprets bare numbers as seconds -
 * a silent 1e6x scaling bug waiting to happen.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include <bno08x/bno085.hpp>
#include <bno08x/hal_interface.hpp>
#include <bno08x/linux_i2c_hal.hpp>
#include <bno08x/linux_spi_hal.hpp>
#include <bno08x/linux_uart_hal.hpp>
#include <bno08x/mock_hal.hpp>
#include <bno08x/types.hpp>

#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <atomic>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <unordered_map>
#include <type_traits>
#include <utility>
#include <vector>

namespace py = pybind11;

using namespace bno08x;

namespace {

/* -------------------------------------------------------------------------- */
/*  Python callback registry                                                  */
/* -------------------------------------------------------------------------- */

/// Stores py::function objects under an integer id so that their creation and
/// destruction always happens with the GIL held.
class CallbackStore {
 public:
  int store(Bno085* owner, py::function fn) {
    eraseOwner(owner);
    std::lock_guard<std::mutex> lock(mutex_);
    const int id = next_id_++;
    slots_.emplace(id, Entry{owner, std::move(fn)});
    return id;
  }

  bool erase(Bno085* owner, int id) {
    py::function released;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto it = slots_.find(id);
      if (it == slots_.end() || it->second.owner != owner) return false;
      released = std::move(it->second.fn);
      slots_.erase(it);
    }
    return true;
  }

  void eraseOwner(Bno085* owner) {
    std::vector<py::function> released;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto it = slots_.begin(); it != slots_.end();) {
        if (it->second.owner == owner) {
          released.push_back(std::move(it->second.fn));
          it = slots_.erase(it);
        } else ++it;
      }
    }
  }

  /// Returns true when the id existed.  Callers must already hold the GIL.
  template <typename... Args>
  bool call(int id, Args&&... args) {
    py::function fn;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      const auto it = slots_.find(id);
      if (it == slots_.end()) return false;
      fn = it->second.fn;
    }
    // User code can remove or replace its own callback; never hold the lock.
    fn(std::forward<Args>(args)...);
    return true;
  }

  void clear() {
    std::unordered_map<int, Entry> released;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      released.swap(slots_);
    }
  }

 private:
  mutable std::mutex mutex_;
  struct Entry { Bno085* owner; py::function fn; };
  std::unordered_map<int, Entry> slots_;
  inline static std::atomic<int> next_id_{1};
};

CallbackStore g_sensor_callbacks;
CallbackStore g_async_callbacks;

/// Run @p fn with the GIL released, then convert and return its result with the
/// GIL re-acquired.
///
/// Native return conversion under py::call_guard is safe: pybind11 restores
/// the GIL before casting native results. This helper is necessary only when
/// a lambda itself constructs Python objects (for example pollResultTuple).
template <typename Fn>
auto without_gil(Fn&& fn) -> std::enable_if_t<!std::is_void<std::invoke_result_t<Fn>>::value,
                                               std::invoke_result_t<Fn>> {
  std::invoke_result_t<Fn> result;
  {
    py::gil_scoped_release release;
    result = fn();
  }
  return result;
}

template <typename Fn>
auto without_gil(Fn&& fn) -> std::enable_if_t<std::is_void<std::invoke_result_t<Fn>>::value> {
  py::gil_scoped_release release;
  fn();
}

std::set<Bno085*> live_devices; // accessed only with the GIL held
Bno085* track(Bno085* dev) { live_devices.insert(dev); return dev; }

void closePythonDevice(Bno085& dev) {
  without_gil([&] { dev.close(); });
  dev.clearOnSensorEvent();
  dev.clearOnReset();
  g_sensor_callbacks.eraseOwner(&dev);
  g_async_callbacks.eraseOwner(&dev);
}
struct DeviceDeleter {
  void operator()(Bno085* dev) const {
    if (!dev) return;
    closePythonDevice(*dev);
    live_devices.erase(dev);
    // Bno085Impl holds the worker state if this is the worker's own callback.
    without_gil([&] { delete dev; });
  }
};
using PythonDevice = std::unique_ptr<Bno085, DeviceDeleter>;

void clearAllCallbacks() {
  // Clear callbacks under the GIL, but joins must release it. Keep Python
  // owners alive while dropping registry references (which may break cycles).
  std::vector<py::object> owners;
  for (auto* dev : live_devices)
    owners.push_back(py::cast(dev, py::return_value_policy::reference));
  for (auto& owner : owners) closePythonDevice(owner.cast<Bno085&>());
  g_sensor_callbacks.clear();
  g_async_callbacks.clear();
}

/* -------------------------------------------------------------------------- */
/*  Conversion helpers                                                        */
/* -------------------------------------------------------------------------- */

using SensorPair = std::pair<SensorId, ReportInterval>;
using SensorTuple = std::tuple<SensorId, int>;

std::vector<SensorTuple> configSensors(const std::vector<SensorPair>& in) {
  std::vector<SensorTuple> out;
  out.reserve(in.size());
  for (const auto& e : in) {
    out.emplace_back(e.first, static_cast<int>(e.second.count()));
  }
  return out;
}

void setConfigSensors(Bno085::Config& cfg, const std::vector<SensorTuple>& in) {
  cfg.sensors.clear();
  cfg.sensors.reserve(in.size());
  for (const auto& e : in) {
    cfg.sensors.emplace_back(std::get<0>(e), ReportInterval(std::get<1>(e)));
  }
}

py::tuple pollResultTuple(const PollResult& r) {
  return py::make_tuple(r.events, r.timed_out, static_cast<long long>(r.elapsed.count()));
}

}  // namespace

PYBIND11_MODULE(bno08x_sdk, m) {
  m.doc() = "BNO08x (CEVA SH-2) 9-DOF sensor hub driver for Linux SBCs.\n\n"
            "This module wraps the native libbno08x_sdk C++17 library. All "
            "transport-blocking calls release the GIL; sensor data is served "
            "from a mutex-protected cache that never touches the bus.";

  m.attr("__version__") = BNO08X_VERSION_STRING;
  m.attr("sh2_version") = BNO08X_SH2_VERSION;
  m.attr("max_spi_speed_hz") = BNO08X_MAX_SPI_SPEED_HZ;

  /* ------------------------------------------------------------------------ */
  /*  Exceptions                                                              */
  /* ------------------------------------------------------------------------ */
  static py::exception<Sh2Error> sh2_error(m, "Sh2Error", PyExc_RuntimeError);
  py::register_exception_translator([](std::exception_ptr p) {
    try {
      if (p) {
        std::rethrow_exception(p);
      }
    } catch (const Sh2Error& e) {
      PyErr_SetString(sh2_error.ptr(), e.what());
    } catch (const std::system_error& e) {
      // Construct OSError(errno, message), not OSError(message), so Python
      // callers can inspect .errno as well as the original transport context.
      PyObject* error = PyObject_CallFunction(PyExc_OSError, "is", e.code().value(), e.what());
      if (error != nullptr) {
        PyErr_SetObject(PyExc_OSError, error);
        Py_DECREF(error);
      }
    }
    // Other exception types are left to pybind11's standard translators,
    // notably builtin_exception (IndexError/TypeError) and error_already_set.
  });

  /* ------------------------------------------------------------------------ */
  /*  Geometry                                                                */
  /* ------------------------------------------------------------------------ */
  py::class_<Vector3> vec(m, "Vector3",
                         "A 3-axis physical quantity in sensor-frame coordinates.");
  vec.def(py::init<double, double, double>(), py::arg("x") = 0.0, py::arg("y") = 0.0,
          py::arg("z") = 0.0,
          "Create a vector; units depend on the originating report.")
      .def_readwrite("x", &Vector3::x)
      .def_readwrite("y", &Vector3::y)
      .def_readwrite("z", &Vector3::z)
      .def("norm", &Vector3::norm, "Euclidean length.")
      .def("normalized", &Vector3::normalized, "Unit-length copy (zero vector if degenerate).")
      .def("is_sane", &Vector3::isSane, "True when every component is finite and plausible.")
      .def("__repr__", [](const Vector3& v) {
        return "Vector3(x=" + std::to_string(v.x) + ", y=" + std::to_string(v.y) +
               ", z=" + std::to_string(v.z) + ")";
      })
      .def("__len__", [](const Vector3&) { return 3; })
      .def("__getitem__",
           [](const Vector3& v, int i) {
             switch (i) {
               case 0: return v.x;
               case 1: return v.y;
               case 2: return v.z;
               default:
                 throw py::index_error("Vector3 index must be 0, 1 or 2");
             }
           },
           py::arg("index"), "Access (x, y, z) by position.")
      .def("__iter__",
           [](const Vector3& v) {
             return py::iter(py::make_tuple(v.x, v.y, v.z));
           },
           "Iterate over (x, y, z).");

  py::class_<Quaternion> quat(m, "Quaternion", "Unit quaternion ordered (w, x, y, z).");
  quat.def(py::init<double, double, double, double>(), py::arg("w") = 1.0, py::arg("x") = 0.0,
           py::arg("y") = 0.0, py::arg("z") = 0.0,
           "Create a quaternion; w is the real (scalar) component.")
      .def_readwrite("w", &Quaternion::w)
      .def_readwrite("x", &Quaternion::x)
      .def_readwrite("y", &Quaternion::y)
      .def_readwrite("z", &Quaternion::z)
      .def("norm", &Quaternion::norm)
      .def("normalized", &Quaternion::normalized)
      .def("is_sane", &Quaternion::isSane)
      .def_static("identity", &Quaternion::Identity)
      .def("__repr__", [](const Quaternion& q) {
        return "Quaternion(w=" + std::to_string(q.w) + ", x=" + std::to_string(q.x) +
               ", y=" + std::to_string(q.y) + ", z=" + std::to_string(q.z) + ")";
      });

  py::class_<EulerAnglesDegrees>(m, "EulerAnglesDegrees",
                                 "Roll, pitch and yaw in degrees using the CEVA euler.c "
                                 "reference convention.")
      .def(py::init<double, double, double>(), py::arg("roll") = 0.0, py::arg("pitch") = 0.0,
           py::arg("yaw") = 0.0)
      .def_readwrite("roll", &EulerAnglesDegrees::roll)
      .def_readwrite("pitch", &EulerAnglesDegrees::pitch)
      .def_readwrite("yaw", &EulerAnglesDegrees::yaw)
      .def("radians", &EulerAnglesDegrees::radians)
      .def("__repr__", [](const EulerAnglesDegrees& e) {
        return "EulerAnglesDegrees(roll=" + std::to_string(e.roll) +
               ", pitch=" + std::to_string(e.pitch) + ", yaw=" + std::to_string(e.yaw) + ")";
      });

  py::class_<EulerAngles>(m, "EulerAngles", "Roll, pitch and yaw in radians.")
      .def(py::init<double, double, double>(), py::arg("roll") = 0.0, py::arg("pitch") = 0.0,
           py::arg("yaw") = 0.0)
      .def_readwrite("roll", &EulerAngles::roll)
      .def_readwrite("pitch", &EulerAngles::pitch)
      .def_readwrite("yaw", &EulerAngles::yaw)
      .def("degrees", &EulerAngles::degrees)
      .def("__repr__", [](const EulerAngles& e) {
        return "EulerAngles(roll=" + std::to_string(e.roll) + ", pitch=" +
               std::to_string(e.pitch) + ", yaw=" + std::to_string(e.yaw) + ")";
      });

  /* ------------------------------------------------------------------------ */
  /*  Enums                                                                   */
  /* ------------------------------------------------------------------------ */
  py::enum_<SensorId>(m, "SensorId", "SHTP report identifiers.")
      .value("ACCELEROMETER", SensorId::AccelerometerCalibrated)
      .value("GYROSCOPE", SensorId::GyroscopeCalibrated)
      .value("MAGNETOMETER", SensorId::MagneticFieldCalibrated)
      .value("LINEAR_ACCELERATION", SensorId::LinearAcceleration)
      .value("ROTATION_VECTOR", SensorId::RotationVector)
      .value("GRAVITY", SensorId::Gravity)
      .value("GYROSCOPE_UNCALIBRATED", SensorId::GyroscopeUncalibrated)
      .value("GAME_ROTATION_VECTOR", SensorId::GameRotationVector)
      .value("GEOMAGNETIC_ROTATION_VECTOR", SensorId::GeomagneticRotationVector)
      .value("PRESSURE", SensorId::Pressure)
      .value("AMBIENT_LIGHT", SensorId::AmbientLight)
      .value("HUMIDITY", SensorId::Humidity)
      .value("PROXIMITY", SensorId::Proximity)
      .value("TEMPERATURE", SensorId::Temperature)
      .value("MAGNETOMETER_UNCALIBRATED", SensorId::MagneticFieldUncalibrated)
      .value("TAP_DETECTOR", SensorId::TapDetector)
      .value("STEP_COUNTER", SensorId::StepCounter)
      .value("SIGNIFICANT_MOTION", SensorId::SignificantMotion)
      .value("STABILITY_CLASSIFIER", SensorId::StabilityClassifier)
      .value("ACCELEROMETER_RAW", SensorId::AccelerometerRaw)
      .value("GYROSCOPE_RAW", SensorId::GyroscopeRaw)
      .value("MAGNETOMETER_RAW", SensorId::MagnetometerRaw)
      .value("STEP_DETECTOR", SensorId::StepDetector)
      .value("SHAKE_DETECTOR", SensorId::ShakeDetector)
      .value("FLIP_DETECTOR", SensorId::FlipDetector)
      .value("PICKUP_DETECTOR", SensorId::PickupDetector)
      .value("STABILITY_DETECTOR", SensorId::StabilityDetector)
      .value("PERSONAL_ACTIVITY_CLASSIFIER", SensorId::PersonalActivityClassifier)
      .value("SLEEP_DETECTOR", SensorId::SleepDetector)
      .value("TILT_DETECTOR", SensorId::TiltDetector)
      .value("POCKET_DETECTOR", SensorId::PocketDetector)
      .value("CIRCLE_DETECTOR", SensorId::CircleDetector)
      .value("HEART_RATE_MONITOR", SensorId::HeartRateMonitor)
      .value("ARVR_STABILIZED_ROTATION_VECTOR", SensorId::ArVrStabilizedRotationVector)
      .value("ARVR_STABILIZED_GEOMAGNETIC_VECTOR", SensorId::ArVrStabilizedGeomagneticVector)
      .value("GYRO_INTEGRATED_ROTATION_VECTOR", SensorId::GyroIntegratedRotationVector)
      .value("DEAD_RECKONING_POSE", SensorId::DeadReckoningPose)
      .value("WHEEL_ENCODER", SensorId::WheelEncoder)
      .export_values();

  py::enum_<SensorAccuracy>(m, "SensorAccuracy", "Confidence reported by the motion engine.")
      .value("UNRELIABLE", SensorAccuracy::Unreliable)
      .value("LOW", SensorAccuracy::Low)
      .value("MEDIUM", SensorAccuracy::Medium)
      .value("HIGH", SensorAccuracy::High)
      .export_values();

  py::enum_<StabilityClass>(m, "StabilityClass", "Stability classifier output.")
      .value("UNKNOWN", StabilityClass::Unknown)
      .value("ON_TABLE", StabilityClass::OnTable)
      .value("STATIONARY", StabilityClass::Stationary)
      .value("STABLE", StabilityClass::Stable)
      .value("MOTION", StabilityClass::Motion)
      .export_values();

  py::enum_<ActivityState>(m, "ActivityState", "Personal activity classifier states.")
      .value("UNKNOWN", ActivityState::Unknown)
      .value("IN_VEHICLE", ActivityState::InVehicle)
      .value("ON_BICYCLE", ActivityState::OnBicycle)
      .value("ON_FOOT", ActivityState::OnFoot)
      .value("STILL", ActivityState::Still)
      .value("TILTING", ActivityState::Tilting)
      .value("WALKING", ActivityState::Walking)
      .value("RUNNING", ActivityState::Running)
      .export_values();

  py::enum_<TareBasis>(m, "TareBasis", "Reference frame used by a tare operation.")
      .value("ROTATION_VECTOR", TareBasis::RotationVector)
      .value("GAMING_ROTATION_VECTOR", TareBasis::GamingRotationVector)
      .value("GEOMAGNETIC_ROTATION_VECTOR", TareBasis::GeomagneticRotationVector)
      .export_values();

  py::enum_<OscillatorType>(m, "OscillatorType", "Hub clock source.")
      .value("INTERNAL", OscillatorType::Internal)
      .value("EXTERNAL_CRYSTAL", OscillatorType::ExternalCrystal)
      .value("EXTERNAL_CLOCK", OscillatorType::ExternalClock)
      .export_values();

  py::enum_<CalibrationStatus>(m, "CalibrationStatus", "Outcome of finish_calibration().")
      .value("SUCCESS", CalibrationStatus::Success)
      .value("NO_ZRO", CalibrationStatus::NoZro)
      .value("NO_STATIONARY_DETECTION", CalibrationStatus::NoStationaryDetection)
      .value("ROTATION_OUTSIDE_SPEC", CalibrationStatus::RotationOutsideSpec)
      .value("ZRO_OUTSIDE_SPEC", CalibrationStatus::ZroOutsideSpec)
      .value("ZGO_OUTSIDE_SPEC", CalibrationStatus::ZgoOutsideSpec)
      .value("GYRO_GAIN_OUTSIDE_SPEC", CalibrationStatus::GyroGainOutsideSpec)
      .value("GYRO_PERIOD_OUTSIDE_SPEC", CalibrationStatus::GyroPeriodOutsideSpec)
      .value("GYRO_DROPS_OUTSIDE_SPEC", CalibrationStatus::GyroDropsOutsideSpec)
      .export_values();

  py::enum_<AsyncEventKind>(m, "AsyncEventKind", "Non-sensor hub events.")
      .value("RESET", AsyncEventKind::Reset)
      .value("SHTP_TX_DISCARD", AsyncEventKind::ShtpTxDiscard)
      .value("SHTP_SHORT_FRAGMENT", AsyncEventKind::ShtpShortFragment)
      .value("SHTP_TOO_LARGE_PAYLOADS", AsyncEventKind::ShtpTooLargePayloads)
      .value("SHTP_BAD_RX_CHAN", AsyncEventKind::ShtpBadRxChan)
      .value("SHTP_BAD_TX_CHAN", AsyncEventKind::ShtpBadTxChan)
      .value("SHTP_BAD_FRAGMENT", AsyncEventKind::ShtpBadFragment)
      .value("SHTP_BAD_SEQUENCE", AsyncEventKind::ShtpBadSequence)
      .value("SHTP_INTERRUPTED_PAYLOAD", AsyncEventKind::ShtpInterruptedPayload)
      .value("GET_FEATURE_RESPONSE", AsyncEventKind::GetFeatureResponse)
      .export_values();

  py::class_<AxesMask>(m, "AxesMask", "Bit mask selecting the axes of a tare operation.")
      .def(py::init<unsigned>(), py::arg("bits") = 0u)
      .def_static("all", &AxesMask::all)
      .def_static("axes", &AxesMask::axes, py::arg("x"), py::arg("y"), py::arg("z"))
      .def_readwrite("bits", &AxesMask::bits)
      .def("has_x", &AxesMask::hasX)
      .def("has_y", &AxesMask::hasY)
      .def("has_z", &AxesMask::hasZ)
      .def("empty", &AxesMask::empty)
      .def("__bool__", [](const AxesMask& mask) { return static_cast<bool>(mask); })
      .def("__repr__", [](const AxesMask& mask) {
        return "AxesMask(bits=" + std::to_string(mask.bits) + ")";
      });

  py::class_<TapFlags>(m, "TapFlags", "Flags produced by a tap detector report.")
      .def(py::init<unsigned>(), py::arg("bits") = 0u)
      .def_readwrite("bits", &TapFlags::bits)
      .def("has_x", &TapFlags::hasX)
      .def("has_y", &TapFlags::hasY)
      .def("has_z", &TapFlags::hasZ)
      .def("is_positive_direction", &TapFlags::isPositiveDirection)
      .def("is_double_tap", &TapFlags::isDoubleTap)
      .def("primary_axis", &TapFlags::primaryAxis)
      .def("__str__", [](const TapFlags& t) { return t.toString(); })
      .def("__repr__", [](const TapFlags& t) { return "TapFlags('" + t.toString() + "')"; });

  /* ------------------------------------------------------------------------ */
  /*  Samples                                                                 */
  /* ------------------------------------------------------------------------ */
  py::class_<SampleInfo> sample_info(m, "SampleInfo",
                                     "Provenance shared by every cached sample.");
  sample_info.def_readwrite("sequence", &SampleInfo::sequence)
      .def_readwrite("accuracy", &SampleInfo::accuracy)
      .def_property_readonly("device_timestamp_us", [](const SampleInfo& s) {
        return static_cast<long long>(s.device_timestamp.count());
      })
      .def_property_readonly("host_timestamp_ns", [](const SampleInfo& s) {
        return static_cast<long long>(s.host_timestamp.count());
      });

  py::class_<QuaternionSample, SampleInfo>(m, "QuaternionSample",
                                           "Quaternion plus its accuracy estimate.")
      .def_readwrite("quaternion", &QuaternionSample::quaternion)
      .def_readwrite("accuracy_estimate_rad", &QuaternionSample::accuracy_estimate_rad)
      .def("euler_degrees", &QuaternionSample::eulerDegrees)
      .def("euler_radians", &QuaternionSample::eulerRadians);

  py::class_<Vector3Sample, SampleInfo>(m, "Vector3Sample", "A 3-axis physical quantity.")
      .def_readwrite("value", &Vector3Sample::value);

  py::class_<GyroscopeSample, SampleInfo>(m, "GyroscopeSample",
                                          "Angular rate, optionally with its bias estimate.")
      .def_readwrite("value", &GyroscopeSample::value)
      .def_readwrite("bias", &GyroscopeSample::bias)
      .def_readwrite("has_bias", &GyroscopeSample::has_bias);

  py::class_<RawImuSample, SampleInfo>(m, "RawImuSample",
                                       "ADC-count triad straight from the converter.")
      .def_readwrite("x", &RawImuSample::x)
      .def_readwrite("y", &RawImuSample::y)
      .def_readwrite("z", &RawImuSample::z)
      .def_readwrite("temperature", &RawImuSample::temperature)
      .def_readwrite("device_tick", &RawImuSample::device_tick)
      .def_readwrite("has_temperature", &RawImuSample::has_temperature)
      .def("as_vector", &RawImuSample::asVector);

  py::class_<GyroIntegratedRvSample, SampleInfo>(m, "GyroIntegratedRvSample",
                                                 "1 kHz gyro-integrated rotation vector.")
      .def_readwrite("quaternion", &GyroIntegratedRvSample::quaternion)
      .def_readwrite("angular_velocity", &GyroIntegratedRvSample::angular_velocity);

  py::class_<StepCounterSample, SampleInfo>(m, "StepCounterSample", "Step counter report.")
      .def_readwrite("latency_us", &StepCounterSample::latency_us)
      .def_readwrite("steps", &StepCounterSample::steps);

  py::class_<TapSample, SampleInfo>(m, "TapSample", "Tap detector report.")
      .def_readwrite("flags", &TapSample::flags);

  py::class_<StabilitySample, SampleInfo>(m, "StabilitySample", "Stability classifier report.")
      .def_readwrite("classification", &StabilitySample::classification);

  py::class_<ActivitySample, SampleInfo>(m, "ActivitySample",
                                         "Personal activity classifier report.")
      .def_readwrite("page", &ActivitySample::page)
      .def_readwrite("last_page", &ActivitySample::last_page)
      .def_readwrite("most_likely_state", &ActivitySample::most_likely_state)
      .def_readwrite("confidence", &ActivitySample::confidence);

  py::class_<ScalarSample, SampleInfo>(m, "ScalarSample", "Auxiliary scalar report.")
      .def_readwrite("value", &ScalarSample::value);

  py::class_<SensorEvent> event(m, "SensorEvent",
                                "Fully decoded hub report, as delivered to on_sensor_event.");
  event.def_readwrite("id", &SensorEvent::id)
      .def_readwrite("sequence", &SensorEvent::sequence)
      .def_readwrite("accuracy", &SensorEvent::accuracy)
      .def_readwrite("quaternion", &SensorEvent::quaternion)
      .def_readwrite("accuracy_estimate_rad", &SensorEvent::accuracy_estimate_rad)
      .def_readwrite("vector", &SensorEvent::vector)
      .def_readwrite("bias", &SensorEvent::bias)
      .def_readwrite("has_bias", &SensorEvent::has_bias)
      .def_readwrite("raw", &SensorEvent::raw)
      .def_readwrite("step", &SensorEvent::step)
      .def_readwrite("tap", &SensorEvent::tap)
      .def_readwrite("stability", &SensorEvent::stability)
      .def_readwrite("activity", &SensorEvent::activity)
      .def_readwrite("gyro_integrated", &SensorEvent::gyro_integrated)
      .def_readwrite("scalar", &SensorEvent::scalar)
      .def("as_quaternion", &SensorEvent::asQuaternion)
      .def("as_vector3", &SensorEvent::asVector3)
      .def("as_gyroscope", &SensorEvent::asGyroscope)
      .def_property_readonly("device_timestamp_us", [](const SensorEvent& e) {
        return static_cast<long long>(e.device_timestamp.count());
      })
      .def_property_readonly("host_timestamp_ns", [](const SensorEvent& e) {
        return static_cast<long long>(e.host_timestamp.count());
      })
      .def("__repr__", [](const SensorEvent& e) {
        return std::string("SensorEvent(id=") + toString(e.id) + ", seq=" +
               std::to_string(e.sequence) + ", accuracy=" + toString(e.accuracy) + ")";
      });

  py::class_<AsyncEvent>(m, "AsyncEvent", "Non-sensor event delivered to on_reset.")
      .def_readwrite("kind", &AsyncEvent::kind)
      .def_readwrite("raw_event_id", &AsyncEvent::raw_event_id)
      .def_readwrite("shtp_code", &AsyncEvent::shtp_code)
      .def_readwrite("sensor_id", &AsyncEvent::sensor_id)
      .def("__repr__", [](const AsyncEvent& e) {
        return std::string("AsyncEvent(kind=") + toString(e.kind) + ")";
      });

  /* ------------------------------------------------------------------------ */
  /*  Configuration                                                           */
  /* ------------------------------------------------------------------------ */
  py::class_<SensorConfig>(m, "SensorConfig", "Per-sensor configuration (sh2_SensorConfig_t).")
      .def(py::init<>())
      .def_property("report_interval_us",
                    [](const SensorConfig& c) {
                      return static_cast<int>(c.report_interval.count());
                    },
                    [](SensorConfig& c, int us) { c.report_interval = ReportInterval(us); },
                    "Interval between asynchronous reports in microseconds (0 disables).")
      .def_readwrite("change_sensitivity_enabled", &SensorConfig::change_sensitivity_enabled)
      .def_readwrite("change_sensitivity_relative", &SensorConfig::change_sensitivity_relative)
      .def_readwrite("wakeup_enabled", &SensorConfig::wakeup_enabled)
      .def_readwrite("always_on_enabled", &SensorConfig::always_on_enabled)
      .def_readwrite("sniff_enabled", &SensorConfig::sniff_enabled)
      .def_readwrite("change_sensitivity", &SensorConfig::change_sensitivity)
      .def_readwrite("sensor_specific", &SensorConfig::sensor_specific);

  py::class_<DynamicCalibrationConfig>(m, "DynamicCalibrationConfig",
                                       "Dynamic calibration engine enable mask.")
      .def(py::init<>())
      .def_readwrite("accel", &DynamicCalibrationConfig::accel)
      .def_readwrite("gyro", &DynamicCalibrationConfig::gyro)
      .def_readwrite("mag", &DynamicCalibrationConfig::mag)
      .def_readwrite("planar", &DynamicCalibrationConfig::planar)
      .def_readwrite("on_table", &DynamicCalibrationConfig::on_table)
      .def("to_cal_mask", &DynamicCalibrationConfig::toCalMask)
      .def_static("from_cal_mask", &DynamicCalibrationConfig::fromCalMask);

  py::enum_<SpiReadMode>(m, "SpiReadMode")
      .value("HeaderPeek", SpiReadMode::HeaderPeek)
      .value("FixedWindow", SpiReadMode::FixedWindow);

  py::class_<LinuxSpiHalConfig>(m, "LinuxSpiHalConfig",
                                "Parameters of the spidev + libgpiod transport.")
      .def(py::init<>())
      .def_readwrite("spidev_path", &LinuxSpiHalConfig::spidev_path)
      .def_readwrite("gpio_chip_path", &LinuxSpiHalConfig::gpio_chip_path)
      .def_readwrite("hintn_line_offset", &LinuxSpiHalConfig::hintn_line_offset)
      .def_readwrite("nrst_line_offset", &LinuxSpiHalConfig::nrst_line_offset)
      .def_readwrite("wake_line_offset", &LinuxSpiHalConfig::wake_line_offset)
      .def_readwrite("hintn_line_name", &LinuxSpiHalConfig::hintn_line_name)
      .def_readwrite("nrst_line_name", &LinuxSpiHalConfig::nrst_line_name)
      .def_readwrite("wake_line_name", &LinuxSpiHalConfig::wake_line_name)
      .def_readwrite("max_speed_hz", &LinuxSpiHalConfig::max_speed_hz)
      .def_readwrite("read_mode", &LinuxSpiHalConfig::read_mode)
      .def_readwrite("read_window_bytes", &LinuxSpiHalConfig::read_window_bytes)
      .def_property("io_ready_timeout_ms",
                    [](const LinuxSpiHalConfig& c) { return c.io_ready_timeout.count(); },
                    [](LinuxSpiHalConfig& c, int ms) { c.io_ready_timeout = std::chrono::milliseconds(ms); })
      .def_readwrite("spi_mode", &LinuxSpiHalConfig::spi_mode)
      .def_readwrite("allow_non_mode3", &LinuxSpiHalConfig::allow_non_mode3)
      .def_readwrite("bits_per_word", &LinuxSpiHalConfig::bits_per_word)
      .def_readwrite("lsb_first", &LinuxSpiHalConfig::lsb_first)
      .def_readwrite("gpio_consumer", &LinuxSpiHalConfig::gpio_consumer)
      .def_readwrite("hintn_debounce_us", &LinuxSpiHalConfig::hintn_debounce_us)
      .def_readwrite("control_reset", &LinuxSpiHalConfig::control_reset)
      .def_readwrite("reset_open_drain", &LinuxSpiHalConfig::reset_open_drain)
      .def_readwrite("reset_assert_ms", &LinuxSpiHalConfig::reset_assert_ms)
      .def_readwrite("reset_release_wait_ms", &LinuxSpiHalConfig::reset_release_wait_ms)
      .def_readwrite("idle_sleep_us", &LinuxSpiHalConfig::idle_sleep_us)
      .def_readwrite("write_guard_us", &LinuxSpiHalConfig::write_guard_us)
      .def_readwrite("event_batch_size", &LinuxSpiHalConfig::event_batch_size)
      .def_readwrite("verbose_bring_up", &LinuxSpiHalConfig::verbose_bring_up)
      .def_property("boot_wait_timeout_ms",
                    [](const LinuxSpiHalConfig& c) {
                      return static_cast<int>(c.boot_wait_timeout.count());
                    },
                    [](LinuxSpiHalConfig& c, int ms) {
                      c.boot_wait_timeout = std::chrono::milliseconds(ms);
                    })
      .def_static("jetson_orin_nano", &LinuxSpiHal::defaultConfig,
                  "Documented defaults for the Jetson Orin Nano 40-pin header.")
      .def_static("raspberry_pi", &LinuxSpiHal::raspberryPiConfig,
                  "Defaults for a Raspberry Pi 4/5 SPI0 header.")
      .def("validate", [](const LinuxSpiHalConfig& c) {
        std::string warnings;
        const bool adjusted = c.validate(warnings);
        // validate() reports unusable configurations by throwing, so reaching
        // here means the transport can be opened with these settings.
        return py::make_tuple(true, warnings, adjusted);
      }, "Check every field. Returns (ok, warnings, adjusted): ok is always "
         "True here because an unusable configuration raises ValueError, "
         "warnings names anything the SDK relaxed, and adjusted is True when it "
         "did.");

  /* ------------------------------------------------------------------------ */
  /*  Transports                                                              */
  /* ------------------------------------------------------------------------ */
  py::class_<HalInterface>(m, "HalInterface", "Abstract byte-level SH-2 transport.")
      .def("open", &HalInterface::open, py::call_guard<py::gil_scoped_release>())
      .def("close", &HalInterface::close, py::call_guard<py::gil_scoped_release>())
      .def("is_open", &HalInterface::isOpen)
      .def("get_time_us", &HalInterface::getTimeUs)
      .def("reset", &HalInterface::reset, py::call_guard<py::gil_scoped_release>())
      .def("data_ready", &HalInterface::dataReady)
      .def("name", &HalInterface::name)
      .def("describe", &HalInterface::describe)
      .def("poll",
           [](HalInterface& h, int timeout_ms, unsigned max_messages) {
             return pollResultTuple(without_gil(
                 [&] { return h.poll(std::chrono::milliseconds(timeout_ms), max_messages); }));
           },
           py::arg("timeout_ms") = 5, py::arg("max_messages") = 32u,
           "Wait for up to max_messages HINTN edges. Returns (events, timed_out, elapsed_us).");

  py::class_<LinuxSpiHal, HalInterface>(m, "LinuxSpiHal",
                                        "spidev + libgpiod transport for Jetson and Raspberry Pi.")
      .def(py::init<LinuxSpiHalConfig>(), py::arg("config"),
           "Build a transport from a validated LinuxSpiHalConfig.")
      .def("statistics",
           [](const LinuxSpiHal& h) { return without_gil([&] { return h.statistics(); }); },
           "Transport counters: transfers, bytes, IRQ edges and error totals.")
      .def("reset_statistics", [](LinuxSpiHal& h) { h.resetStatistics(); })
      .def("last_errno", &LinuxSpiHal::lastErrno)
      .def("__repr__", [](const LinuxSpiHal& h) { return "LinuxSpiHal(" + h.describe() + ")"; });

  py::class_<LinuxI2cHalConfig>(m, "LinuxI2cHalConfig", "Experimental I2C-SHTP configuration; HINTN required.")
      .def(py::init<>())
      .def_readwrite("device_path", &LinuxI2cHalConfig::device_path)
      .def_readwrite("address", &LinuxI2cHalConfig::address)
      .def_readwrite("gpio_chip_path", &LinuxI2cHalConfig::gpio_chip_path)
      .def_readwrite("hintn_line_offset", &LinuxI2cHalConfig::hintn_line_offset)
      .def_readwrite("nrst_line_offset", &LinuxI2cHalConfig::nrst_line_offset)
      .def_readwrite("reset_open_drain", &LinuxI2cHalConfig::reset_open_drain)
      .def_readwrite("verbose_bring_up", &LinuxI2cHalConfig::verbose_bring_up)
      .def_property("reset_release_wait_ms",
          [](const LinuxI2cHalConfig& c) { return c.reset_release_wait.count(); },
          [](LinuxI2cHalConfig& c, int ms) { c.reset_release_wait = std::chrono::milliseconds(ms); })
      .def_property("continuation_timeout_ms",
          [](const LinuxI2cHalConfig& c) { return c.continuation_timeout.count(); },
          [](LinuxI2cHalConfig& c, int ms) { c.continuation_timeout = std::chrono::milliseconds(ms); })
      .def("validate", &LinuxI2cHalConfig::validate);

  py::class_<LinuxI2cHal, HalInterface>(m, "LinuxI2cHal", "Raw Linux i2c-dev + HINTN; optional NRST.")
      .def(py::init<LinuxI2cHalConfig>(), py::arg("config"))
      .def("statistics", &LinuxI2cHal::statistics, py::call_guard<py::gil_scoped_release>())
      .def("reset_statistics", &LinuxI2cHal::resetStatistics, py::call_guard<py::gil_scoped_release>())
      .def("last_errno", &LinuxI2cHal::lastErrno);

  py::class_<LinuxUartHalConfig>(m, "LinuxUartHalConfig", "Experimental standard UART-SHTP configuration (not RVC).")
      .def(py::init<>())
      .def_readwrite("device_path", &LinuxUartHalConfig::device_path)
      .def_readwrite("baud_rate", &LinuxUartHalConfig::baud_rate)
      .def_readwrite("inter_byte_delay_us", &LinuxUartHalConfig::inter_byte_delay_us)
      .def_readwrite("max_queued_transfers", &LinuxUartHalConfig::max_queued_transfers)
      .def_readwrite("allow_missing_bsn_timeout", &LinuxUartHalConfig::allow_missing_bsn_timeout)
      .def_readwrite("exclusive", &LinuxUartHalConfig::exclusive)
      .def_readwrite("verbose_bring_up", &LinuxUartHalConfig::verbose_bring_up)
      .def_property("write_timeout_ms",
          [](const LinuxUartHalConfig& c) { return c.write_timeout.count(); },
          [](LinuxUartHalConfig& c, int ms) { c.write_timeout = std::chrono::milliseconds(ms); })
      .def_property("bsn_validity_override_ms",
          [](const LinuxUartHalConfig& c) { return c.bsn_validity_override.count(); },
          [](LinuxUartHalConfig& c, int ms) { c.bsn_validity_override = std::chrono::milliseconds(ms); })
      .def("validate", &LinuxUartHalConfig::validate);

  py::class_<LinuxUartHal, HalInterface>(m, "LinuxUartHal", "Raw tty standard UART-SHTP; external reset only.")
      .def(py::init<LinuxUartHalConfig>(), py::arg("config"))
      .def("statistics", [](LinuxUartHal& h) { return without_gil([&] { return h.statistics(); }); })
      .def("reset_statistics", &LinuxUartHal::resetStatistics, py::call_guard<py::gil_scoped_release>())
      .def("data_ready", [](LinuxUartHal& h) { return without_gil([&] { return h.dataReady(); }); })
      .def("is_open", [](LinuxUartHal& h) { return without_gil([&] { return h.isOpen(); }); })
      .def("describe", [](LinuxUartHal& h) { return without_gil([&] { return h.describe(); }); })
      .def("last_errno", &LinuxUartHal::lastErrno)
      .def("__repr__", [](LinuxUartHal& h) {
        return "LinuxUartHal(" + without_gil([&] { return h.describe(); }) + ")";
      });

  py::class_<MockHal::Config> mock_cfg(m, "MockHalConfig",
                                       "Knobs for the hardware-free transport.");
  mock_cfg.def(py::init<>())
      .def_readwrite("auto_open", &MockHal::Config::auto_open)
      .def_readwrite("advertises", &MockHal::Config::advertises)
      .def_readwrite("emulates_hub", &MockHal::Config::emulates_hub)
      .def_readwrite("clock_step_us", &MockHal::Config::clock_step_us)
      .def_property("transfer_latency_us",
                    [](const MockHal::Config& c) {
                      return static_cast<int>(c.transfer_latency.count());
                    },
                    [](MockHal::Config& c, int us) {
                      c.transfer_latency = std::chrono::microseconds(us);
                    });

  py::class_<MockHal, HalInterface>(m, "MockHal",
                                    "Deterministic transport for hardware-free tests.")
      .def(py::init<>())
      .def(py::init<const MockHal::Config&>(), py::arg("config"),
           "Build a mock transport with explicit behaviour.")
      .def("push_payload",
           [](MockHal& h, const std::vector<std::uint8_t>& payload, std::uint8_t channel) {
             h.pushPayload(payload, channel);
           },
           py::arg("payload"), py::arg("channel") = 3)
      .def("push_transfer",
           [](MockHal& h, const std::vector<std::uint8_t>& raw) { h.pushTransfer(raw); },
           py::arg("raw_transfer"))
      .def("queue_advert", &MockHal::queueAdvert,
           "Queue the EXEC-channel reset-complete advertisement, as a real hub "
           "sends it after power-on or reset.")
      .def("has_advertised", &MockHal::hasAdvertised,
           "True once the mock has sent its reset-complete advertisement.")
      .def("set_hub_emulation", &MockHal::setHubEmulation, py::arg("enabled"),
           "Turn the control-channel emulator on or off at runtime.")
      .def_property_readonly("hub_state",
           [](const MockHal& h) {
             const auto st = h.hubState();
             return py::make_tuple(st.tares, st.dcd_saves, st.tare_axes, st.tare_basis,
                                   st.cal_accel, st.cal_gyro, st.cal_mag);
           },
           "What the emulated hub recorded: (tares, dcd_saves, tare_axes, "
           "tare_basis, cal_accel, cal_gyro, cal_mag).")
      .def("hub_sensor_config", &MockHal::hubSensorConfig, py::arg("sensor_id"),
           "Raw SET_FEATURE bytes the emulated hub accepted for a sensor id.")
      .def("pending_transfers", &MockHal::pendingTransfers)
      .def("written_transfers", &MockHal::writtenTransfers)
      .def("raise_irq", &MockHal::raiseIrq, py::arg("events") = 1u)
      .def("set_data_ready", &MockHal::setDataReady, py::arg("ready"))
      .def("set_next_read_throws", &MockHal::setNextReadThrows, py::arg("enabled"))
      .def("reset_count", &MockHal::resetCount)
      .def("__repr__", [](const MockHal& h) { return "MockHal(" + h.describe() + ")"; });

  /* ------------------------------------------------------------------------ */
  /*  Statistics and identity records                                         */
  /* ------------------------------------------------------------------------ */
  py::class_<Statistics>(m, "Statistics", "Bus-level counters for acceptance testing.")
      .def_readwrite("shtp_transfers_read", &Statistics::shtp_transfers_read)
      .def_readwrite("shtp_bytes_read", &Statistics::shtp_bytes_read)
      .def_readwrite("shtp_transfers_written", &Statistics::shtp_transfers_written)
      .def_readwrite("shtp_bytes_written", &Statistics::shtp_bytes_written)
      .def_readwrite("irq_events", &Statistics::irq_events)
      .def_readwrite("irq_spurious", &Statistics::irq_spurious)
      .def_readwrite("read_errors", &Statistics::read_errors)
      .def_readwrite("write_errors", &Statistics::write_errors)
      .def_readwrite("malformed_headers", &Statistics::malformed_headers)
      .def_readwrite("payload_too_large", &Statistics::payload_too_large)
      .def_readwrite("sensor_events", &Statistics::sensor_events)
      .def_readwrite("service_cycles", &Statistics::service_cycles)
      .def("reset", &Statistics::reset)
      .def("__repr__", [](const Statistics& s) {
        return "Statistics(transfers_read=" + std::to_string(s.shtp_transfers_read) +
               ", bytes_read=" + std::to_string(s.shtp_bytes_read) +
               ", events=" + std::to_string(s.sensor_events) + ")";
      });

  py::class_<SensorCounts>(m, "SensorCounts", "Per-sensor traffic counters.")
      .def_readwrite("offered", &SensorCounts::offered)
      .def_readwrite("accepted", &SensorCounts::accepted)
      .def_readwrite("on", &SensorCounts::on)
      .def_readwrite("attempted", &SensorCounts::attempted);

  py::class_<ErrorRecord>(m, "ErrorRecord", "One hub error record.")
      .def_readwrite("severity", &ErrorRecord::severity)
      .def_readwrite("sequence", &ErrorRecord::sequence)
      .def_readwrite("source", &ErrorRecord::source)
      .def_readwrite("error", &ErrorRecord::error)
      .def_readwrite("module", &ErrorRecord::module)
      .def_readwrite("code", &ErrorRecord::code);

  py::class_<SensorMetadata>(m, "SensorMetadata", "Static capability record for one sensor.")
      .def_readwrite("motion_engine_version", &SensorMetadata::motion_engine_version)
      .def_readwrite("motion_hub_version", &SensorMetadata::motion_hub_version)
      .def_readwrite("sensor_hub_version", &SensorMetadata::sensor_hub_version)
      .def_readwrite("range", &SensorMetadata::range)
      .def_readwrite("resolution", &SensorMetadata::resolution)
      .def_readwrite("min_period_us", &SensorMetadata::min_period_us)
      .def_readwrite("max_period_us", &SensorMetadata::max_period_us)
      .def_readwrite("vendor_id", &SensorMetadata::vendor_id);

  py::class_<ProductIdEntry>(m, "ProductIdEntry", "One firmware product identification record.")
      .def_readwrite("reset_cause", &ProductIdEntry::reset_cause)
      .def_readwrite("version_major", &ProductIdEntry::version_major)
      .def_readwrite("version_minor", &ProductIdEntry::version_minor)
      .def_readwrite("version_patch", &ProductIdEntry::version_patch)
      .def_readwrite("part_number", &ProductIdEntry::part_number)
      .def_readwrite("build_number", &ProductIdEntry::build_number)
      .def("version_string", &ProductIdEntry::versionString);

  py::class_<ProductIds>(m, "ProductIds", "Answer to get_product_ids().")
      .def_readwrite("entries", &ProductIds::entries)
      .def_readonly("num_entries", &ProductIds::num_entries)
      .def("summary", &ProductIds::summary)
      .def("__len__", [](const ProductIds& p) { return static_cast<int>(p.num_entries); })
      .def("__getitem__", [](const ProductIds& p, int i) -> ProductIdEntry {
        if (i < 0 || i >= p.num_entries || static_cast<std::size_t>(i) >= p.entries.size()) {
          throw py::index_error("product id index out of range");
        }
        return p.entries[static_cast<std::size_t>(i)];
      });

  /* ------------------------------------------------------------------------ */
  /*  Bno085 configuration                                                    */
  /* ------------------------------------------------------------------------ */
  py::class_<Bno085::Config> cfg(m, "Bno085Config",
                                 "Startup and runtime policy for Bno085.");
  cfg.def(py::init<>())
      .def_property(
          "sensors",
          [](const Bno085::Config& c) { return configSensors(c.sensors); },
          [](Bno085::Config& c, const std::vector<SensorTuple>& in) { setConfigSensors(c, in); },
          "List of (SensorId, interval_us) pairs enabled during open().")
      .def_property("default_report_interval_us",
                    [](const Bno085::Config& c) {
                      return static_cast<int>(c.default_report_interval.count());
                    },
                    [](Bno085::Config& c, int us) { c.default_report_interval = ReportInterval(us); })
      .def_property("gyro_integrated_rv_interval_us",
                    [](const Bno085::Config& c) {
                      return static_cast<int>(c.gyro_integrated_rv_interval.count());
                    },
                    [](Bno085::Config& c, int us) {
                      c.gyro_integrated_rv_interval = ReportInterval(us);
                    })
      .def_property("service_timeout_ms",
                    [](const Bno085::Config& c) { return static_cast<int>(c.service_timeout.count()); },
                    [](Bno085::Config& c, int ms) {
                      c.service_timeout = std::chrono::milliseconds(ms);
                    })
      .def_property("advert_timeout_ms",
                    [](const Bno085::Config& c) { return static_cast<int>(c.advert_timeout.count()); },
                    [](Bno085::Config& c, int ms) {
                      c.advert_timeout = std::chrono::milliseconds(ms);
                    })
      .def_property("session_lease_timeout_ms",
                    [](const Bno085::Config& c) {
                      return static_cast<int>(c.session_lease_timeout.count());
                    },
                    [](Bno085::Config& c, int ms) {
                      c.session_lease_timeout = std::chrono::milliseconds(ms);
                    })
      .def_property("dynamic_calibration",
                    [](const Bno085::Config& c) { return c.dynamic_calibration; },
                    [](Bno085::Config& c, const std::optional<DynamicCalibrationConfig>& v) {
                      c.dynamic_calibration = v;
                    })
      .def_property("system_orientation",
                    [](const Bno085::Config& c) { return c.system_orientation; },
                    [](Bno085::Config& c, const std::optional<Quaternion>& v) {
                      c.system_orientation = v;
                    })
      .def_readwrite("enable_default_stream_set", &Bno085::Config::enable_default_stream_set)
      .def_readwrite("use_internal_service_thread", &Bno085::Config::use_internal_service_thread)
      .def_readwrite("auto_start_service_thread", &Bno085::Config::auto_start_service_thread)
      .def_readwrite("max_messages_per_service", &Bno085::Config::max_messages_per_service)
      .def_readwrite("hardware_reset_on_open", &Bno085::Config::hardware_reset_on_open)
      .def_readwrite("read_product_ids_on_open", &Bno085::Config::read_product_ids_on_open)
      .def_readwrite("reset_recovery_on_open", &Bno085::Config::reset_recovery_on_open)
      .def_readwrite("throw_on_sh2_error", &Bno085::Config::throw_on_sh2_error)
      .def_readwrite("require_advert_before_commands",
                     &Bno085::Config::require_advert_before_commands)
      .def_readwrite("cache_reports", &Bno085::Config::cache_reports)
      .def_readwrite("name", &Bno085::Config::name);

  py::enum_<Bno085::Config::SessionPolicy>(cfg, "SessionPolicy",
                                           "Behaviour when another device owns the CEVA session.")
      .value("FAIL_FAST", Bno085::Config::SessionPolicy::FailFast)
      .value("WAIT_UNTIL_RELEASED", Bno085::Config::SessionPolicy::WaitUntilReleased)
      .export_values();
  cfg.def_readwrite("session_policy", &Bno085::Config::session_policy);
  m.attr("SessionPolicy") = cfg.attr("SessionPolicy");

  /* ------------------------------------------------------------------------ */
  /*  Bno085                                                                  */
  /* ------------------------------------------------------------------------ */
  py::class_<Bno085, PythonDevice> device(m, "Bno085", "Thread-safe driver for one BNO08x sensor hub.");
  device
      // -- lifecycle -------------------------------------------------------
      .def(py::init([](Bno085::Config c) { return PythonDevice(track(new Bno085(std::move(c)))); }), py::arg("config"),
           "Create a device on the default Linux SPI bus.")
      .def(py::init([](Bno085::Config c, const LinuxSpiHalConfig& spi) {
        return PythonDevice(track(new Bno085(std::move(c), spi)));
      }), py::arg("config"),
           py::arg("spi_config"), "Create a device on a caller-configured SPI/GPIO bus.")
      .def_property_readonly(
          "transport",
          [](Bno085& self) -> HalInterface* { return self.transport(); },
          py::return_value_policy::reference_internal,
          "The transport this device drives. Owned by the device; useful for "
          "bus counters and for injecting traffic into a MockHal.")
      .def("open", &Bno085::open, py::call_guard<py::gil_scoped_release>(),
           "Open the transport, reset the hub, complete the SHTP handshake and start "
           "the configured streams.")
      .def("close", &closePythonDevice,
           "Stop the service thread, close the SHTP session and release the GPIO/SPI "
           "descriptors. Idempotent.")
      .def("is_open", &Bno085::isOpen)
      .def_property_readonly("name", &Bno085::name)
      .def("config", &Bno085::config)
      .def("statistics",
           [](const Bno085& self) { return without_gil([&] { return self.statistics(); }); },
           "Combined bus and driver counters.")
      .def("reset_statistics", &Bno085::resetStatistics)

      // -- streaming control ----------------------------------------------
      .def(
          "enable_sensor",
          [](Bno085& self, SensorId id, int interval_us) {
            self.enableSensor(id, ReportInterval(interval_us));
          },
          py::arg("sensor"), py::arg("interval_us") = 10000,
          py::call_guard<py::gil_scoped_release>(),
          "Enable a report at the given interval in microseconds (0 disables it).")
      .def("disable_sensor", &Bno085::disableSensor, py::arg("sensor"),
           py::call_guard<py::gil_scoped_release>())
      .def("configure_sensors",
           [](Bno085& self, const std::vector<SensorTuple>& sensors) {
             std::vector<SensorPair> pairs;
             pairs.reserve(sensors.size());
             for (const auto& s : sensors) {
               pairs.emplace_back(std::get<0>(s), ReportInterval(std::get<1>(s)));
             }
             self.configureSensors(pairs);
           },
           py::arg("sensors"), py::call_guard<py::gil_scoped_release>(),
           "Enable/disable several sensors in one call.")
      .def("set_sensor_config", &Bno085::setSensorConfig, py::arg("sensor"), py::arg("config"),
           py::call_guard<py::gil_scoped_release>())
      .def("get_sensor_config",
           [](const Bno085& self, SensorId id) {
             return without_gil([&] { return self.getSensorConfig(id); });
           },
           py::arg("sensor"), "Read one sensor's configuration from the hub.")
      .def("report_interval",
           [](const Bno085& self, SensorId id) {
             return without_gil(
                 [&] { return static_cast<int>(self.reportInterval(id).count()); });
           },
           py::arg("sensor"), "The report interval the hub last acknowledged [us].")
      .def("flush", &Bno085::flush, py::arg("sensor"), py::call_guard<py::gil_scoped_release>())
      .def("disable_all_sensors", &Bno085::disableAllSensors,
           py::call_guard<py::gil_scoped_release>())
      .def("enabled_sensors", &Bno085::enabledSensors)
      .def("has_fresh_data",
           [](const Bno085& self, SensorId id, long long max_age_us) {
             return self.hasFreshData(id, Microseconds(max_age_us));
           },
           py::arg("sensor"), py::arg("max_age_us"),
           "True when the sensor produced a report within max_age_us microseconds.")

      // -- cached getters --------------------------------------------------
      .def("get_quaternion",
           static_cast<std::optional<QuaternionSample> (Bno085::*)() const>(&Bno085::quaternion),
           "Best available attitude quaternion, or None when nothing was received.")
      .def("get_euler",
           static_cast<std::optional<EulerAnglesDegrees> (Bno085::*)() const>(&Bno085::euler),
           "Roll/pitch/yaw in degrees derived from the freshest quaternion.")
      .def("get_euler_radians", &Bno085::eulerRadians,
           "Roll/pitch/yaw in radians derived from the freshest quaternion.")
      .def("get_rotation_vector", &Bno085::rotationVector)
      .def("get_game_rotation_vector", &Bno085::gameRotationVector)
      .def("get_geomagnetic_rotation_vector", &Bno085::geomagneticRotationVector)
      .def("get_arvr_stabilized_rotation_vector", &Bno085::arVrStabilizedRotationVector)
      .def("get_arvr_stabilized_geomagnetic_vector", &Bno085::arVrStabilizedGeomagneticVector)
      .def("get_gyro_integrated_rotation_vector", &Bno085::gyroIntegratedRotationVector)
      .def("get_accelerometer", &Bno085::accelerometer)
      .def("get_accelerometer_raw", &Bno085::rawAccelerometer)
      .def("get_gyroscope", &Bno085::gyroscope)
      .def("get_gyroscope_uncalibrated", &Bno085::uncalibratedGyroscope)
      .def("get_gyroscope_raw", &Bno085::rawGyroscope)
      .def("get_magnetometer", &Bno085::magnetometer)
      .def("get_magnetometer_uncalibrated", &Bno085::uncalibratedMagnetometer)
      .def("get_magnetometer_raw", &Bno085::rawMagnetometer)
      .def("get_linear_acceleration", &Bno085::linearAcceleration)
      .def("get_gravity", &Bno085::gravity)
      .def("get_step_counter", &Bno085::stepCounter)
      .def("get_tap", &Bno085::tapDetector)
      .def("get_stability", &Bno085::stabilityClassifier)
      .def("get_personal_activity", &Bno085::personalActivity)
      .def("get_pressure", &Bno085::pressure)
      .def("get_temperature", &Bno085::temperature)
      .def("get_ambient_light", &Bno085::ambientLight)
      .def("get_humidity", &Bno085::humidity)
      .def("get_proximity", &Bno085::proximity)
      .def("get_last_event", &Bno085::lastEvent, py::arg("sensor"))

      // -- callbacks -------------------------------------------------------
      .def(
          "set_on_sensor_event",
          [](Bno085& self, py::object fn) {
            if (!fn.is_none() && !PyCallable_Check(fn.ptr())) throw py::type_error("callback must be callable or None");
            g_sensor_callbacks.eraseOwner(&self);
            if (fn.is_none()) {
              self.clearOnSensorEvent();
              return -1;
            }
            const int id = g_sensor_callbacks.store(&self, fn.cast<py::function>());
            self.setOnSensorEvent([id](const SensorEvent& e) {
              py::gil_scoped_acquire gil;
              g_sensor_callbacks.call(id, e);
            });
            return id;
          },
          py::arg("callback"),
          "Register a callable invoked for every decoded report. Returns an id "
          "usable with clear_callback(). Runs on the SDK service thread with the "
          "GIL acquired.")
      .def(
          "set_on_reset",
          [](Bno085& self, py::object fn) {
            if (!fn.is_none() && !PyCallable_Check(fn.ptr())) throw py::type_error("callback must be callable or None");
            g_async_callbacks.eraseOwner(&self);
            if (fn.is_none()) {
              self.clearOnReset();
              return -1;
            }
            const int id = g_async_callbacks.store(&self, fn.cast<py::function>());
            self.setOnReset([id](const AsyncEvent& e) {
              py::gil_scoped_acquire gil;
              g_async_callbacks.call(id, e);
            });
            return id;
          },
          py::arg("callback"), "Register a callable for hub reset and SHTP events.")
      .def(
          "clear_callback",
          [](Bno085& self, int id) {
            bool erased = false;
            if (g_sensor_callbacks.erase(&self, id)) {
              self.clearOnSensorEvent();
              erased = true;
            }
            if (g_async_callbacks.erase(&self, id)) {
              self.clearOnReset();
              erased = true;
            }
            return erased;
          },
          py::arg("id"), "Remove a callback registered with set_on_*().")
      .def("has_observers", &Bno085::hasObservers)

      // -- calibration, tare and the flash record system -------------------
      .def(
          "set_tare_now",
          [](Bno085& self, const AxesMask& axes, TareBasis basis) {
            self.setTareNow(axes, basis);
          },
          py::arg("axes") = AxesMask::all(), py::arg("basis") = TareBasis::RotationVector,
          py::call_guard<py::gil_scoped_release>(),
          "sh2_setTareNow(): rotate the world frame so the current pose becomes the origin.")
      .def("clear_tare", &Bno085::clearTare, py::call_guard<py::gil_scoped_release>())
      .def("persist_tare", &Bno085::persistTare, py::call_guard<py::gil_scoped_release>())
      .def("set_reorientation", &Bno085::setReorientation, py::arg("orientation"),
           py::call_guard<py::gil_scoped_release>())
      .def(
          "set_dynamic_calibration",
          [](Bno085& self, bool accel, bool gyro, bool mag) {
            self.setDynamicCalibration(accel, gyro, mag);
          },
          py::arg("accel"), py::arg("gyro"), py::arg("mag"),
          py::call_guard<py::gil_scoped_release>(),
          "Enable or disable the dynamic calibration engine per sensor.")
      .def(
          "configure_dynamic_calibration",
          [](Bno085& self, const DynamicCalibrationConfig& c) {
            self.setDynamicCalibration(c);
          },
          py::arg("config"), py::call_guard<py::gil_scoped_release>(),
          "Full calibration mask including planar, on-table and zero-gyro control.")
      .def("dynamic_calibration",
           [](const Bno085& self) {
             return without_gil([&] { return self.dynamicCalibration(); });
           },
           "Read back the active dynamic-calibration mask (sh2_getCalConfig).")
      .def("save_dcd_now", &Bno085::saveDcdNow, py::call_guard<py::gil_scoped_release>())
      .def("set_dcd_auto_save", &Bno085::setDcdAutoSave, py::arg("enabled"),
           py::call_guard<py::gil_scoped_release>())
      .def("clear_dcd_and_reset", &Bno085::clearDcdAndReset,
           py::call_guard<py::gil_scoped_release>())
      .def(
          "start_calibration",
          [](Bno085& self, int interval_us) {
            self.startCalibration(ReportInterval(interval_us));
          },
          py::arg("interval_us"), py::call_guard<py::gil_scoped_release>())
      .def("finish_calibration",
           [](Bno085& self) { return without_gil([&] { return self.finishCalibration(); }); },
           "End the hub-side simple self-calibration and report its status.")
      .def("set_sensor_orientation", &Bno085::setSensorOrientation, py::arg("orientation"),
           py::call_guard<py::gil_scoped_release>(),
           "Write the persistent mounting orientation to FRS 0x2d3e and reboot the hub.")
      .def("get_sensor_orientation",
           [](const Bno085& self) {
             return without_gil([&] { return self.sensorOrientation(); });
           },
           "Decode FRS 0x2d3e into a mounting quaternion, or None when unset.")
      .def("read_frs",
           [](const Bno085& self, int record_id) {
             return without_gil([&] { return self.readFrs(static_cast<std::uint16_t>(record_id)); });
           },
           py::arg("record_id"), "Read a flash record as a list of 32-bit words.")
      .def("write_frs", &Bno085::writeFrs, py::arg("record_id"), py::arg("words"),
           py::call_guard<py::gil_scoped_release>())
      .def("delete_frs", &Bno085::deleteFrs, py::arg("record_id"),
           py::call_guard<py::gil_scoped_release>())

      // -- identity and diagnostics ---------------------------------------
      .def("get_product_ids",
           [](Bno085& self) { return without_gil([&] { return self.getProductIds(); }); },
           "Firmware version, part number and build records (sh2_getProdIds).")
      .def("cached_product_ids", &Bno085::cachedProductIds)
      .def("oscillator_type",
           [](const Bno085& self) { return without_gil([&] { return self.oscillatorType(); }); },
           "Which clock the hub is running on.")
      .def("get_counts",
           [](const Bno085& self, SensorId id) {
             return without_gil([&] { return self.getCounts(id); });
           },
           py::arg("sensor"), "Hub-side traffic counters for one sensor.")
      .def("clear_counts", &Bno085::clearCounts, py::arg("sensor"),
           py::call_guard<py::gil_scoped_release>())
      .def("get_errors",
           [](const Bno085& self, int severity) {
             return without_gil([&] { return self.getErrors(static_cast<std::uint8_t>(severity)); });
           },
           py::arg("severity") = 0, "Error records at or above the given severity.")
      .def("get_metadata",
           [](const Bno085& self, SensorId id) {
             return without_gil([&] { return self.getMetadata(id); });
           },
           py::arg("sensor"), "Static capability record (ranges, resolution, vendor id).")

      // -- hub control -----------------------------------------------------
      .def("reinitialize", &Bno085::reinitialize, py::call_guard<py::gil_scoped_release>())
      .def("dev_reset", &Bno085::devReset, py::call_guard<py::gil_scoped_release>())
      .def("dev_on", &Bno085::devOn, py::call_guard<py::gil_scoped_release>())
      .def("dev_sleep", &Bno085::devSleep, py::call_guard<py::gil_scoped_release>())
      .def(
          "service",
          [](Bno085& self, int timeout_ms) {
            return pollResultTuple(without_gil(
                [&] { return self.service(std::chrono::milliseconds(timeout_ms)); }));
          },
          py::arg("timeout_ms") = 5,
          "Drive the hub from this thread. Returns (events, timed_out, elapsed_us).")
      .def(
          "pump_for",
          [](Bno085& self, int duration_ms) {
            return without_gil(
                [&] { return self.pumpFor(std::chrono::milliseconds(duration_ms)); });
          },
          py::arg("duration_ms"),
          "Pump the transport for the given duration and return the number of events.")
      .def(
          "__enter__",
          [](Bno085& self) {
            without_gil([&] { self.open(); });
            return &self;
          },
          py::return_value_policy::reference)
      .def(
          "__exit__",
          [](Bno085& self, py::handle, py::handle, py::handle) {
            closePythonDevice(self);
            return false;
          },
          "Context manager: `with Bno085(...) as dev:` opens and reliably closes.");

  /* ------------------------------------------------------------------------ */
  /*  Module level functions                                                  */
  /* ------------------------------------------------------------------------ */
  m.def(
      "quaternion_to_euler",
      [](const Quaternion& q, bool radians) -> py::object {
        return radians ? py::cast(toEulerRadians(q)) : py::cast(toEulerDegrees(q));
      },
      py::arg("q"), py::arg("radians") = false,
      "Convert a quaternion to roll/pitch/yaw in the aerospace intrinsic-ZYX "
      "convention: roll about +X, pitch about +Y, yaw about +Z, positive "
      "counter-clockwise looking down the positive axis. This is the convention "
      "robotics stacks and visualisers expect; pass radians=True for radians "
      "instead of degrees. The hub's own (differently named, negated-yaw) "
      "convention is available as hub_quaternion_to_euler().");
  m.def(
      "hub_quaternion_to_euler",
      [](const Quaternion& q, bool radians) -> py::object {
        return radians ? py::cast(hubEulerRadians(q)) : py::cast(hubEulerDegrees(q));
      },
      py::arg("q"), py::arg("radians") = false,
      "Convert a quaternion with CEVA's euler.c helpers, verbatim. Its q_to_pitch "
      "carries the rotation we call roll, its q_to_roll carries pitch, and its "
      "q_to_yaw is a compass bearing (negated heading). Compare against "
      "vendor tooling; use quaternion_to_euler() in application code.");
  m.def("quaternion_to_euler_radians", [](const Quaternion& q) { return toEulerRadians(q); },
        py::arg("q"), "Convert a quaternion to roll/pitch/yaw in radians.");
  m.def("euler_to_quaternion",
        [](double roll_deg, double pitch_deg, double yaw_deg) {
          EulerAngles eu;
          eu.roll = roll_deg * EulerAngles::kDegToRad;
          eu.pitch = pitch_deg * EulerAngles::kDegToRad;
          eu.yaw = yaw_deg * EulerAngles::kDegToRad;
          return quaternionFromEuler(eu);
        },
        py::arg("roll_deg"), py::arg("pitch_deg"), py::arg("yaw_deg"),
        "Build a unit quaternion from roll/pitch/yaw in degrees.");

  m.def("sensor_id_from_raw", &sensorIdFromRaw, py::arg("raw"),
        "Map a raw SHTP report byte to a SensorId.");
  m.def("sensor_id_to_raw", [](SensorId id) { return static_cast<int>(toRaw(id)); },
        py::arg("sensor"), "Map a SensorId back to its on-the-wire byte.");
  m.def("sensor_name", [](SensorId id) { return std::string(toString(id)); }, py::arg("sensor"));
  m.def("is_quaternion_report", &isQuaternionReport, py::arg("sensor"));
  m.def("is_vector_report", &isVectorReport, py::arg("sensor"));
  m.def("is_event_report", &isEventReport, py::arg("sensor"));

  m.def(
      "open_device",
      [](const LinuxSpiHalConfig& spi, const Bno085::Config& config) {
        Bno085* dev = new Bno085(config, spi);
        try {
          without_gil([&] { dev->open(); });
        } catch (...) {
          delete dev;
          throw;
        }
        return PythonDevice(track(dev));
      },
      py::arg("spi_config"), py::arg("config") = Bno085::Config(),
      "Factory that builds the transport, opens the device and returns it ready "
      "to stream. Raises OSError on a transport failure and RuntimeError when "
      "the hub refuses the handshake.");

  m.def(
      "create_mock_device",
      [](const Bno085::Config& config, const std::optional<MockHal::Config>& mc) {
        auto hal = mc.has_value() ? std::make_unique<MockHal>(*mc)
                                  : std::make_unique<MockHal>();
        return PythonDevice(track(new Bno085(std::move(hal), config)));
      },
      py::arg("config") = Bno085::Config(), py::arg("transport_config") = std::nullopt,
      py::return_value_policy::take_ownership,
      "Build a device whose transport is a MockHal. Combined with "
      "device.transport() this drives the whole SDK without hardware.");

  m.def(
      "create_device",
      [](const LinuxSpiHalConfig& spi, const Bno085::Config& config) {
        return PythonDevice(track(new Bno085(config, spi)));
      },
      py::arg("spi_config"), py::arg("config") = Bno085::Config(),
      py::return_value_policy::take_ownership,
      "Build the transport and the device in one call (does not open them).");

  m.def("create_i2c_device", [](const LinuxI2cHalConfig& i2c, const Bno085::Config& config) {
    i2c.validate();
    if (i2c.nrst_line_offset < 0 && (config.hardware_reset_on_open || config.reset_recovery_on_open))
      throw std::invalid_argument("I2C external reset requires both reset flags false, or configure nrst_line_offset");
    return PythonDevice(track(new Bno085(std::make_unique<LinuxI2cHal>(i2c), config)));
  }, py::arg("i2c_config"), py::arg("config"), "Construct an I2C-SHTP device (does not open it).");

  m.def("create_uart_device", [](const LinuxUartHalConfig& uart, const Bno085::Config& config) {
    if (config.hardware_reset_on_open || config.reset_recovery_on_open)
      throw std::invalid_argument("UART foundation requires hardware_reset_on_open=false and reset_recovery_on_open=false (external reset only)");
    return PythonDevice(track(new Bno085(std::make_unique<LinuxUartHal>(uart), config)));
  }, py::arg("uart_config"), py::arg("config"),
     "Construct an external-reset UART-SHTP device; pre-open transport before resetting the hub.");

  m.def("session_state", []() {
    Sh2Session& s = Sh2Session::instance();
    return py::make_tuple(s.registeredDeviceCount(), s.openDeviceCount(), s.activeDeviceName());
  }, "Snapshot of the process-wide CEVA SH-2 session as "
     "(registered, opened, active_device_name): 'registered' counts live Bno085 "
     "objects, 'opened' counts those that hold the single SHTP instance. Idle is "
     "(0, 0, '') and a fully released device leaves (0, 0, '').");

  m.def("clear_callbacks", &clearAllCallbacks);
  m.def("library_version", []() { return std::string(BNO08X_VERSION_STRING); });
  m.def("sh2_driver_version", []() { return std::string(BNO08X_SH2_VERSION); });

  /// Callbacks live in the C++ registry; make sure the interpreter releases them
  /// before it shuts down, otherwise refcounting would run without the GIL.
  py::module_::import("atexit").attr("register")(py::cpp_function(&clearAllCallbacks));
}
