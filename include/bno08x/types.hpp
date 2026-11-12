/*
 * bno08x/types.hpp - Plain data types exchanged with the BNO08x (CEVA SH-2)
 * sensor hub through the SDK.
 *
 * Everything in this header is POD-friendly and copyable: no virtual functions,
 * no locks, no owning resources.  That is deliberate - these structures cross
 * thread and language (pybind11) boundaries, so they must be trivially
 * memcpy-able and free of lifetime traps.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_TYPES_HPP
#define BNO08X_TYPES_HPP

#include <bno08x/export.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <stdexcept>
#include <string>

namespace bno08x {

/* -------------------------------------------------------------------------- */
/*  Unit aliases - documentation aids, not distinct types                      */
/* -------------------------------------------------------------------------- */

/// Duration expressed in microseconds; the native time unit of the SH-2 bus.
using Microseconds = std::chrono::microseconds;
/// Duration expressed in nanoseconds (host-side monotonic timestamps).
using Nanoseconds = std::chrono::nanoseconds;
/// Report interval in microseconds, as accepted by sh2_setSensorConfig().
using ReportInterval = std::chrono::microseconds;

static constexpr ReportInterval kDisabledSensor{0};
/// Gyro-Integrated Rotation Vector can run at up to 1 kHz on the SH-2.
static constexpr ReportInterval kMaxReportInterval{1};
static constexpr ReportInterval kDefaultReportInterval{10000};  ///< 100 Hz

/* -------------------------------------------------------------------------- */
/*  Geometry primitives                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief A 3-component vector in sensor-frame coordinates.
 *
 * Units are sensor-specific and documented per accessor:
 *   - accelerometer / linear acceleration / gravity : g
 *   - calibrated gyroscope                          : rad/s
 *   - calibrated magnetometer                       : uT
 *   - raw (ADC-count) reports                       : ADC counts
 */
struct BNO08X_API Vector3 {
  double x{0.0};  ///< [m/s^2], [rad/s] or [uT] depending on the report
  double y{0.0};  ///< [m/s^2], [rad/s] or [uT] depending on the report
  double z{0.0};  ///< [m/s^2], [rad/s] or [uT] depending on the report

  constexpr Vector3() noexcept = default;
  constexpr Vector3(double x_, double y_, double z_) noexcept
      : x(x_), y(y_), z(z_) {}

  /// Euclidean norm (length) of the vector.
  double norm() const noexcept { return std::sqrt(x * x + y * y + z * z); }

  /// Squared norm - use this when comparing against a threshold.
  constexpr double squaredNorm() const noexcept { return x * x + y * y + z * z; }

  /// Unit-length copy; returns a zero vector when the input is degenerate.
  Vector3 normalized() const noexcept {
    const double n = norm();
    if (n < 1e-12) return {};
    return {x / n, y / n, z / n};
  }

  constexpr Vector3 operator-() const noexcept { return {-x, -y, -z}; }

  constexpr Vector3 operator+(const Vector3& o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
  constexpr Vector3 operator-(const Vector3& o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
  constexpr Vector3 operator*(double s) const noexcept { return {x * s, y * s, z * s}; }

  /// True when every component is finite and within a sane engineering range.
  bool isSane() const noexcept {
    const auto in_range = [](double v) {
      return std::isfinite(v) && (std::abs(v) < 1.0e9);
    };
    return in_range(x) && in_range(y) && in_range(z);
  }
};

inline bool operator==(const Vector3& a, const Vector3& b) noexcept {
  return a.x == b.x && a.y == b.y && a.z == b.z;
}
inline bool operator!=(const Vector3& a, const Vector3& b) noexcept { return !(a == b); }

/**
 * @brief Unit quaternion, component-ordered (w, x, y, z).
 *
 * CEVA names the components @c real, @c i, @c j, @c k.  The mapping is:
 * @code
 *   w = real   x = i   y = j   z = k
 * @endcode
 * This struct always uses the conventional w-first ordering, which is what
 * ROS 2, Eigen and most camera/robotics stacks expect.
 */
struct BNO08X_API Quaternion {
  double w{1.0};  ///< real component
  double x{0.0};  ///< i component
  double y{0.0};  ///< j component
  double z{0.0};  ///< k component

  constexpr Quaternion() noexcept = default;
  constexpr Quaternion(double w_, double x_, double y_, double z_) noexcept
      : w(w_), x(x_), y(y_), z(z_) {}

  /// Build from CEVA's (real, i, j, k) ordering.
  static constexpr Quaternion fromIJKR(double real, double i, double j, double k) noexcept {
    return Quaternion{real, i, j, k};
  }

  double norm() const noexcept { return std::sqrt(w * w + x * x + y * y + z * z); }

  /// Unit-length copy; identity is returned for a degenerate input.
  Quaternion normalized() const noexcept {
    const double n = norm();
    if (n < 1e-12) return Quaternion::Identity();
    return {w / n, x / n, y / n, z / n};
  }

  static constexpr Quaternion Identity() noexcept { return Quaternion{1.0, 0.0, 0.0, 0.0}; }

  /// Hamilton product a * b (this * rhs).
  Quaternion operator*(const Quaternion& b) const noexcept {
    return {
        w * b.w - x * b.x - y * b.y - z * b.z,
        w * b.x + x * b.w + y * b.z - z * b.y,
        w * b.y - x * b.z + y * b.w + z * b.x,
        w * b.z + x * b.y - y * b.x + z * b.w};
  }

  double dot(const Quaternion& o) const noexcept {
    return w * o.w + x * o.x + y * o.y + z * o.z;
  }

  bool isSane() const noexcept {
    const auto ok = [](double v) { return std::isfinite(v) && (std::abs(v) <= 2.0); };
    return ok(w) && ok(x) && ok(y) && ok(z);
  }
};

inline bool operator==(const Quaternion& a, const Quaternion& b) noexcept {
  return a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z;
}
inline bool operator!=(const Quaternion& a, const Quaternion& b) noexcept { return !(a == b); }

struct BNO08X_API EulerAnglesDegrees;  ///< defined below; returned by degrees()

/**
 * @brief Euler angles in radians, aerospace ZYX (yaw-pitch-roll) convention.
 *
 * roll is the rotation about +X, pitch about +Y and yaw about +Z, all applied
 * in the order yaw then pitch then roll (intrinsic ZYX), which is what robotics
 * stacks and most visualisation tools mean by "rpy".  @ref toEulerRadians is
 * implemented directly for that reason; @ref hubEulerRadians returns the
 * vendor @c euler.c convention instead, where the three names are shuffled and
 * yaw is a compass bearing (negated).
 */
struct BNO08X_API EulerAngles {
  static constexpr double kPi = 3.14159265358979323846;
  static constexpr double kRadToDeg = 180.0 / kPi;
  static constexpr double kDegToRad = 1.0 / kRadToDeg;

  double roll{0.0};    ///< rotation about X [rad]
  double pitch{0.0};   ///< rotation about Y [rad]
  double yaw{0.0};     ///< rotation about Z [rad]

  constexpr EulerAngles() noexcept = default;
  constexpr EulerAngles(double roll_, double pitch_, double yaw_) noexcept
      : roll(roll_), pitch(pitch_), yaw(yaw_) {}

  EulerAnglesDegrees degrees() const noexcept;

  /// Wrap an angle into (-pi, pi].
  static double normalizeAngle(double rad) noexcept {
    double a = std::fmod(rad + kPi, 2.0 * kPi);
    if (a < 0.0) a += 2.0 * kPi;
    return a - kPi;
  }
};

/**
 * @brief The same Euler triple expressed in degrees.
 */
struct BNO08X_API EulerAnglesDegrees {
  double roll{0.0};    ///< [deg]
  double pitch{0.0};   ///< [deg]
  double yaw{0.0};     ///< [deg]

  constexpr EulerAnglesDegrees() noexcept = default;
  constexpr EulerAnglesDegrees(double r, double p, double y) noexcept
      : roll(r), pitch(p), yaw(y) {}

  EulerAngles radians() const noexcept {
    return {roll * EulerAngles::kDegToRad, pitch * EulerAngles::kDegToRad,
            yaw * EulerAngles::kDegToRad};
  }
};

inline EulerAnglesDegrees EulerAngles::degrees() const noexcept {
  return {roll * kRadToDeg, pitch * kRadToDeg, yaw * kRadToDeg};
}

/* -------------------------------------------------------------------------- */
/*  SH-2 sensor identifiers                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief Every report the SH-2 sensor hub can produce.
 *
 * The numeric value is the on-the-wire SHTP report id, identical to the
 * @c sh2_SensorId_t enum published by the CEVA driver.
 */
enum class SensorId : std::uint8_t {
  AccelerometerCalibrated = 0x01,            ///< @c SH2_ACCELEROMETER            [m/s^2]
  GyroscopeCalibrated = 0x02,                ///< @c SH2_GYROSCOPE_CALIBRATED     [rad/s]
  MagneticFieldCalibrated = 0x03,            ///< @c SH2_MAGNETIC_FIELD_CALIBRATED [uT]
  LinearAcceleration = 0x04,                 ///< @c SH2_LINEAR_ACCELERATION      [m/s^2]
  RotationVector = 0x05,                     ///< @c SH2_ROTATION_VECTOR
  Gravity = 0x06,                            ///< @c SH2_GRAVITY                  [m/s^2]
  GyroscopeUncalibrated = 0x07,              ///< @c SH2_GYROSCOPE_UNCALIBRATED   [rad/s]
  GameRotationVector = 0x08,                 ///< @c SH2_GAME_ROTATION_VECTOR
  GeomagneticRotationVector = 0x09,          ///< @c SH2_GEOMAGNETIC_ROTATION_VECTOR
  Pressure = 0x0a,                           ///< @c SH2_PRESSURE                 [hPa]
  AmbientLight = 0x0b,                       ///< @c SH2_AMBIENT_LIGHT            [lux]
  Humidity = 0x0c,                           ///< @c SH2_HUMIDITY                 [%RH]
  Proximity = 0x0d,                          ///< @c SH2_PROXIMITY                [cm]
  Temperature = 0x0e,                        ///< @c SH2_TEMPERATURE              [C]
  MagneticFieldUncalibrated = 0x0f,          ///< @c SH2_MAGNETIC_FIELD_UNCALIBRATED [uT]
  TapDetector = 0x10,                        ///< @c SH2_TAP_DETECTOR
  StepCounter = 0x11,                        ///< @c SH2_STEP_COUNTER
  SignificantMotion = 0x12,                  ///< @c SH2_SIGNIFICANT_MOTION
  StabilityClassifier = 0x13,                ///< @c SH2_STABILITY_CLASSIFIER
  AccelerometerRaw = 0x14,                   ///< @c SH2_RAW_ACCELEROMETER        [ADC counts]
  GyroscopeRaw = 0x15,                       ///< @c SH2_RAW_GYROSCOPE            [ADC counts]
  MagnetometerRaw = 0x16,                    ///< @c SH2_RAW_MAGNETOMETER          [ADC counts]
  Reserved17 = 0x17,                         ///< @c SH2_RESERVED
  StepDetector = 0x18,                       ///< @c SH2_STEP_DETECTOR
  ShakeDetector = 0x19,                      ///< @c SH2_SHAKE_DETECTOR
  FlipDetector = 0x1a,                       ///< @c SH2_FLIP_DETECTOR
  PickupDetector = 0x1b,                     ///< @c SH2_PICKUP_DETECTOR
  StabilityDetector = 0x1c,                  ///< @c SH2_STABILITY_DETECTOR
  PersonalActivityClassifier = 0x1e,         ///< @c SH2_PERSONAL_ACTIVITY_CLASSIFIER
  SleepDetector = 0x1f,                      ///< @c SH2_SLEEP_DETECTOR
  TiltDetector = 0x20,                       ///< @c SH2_TILT_DETECTOR
  PocketDetector = 0x21,                     ///< @c SH2_POCKET_DETECTOR
  CircleDetector = 0x22,                     ///< @c SH2_CIRCLE_DETECTOR
  HeartRateMonitor = 0x23,                   ///< @c SH2_HEART_RATE_MONITOR       [bpm]
  ArVrStabilizedRotationVector = 0x28,       ///< @c SH2_ARVR_STABILIZED_RV
  ArVrStabilizedGeomagneticVector = 0x29,    ///< @c SH2_ARVR_STABILIZED_GRV
  GyroIntegratedRotationVector = 0x2a,       ///< @c SH2_GYRO_INTEGRATED_RV      (1 kHz capable)
  IzroRequest = 0x2b,                        ///< @c SH2_IZRO_MOTION_REQUEST
  RawOpticalFlow = 0x2c,                     ///< @c SH2_RAW_OPTICAL_FLOW
  DeadReckoningPose = 0x2d,                  ///< @c SH2_DEAD_RECKONING_POSE
  WheelEncoder = 0x2e,                       ///< @c SH2_WHEEL_ENCODER
};

/// Number of distinct report ids the hub may emit.
static constexpr std::size_t kSensorIdCount = 0x2f;

/// Convert a raw report id byte into a SensorId (nullopt semantics via Reserved).
BNO08X_API SensorId sensorIdFromRaw(std::uint8_t raw) noexcept;

/// Raw report id byte for a SensorId.
constexpr std::uint8_t toRaw(SensorId id) noexcept {
  return static_cast<std::uint8_t>(id);
}

/// Human readable name, e.g. "GyroIntegratedRotationVector".
BNO08X_API const char* toString(SensorId id) noexcept;

/// True when the report carries a quaternion (RV/GRV/GIRV/AR-VR variants).
BNO08X_API bool isQuaternionReport(SensorId id) noexcept;

/// True when the report carries a 3-axis physical quantity.
BNO08X_API bool isVectorReport(SensorId id) noexcept;

/// True when the report is one-shot / event driven rather than interval driven.
BNO08X_API bool isEventReport(SensorId id) noexcept;

/* -------------------------------------------------------------------------- */
/*  Quality indicators                                                         */
/* -------------------------------------------------------------------------- */

/**
 * @brief Confidence reported by the motion engine for a given sensor.
 *
 * Mirrors the two low-order status bits of the SH-2 report header.
 */
enum class SensorAccuracy : std::uint8_t {
  Unreliable = 0,  ///< Data may not be usable
  Low = 1,         ///< Low accuracy
  Medium = 2,      ///< Medium accuracy
  High = 3,        ///< High accuracy
};

/// Human readable accuracy ("high", "medium", ...).
BNO08X_API const char* toString(SensorAccuracy accuracy) noexcept;

/// Map the 2-bit accuracy field of a report status byte.
constexpr SensorAccuracy accuracyFromStatus(std::uint8_t status) noexcept {
  return static_cast<SensorAccuracy>(status & 0x03);
}

/**
 * @brief Classification produced by the Stability Classifier (0x13).
 */
enum class StabilityClass : std::uint8_t {
  Unknown = 0,
  OnTable = 1,
  Stationary = 2,
  Stable = 3,
  Motion = 4,
};

BNO08X_API const char* toString(StabilityClass cls) noexcept;

/**
 * @brief Most-likely state produced by the Personal Activity Classifier (0x1e).
 */
enum class ActivityState : std::uint8_t {
  Unknown = 0,
  InVehicle = 1,
  OnBicycle = 2,
  OnFoot = 3,
  Still = 4,
  Tilting = 5,
  Walking = 6,
  Running = 7,
};

BNO08X_API const char* toString(ActivityState state) noexcept;

/**
 * @brief Bit flags emitted by the Tap Detector (0x10).
 */
struct BNO08X_API TapFlags {
  static constexpr std::uint8_t kX = 1u << 0;
  static constexpr std::uint8_t kXPositive = 1u << 1;
  static constexpr std::uint8_t kY = 1u << 2;
  static constexpr std::uint8_t kYPositive = 1u << 3;
  static constexpr std::uint8_t kZ = 1u << 4;
  static constexpr std::uint8_t kZPositive = 1u << 5;
  static constexpr std::uint8_t kDouble = 1u << 6;

  std::uint8_t bits{0};

  constexpr TapFlags() noexcept = default;
  constexpr explicit TapFlags(std::uint8_t b) noexcept : bits(b) {}

  constexpr bool hasX() const noexcept { return (bits & kX) != 0; }
  constexpr bool hasY() const noexcept { return (bits & kY) != 0; }
  constexpr bool hasZ() const noexcept { return (bits & kZ) != 0; }
  constexpr bool isPositiveDirection() const noexcept {
    return ((bits & kX) && (bits & kXPositive)) ||
           ((bits & kY) && (bits & kYPositive)) ||
           ((bits & kZ) && (bits & kZPositive));
  }
  constexpr bool isDoubleTap() const noexcept { return (bits & kDouble) != 0; }

  /// Single dominant axis of the tap, or @c SensorId::Reserved17 when unknown.
  SensorId primaryAxis() const noexcept;

  /// Comma separated flag list, e.g. "X+,DOUBLE".
  std::string toString() const;
};

/* -------------------------------------------------------------------------- */
/*  Sample records                                                             */
/* -------------------------------------------------------------------------- */

/**
 * @brief Common provenance carried by every cached sample.
 *
 * Two independent clocks are recorded on purpose:
 *   - @c device_timestamp : the hub's own 32-bit microsecond tick, extended to
 *     64 bits by the CEVA driver.  Monotonic only across a single power cycle.
 *   - @c host_timestamp   : steady_clock capture at the moment the SHTP
 *     transfer was received.  Use this for rate statistics and watchdogs.
 */
struct BNO08X_API SampleInfo {
  std::uint64_t sequence{0};             ///< report counter, gaps mean dropped data
  SensorAccuracy accuracy{SensorAccuracy::Unreliable};
  Microseconds device_timestamp{0};      ///< hub-side [us]
  Nanoseconds host_timestamp{0};         ///< host steady_clock [ns]
};

/// Quaternion plus the accuracy estimate published with RV-class reports.
struct BNO08X_API QuaternionSample : SampleInfo {
  Quaternion quaternion{Quaternion::Identity()};
  double accuracy_estimate_rad{0.0};     ///< angle-error estimate [rad], if reported

  EulerAnglesDegrees eulerDegrees() const noexcept;
  EulerAngles eulerRadians() const noexcept;
};

/// A 3-axis physical quantity with units determined by the originating report.
struct BNO08X_API Vector3Sample : SampleInfo {
  Vector3 value;
};

/// Calibrated or uncalibrated angular rate; @c bias is only valid for 0x07/0x0f.
struct BNO08X_API GyroscopeSample : SampleInfo {
  Vector3 value;                         ///< [rad/s]
  Vector3 bias;                          ///< [rad/s] - meaningful when has_bias
  bool has_bias{false};
};

/// Raw ADC-count triad as emitted by 0x14 / 0x15 / 0x16.
struct BNO08X_API RawImuSample : SampleInfo {
  std::int16_t x{0};                     ///< [ADC counts]
  std::int16_t y{0};                     ///< [ADC counts]
  std::int16_t z{0};                     ///< [ADC counts]
  std::int16_t temperature{0};           ///< [ADC counts] - meaningful when has_temperature
  std::uint32_t device_tick{0};          ///< raw 32-bit hub tick
  bool has_temperature{false};

  Vector3 asVector() const noexcept {
    return {static_cast<double>(x), static_cast<double>(y), static_cast<double>(z)};
  }
};

/// 1 kHz gyro-integrated rotation vector (0x2a) plus its angular rate.
struct BNO08X_API GyroIntegratedRvSample : SampleInfo {
  Quaternion quaternion{Quaternion::Identity()};
  Vector3 angular_velocity;              ///< [rad/s]
};

/// Step counter (0x11).
struct BNO08X_API StepCounterSample : SampleInfo {
  std::uint32_t latency_us{0};           ///< step-to-report latency [us]
  std::uint16_t steps{0};                ///< cumulative step count
};

/// Tap detector (0x10).
struct BNO08X_API TapSample : SampleInfo {
  TapFlags flags;
};

/// Stability classifier (0x13).
struct BNO08X_API StabilitySample : SampleInfo {
  StabilityClass classification{StabilityClass::Unknown};
};

/// Personal activity classifier (0x1e).
struct BNO08X_API ActivitySample : SampleInfo {
  std::uint8_t page{0};                            ///< 0 or 1 (two-page report)
  bool last_page{false};                           ///< last page of the current burst
  ActivityState most_likely_state{ActivityState::Unknown};
  std::array<std::uint8_t, 10> confidence{};       ///< [0..255] per state
};

/// Scalar auxiliary reports (pressure, light, humidity, proximity, temperature).
struct BNO08X_API ScalarSample : SampleInfo {
  double value{0.0};
};

/* -------------------------------------------------------------------------- */
/*  Aggregate event handed to user callbacks                                   */
/* -------------------------------------------------------------------------- */

/**
 * @brief Fully decoded sensor event, as delivered to Bno085::SensorEventCallback.
 *
 * Exactly one payload member is meaningful, selected by @c id.  Reading an
 * unrelated member yields the zero/initialised value, never a trap.  Keeping
 * the union explicit (rather than a std::variant) makes the type trivially
 * copyable across the pybind11 boundary and usable from realtime code paths.
 */
struct BNO08X_API SensorEvent {
  SensorId id{SensorId::Reserved17};
  std::uint64_t sequence{0};
  SensorAccuracy accuracy{SensorAccuracy::Unreliable};
  Microseconds device_timestamp{0};
  Nanoseconds host_timestamp{0};

  /// Quaternion payload (0x05, 0x08, 0x09, 0x28, 0x29, 0x2a).
  Quaternion quaternion{Quaternion::Identity()};
  double accuracy_estimate_rad{0.0};

  /// Triad payload (0x01..0x04, 0x06, 0x07, 0x0f, 0x02, 0x03).
  Vector3 vector;
  Vector3 bias;                       ///< uncalibrated reports only
  bool has_bias{false};

  /// Raw ADC reports (0x14, 0x15, 0x16).
  RawImuSample raw;

  /// Event-driven reports.
  StepCounterSample step;
  TapSample tap;
  StabilitySample stability;
  ActivitySample activity;
  GyroIntegratedRvSample gyro_integrated;

  /// Auxiliary scalars.
  ScalarSample scalar;

  /// Convenience accessors -------------------------------------------------
  QuaternionSample asQuaternion() const noexcept;
  Vector3Sample asVector3() const noexcept;
  GyroscopeSample asGyroscope() const noexcept;
  StabilitySample asStability() const noexcept { return stability; }
  ActivitySample asActivity() const noexcept { return activity; }
  StepCounterSample asStepCounter() const noexcept { return step; }
  TapSample asTap() const noexcept { return tap; }
};

/* -------------------------------------------------------------------------- */
/*  Configuration                                                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief Per-sensor configuration, mirroring @c sh2_SensorConfig_t.
 *
 * The SH-2 accepts an explicit report interval plus optional change-sensitivity
 * and wake semantics.  Defaults enable free-running streaming at the configured
 * interval, which is what a robotics/control workload wants.
 */
struct BNO08X_API SensorConfig {
  /// Interval between asynchronous reports [us]; 0 disables the sensor.
  ReportInterval report_interval{kDefaultReportInterval};
  bool change_sensitivity_enabled{false};
  bool change_sensitivity_relative{false};
  bool wakeup_enabled{false};
  bool always_on_enabled{false};
  /// Any output from this sensor is forwarded, independent of the interval.
  bool sniff_enabled{false};
  /// Threshold that triggers an extra report; 0 = report everything.
  std::uint16_t change_sensitivity{0};
  /// Reserved/advanced; see the SH-2 Reference Manual for the per-sensor meaning.
  std::uint32_t sensor_specific{0};
};

/// Tare axes bit mask (X | Y | Z and the optional control-vector/sequence bits).
struct AxesMask {
  static constexpr std::uint32_t kX = 1u << 0;
  static constexpr std::uint32_t kY = 1u << 1;
  static constexpr std::uint32_t kZ = 1u << 2;
  static constexpr std::uint32_t kControlVectorX = 1u << 3;
  static constexpr std::uint32_t kControlVectorY = 0u << 3;
  static constexpr std::uint32_t kControlVectorZ = 2u << 3;
  static constexpr std::uint32_t kSequenceDefault = 0u << 5;
  static constexpr std::uint32_t kSequencePre = 1u << 5;
  static constexpr std::uint32_t kSequencePost = 2u << 5;
  static constexpr std::uint32_t kAll = kX | kY | kZ;

  std::uint32_t bits{0};

  constexpr AxesMask() noexcept = default;
  constexpr explicit AxesMask(std::uint32_t b) noexcept : bits(b) {}
  static constexpr AxesMask all() noexcept { return AxesMask{kAll}; }
  static constexpr AxesMask axes(bool x, bool y, bool z) noexcept {
    return AxesMask{(x ? kX : 0u) | (y ? kY : 0u) | (z ? kZ : 0u)};
  }
  constexpr bool hasX() const noexcept { return (bits & kX) != 0; }
  constexpr bool hasY() const noexcept { return (bits & kY) != 0; }
  constexpr bool hasZ() const noexcept { return (bits & kZ) != 0; }
  constexpr bool empty() const noexcept { return (bits & kAll) == 0; }
  constexpr explicit operator bool() const noexcept { return !empty(); }
};

/// Reference frame a tare operation is measured against.
enum class TareBasis : std::uint8_t {
  RotationVector = 0,             ///< SH2_TARE_BASIS_ROTATION_VECTOR
  GamingRotationVector = 1,       ///< SH2_TARE_BASIS_GAMING_ROTATION_VECTOR
  GeomagneticRotationVector = 2,  ///< SH2_TARE_BASIS_GEOMAGNETIC_ROTATION_VECTOR
};

/**
 * @brief Dynamic calibration engine enable mask.
 *
 * Passed to sh2_setCalConfig(); the individual booleans map onto the SH2_CAL_*
 * flags and the two zero-gyro control bits.
 */
struct BNO08X_API DynamicCalibrationConfig {
  bool accel{true};
  bool gyro{true};
  bool mag{false};
  bool planar{false};
  bool on_table{false};

  enum class ZeroGyroControl : std::uint8_t {
    OnTableDetect = 0,               ///< default behaviour
    Never = 1,
    OnTableClass = 2,
    OnTableClassOrLongTermStable = 3,
  };
  ZeroGyroControl zero_gyro_control{ZeroGyroControl::OnTableDetect};

  /// Encode as the @c sh2_setCalConfig() @c sensors bit field.
  std::uint8_t toCalMask() const noexcept;

  /// Decode a mask reported by sh2_getCalConfig().
  static DynamicCalibrationConfig fromCalMask(std::uint8_t mask) noexcept;
};

/* -------------------------------------------------------------------------- */
/*  Flash Record System                                                        */
/* -------------------------------------------------------------------------- */

/**
 * @brief Well-known FRS record identifiers, exposed so callers never hand-code
 *        magic numbers.
 */
namespace frs {
inline constexpr std::uint16_t kSystemOrientation = 0x2d3e;      ///< mounting rotation
inline constexpr std::uint16_t kAccelerometerOrientation = 0x2d41;
inline constexpr std::uint16_t kScreenAccelOrientation = 0x2d43;
inline constexpr std::uint16_t kGyroscopeOrientation = 0x2d46;
inline constexpr std::uint16_t kMagnetometerOrientation = 0x2d4c;
inline constexpr std::uint16_t kStaticCalibrationAgm = 0x7979;
inline constexpr std::uint16_t kNominalCalibration = 0x4d4d;
inline constexpr std::uint16_t kDynamicCalibration = 0x1f1f;
inline constexpr std::uint16_t kArVrStabilizationRv = 0x3e2d;
inline constexpr std::uint16_t kArVrStabilizationGrv = 0x3e2e;
inline constexpr std::uint16_t kMaxFusionPeriod = 0xd7d7;
inline constexpr std::uint16_t kSerialNumber = 0x4b4b;
inline constexpr std::uint16_t kGyroIntegratedRvConfig = 0xa1a2;
inline constexpr std::uint16_t kMePowerManagement = 0xd3e2;
inline constexpr std::uint16_t kTapDetectConfig = 0xc269;
inline constexpr std::uint16_t kSigMotionDetectConfig = 0xc274;
inline constexpr std::uint16_t kShakeDetectConfig = 0x7d7d;

/// FRS records are exchanged in 32-bit words.
inline constexpr std::uint16_t kMaxFrsWords = 128;
}  // namespace frs

/* -------------------------------------------------------------------------- */
/*  Auxiliary SH-2 records                                                     */
/* -------------------------------------------------------------------------- */

/// On-chip oscillator selection reported by sh2_getOscType().
enum class OscillatorType : std::uint8_t {
  Internal = 0,
  ExternalCrystal = 1,
  ExternalClock = 2,
};

BNO08X_API const char* toString(OscillatorType type) noexcept;

/// Result of sh2_finishCal(), mirroring @c sh2_CalStatus_t.
enum class CalibrationStatus : std::uint8_t {
  Success = 0,
  NoZro = 1,
  NoStationaryDetection = 2,
  RotationOutsideSpec = 3,
  ZroOutsideSpec = 4,
  ZgoOutsideSpec = 5,
  GyroGainOutsideSpec = 6,
  GyroPeriodOutsideSpec = 7,
  GyroDropsOutsideSpec = 8,
};

BNO08X_API const char* toString(CalibrationStatus status) noexcept;

/// One entry returned by sh2_getErrors().
struct BNO08X_API ErrorRecord {
  std::uint8_t severity{0};   ///< 0 is the most severe
  std::uint8_t sequence{0};   ///< per-severity sequence number
  std::uint8_t source{0};     ///< 1 MotionEngine, 2 MotionHub, 3 SensorHub, 4 Chip
  std::uint8_t error{0};      ///< see the SH-2 Reference Manual
  std::uint8_t module{0};     ///< see the SH-2 Reference Manual
  std::uint8_t code{0};       ///< see the SH-2 Reference Manual
};

/// Traffic counters for one sensor, from sh2_getCounts().
struct BNO08X_API SensorCounts {
  std::uint32_t offered{0};    ///< events the hub wanted to send
  std::uint32_t accepted{0};   ///< events the host accepted
  std::uint32_t on{0};         ///< events currently outstanding
  std::uint32_t attempted{0};  ///< events attempted since the last clear
};

/// Static capability record for one sensor, from sh2_getMetadata().
struct BNO08X_API SensorMetadata {
  std::uint8_t motion_engine_version{0};
  std::uint8_t motion_hub_version{0};
  std::uint8_t sensor_hub_version{0};
  std::uint32_t range{0};         ///< same units as the sensor report
  std::uint32_t resolution{0};    ///< same units as the sensor report
  std::uint16_t revision{0};      ///< metadata record format revision
  std::uint16_t power_ma{0};      ///< fixed point 16Q10 [mA]
  std::uint32_t min_period_us{0};
  std::uint32_t max_period_us{0};
  std::uint16_t q_point1{0};
  std::uint16_t q_point2{0};
  std::uint16_t q_point3{0};
  std::string vendor_id;          ///< vendor name and part number
  std::array<std::uint8_t, 48> sensor_specific{};
  std::uint32_t sensor_specific_len{0};
};

/* -------------------------------------------------------------------------- */
/*  Identity / diagnostics                                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief One firmware product identification record (sh2_getProdIds()).
 */
struct BNO08X_API ProductIdEntry {
  std::uint8_t reset_cause{0};        ///< cause of the most recent reset
  std::uint8_t version_major{0};
  std::uint8_t version_minor{0};
  std::uint16_t version_patch{0};
  std::uint32_t part_number{0};
  std::uint32_t build_number{0};

  /// e.g. "1.0.44" - empty when the entry has not been populated.
  std::string versionString() const;
};

/// Full answer to sh2_getProdIds().
struct BNO08X_API ProductIds {
  std::array<ProductIdEntry, 5> entries{};
  std::uint8_t num_entries{0};

  const ProductIdEntry* begin() const noexcept { return entries.data(); }
  const ProductIdEntry* end() const noexcept { return entries.data() + num_entries; }
  const ProductIdEntry& front() const { return entries.at(0); }

  /// "0x0000 1.0.44 (build 12345)" style summary of the first entry.
  std::string summary() const;
};

/**
 * @brief Transport counters, useful for acceptance testing and telemetry.
 */
struct BNO08X_API Statistics {
  std::uint64_t shtp_transfers_read{0};
  std::uint64_t shtp_bytes_read{0};
  std::uint64_t shtp_transfers_written{0};
  std::uint64_t shtp_bytes_written{0};
  std::uint64_t irq_events{0};
  std::uint64_t irq_spurious{0};
  std::uint64_t read_errors{0};
  std::uint64_t write_errors{0};
  std::uint64_t malformed_headers{0};
  std::uint64_t payload_too_large{0};
  std::uint64_t sensor_events{0};
  std::uint64_t callback_exceptions{0};
  std::uint64_t service_cycles{0};
  std::uint64_t open_count{0};
  std::uint64_t reset_count{0};

  void reset() noexcept;
  /// Aggregate rate of decoded sensor events since the last reset.
  double eventRateHz() const noexcept;
};

/**
 * @brief Non-sensor asynchronous events forwarded to Bno085::ResetCallback.
 */
enum class AsyncEventKind : std::uint32_t {
  Reset = 0,                 ///< SH2_RESET - hub rebooted (watchdog, brown-out, host command)
  ShtpTxDiscard = 1,         ///< SH2_SHTP_TX_DISCARD
  ShtpShortFragment = 2,
  ShtpTooLargePayloads = 3,
  ShtpBadRxChan = 4,
  ShtpBadTxChan = 5,
  ShtpBadFragment = 6,
  ShtpBadSequence = 7,
  ShtpInterruptedPayload = 8,
  GetFeatureResponse = 9,    ///< SH2_GET_FEATURE_RESP
};

BNO08X_API const char* toString(AsyncEventKind kind) noexcept;

/// Detailed asynchronous event payload.
struct BNO08X_API AsyncEvent {
  AsyncEventKind kind{AsyncEventKind::Reset};
  std::uint32_t raw_event_id{0};
  /// SHTP event code as reported by the hub; 0 for non-SHTP events.
  std::uint8_t shtp_code{0};
  /// For GetFeatureResponse: the sensor the configuration response belongs to.
  SensorId sensor_id{SensorId::Reserved17};
};

/* -------------------------------------------------------------------------- */
/*  Errors                                                                     */
/* -------------------------------------------------------------------------- */

/**
 * @brief Exception type thrown by every fallible SDK operation.
 *
 * Derived from std::runtime_error so generic catch blocks keep working, while
 * the embedded SH-2 return code lets callers branch on the failure class.
 */
class BNO08X_API Sh2Error : public std::runtime_error {
 public:
  Sh2Error(const std::string& what, int code, SensorId sensor)
      : std::runtime_error(what), code_(code), sensor_(sensor) {}
  explicit Sh2Error(const std::string& what, int code)
      : Sh2Error(what, code, SensorId::Reserved17) {}
  explicit Sh2Error(const std::string& what) : Sh2Error(what, -1, SensorId::Reserved17) {}

  /// Negative value from sh2_err.h, or -1 for a generic failure.
  int code() const noexcept { return code_; }
  /// Sensor the failing operation targeted (Reserved17 when not applicable).
  SensorId sensor() const noexcept { return sensor_; }

 private:
  int code_{-1};
  SensorId sensor_{SensorId::Reserved17};
};

/* -------------------------------------------------------------------------- */
/*  Free-function helpers                                                      */
/* -------------------------------------------------------------------------- */

/**
 * @brief Convert a quaternion to Euler angles using the CEVA @c euler.c
 *        reference implementation (q_to_roll/q_to_pitch/q_to_yaw).
 *
 * @param q Input quaternion (need not be unit length; it is normalised).
 * @return Roll, pitch and yaw in radians.
 * @note  The upstream declaration of @c q_to_ypr() and its definition disagree
 *        on the order of the three output pointers, so this wrapper calls the
 *        three single-value functions instead.  See README.md for the analysis.
 */
BNO08X_API EulerAngles toEulerRadians(const Quaternion& q) noexcept;

/// @brief The same rotation expressed with the hub's own Euler helpers.
///
/// CEVA's @c euler.c does not use the aerospace convention its names suggest:
/// @c q_to_pitch() consumes the X components (that is roll about the flight
/// axis), @c q_to_roll() consumes the Y components (that is pitch), and
/// @c q_to_yaw() returns the *negated* heading, i.e. a compass bearing.  These
/// functions expose that convention unchanged, for the cases where a value has
/// to be compared with vendor tooling; @ref toEulerRadians is the one to use in
/// application code.
BNO08X_API EulerAngles hubEulerRadians(const Quaternion& q) noexcept;

/// @brief @ref hubEulerRadians converted to degrees.
BNO08X_API EulerAnglesDegrees hubEulerDegrees(const Quaternion& q) noexcept;

/// Same conversion, expressed in degrees.
BNO08X_API EulerAnglesDegrees toEulerDegrees(const Quaternion& q) noexcept;

/// Inverse conversion (ZYX convention) used by the unit tests and tare helpers.
BNO08X_API Quaternion quaternionFromEuler(const EulerAngles& eu) noexcept;

BNO08X_API std::ostream& operator<<(std::ostream& os, const Vector3& v);
BNO08X_API std::ostream& operator<<(std::ostream& os, const Quaternion& q);
BNO08X_API std::ostream& operator<<(std::ostream& os, const EulerAnglesDegrees& e);

}  // namespace bno08x

#endif  // BNO08X_TYPES_HPP
