/*
 * src/types.cpp - Implementations of the value-type helpers declared in
 * bno08x/types.hpp.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include <bno08x/types.hpp>

#include "sh2_headers.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ostream>
#include <sstream>
#include <string>
#include <vector>

namespace bno08x {

/* -------------------------------------------------------------------------- */
/*  SensorId helpers                                                          */
/* -------------------------------------------------------------------------- */

SensorId sensorIdFromRaw(std::uint8_t raw) noexcept {
  switch (raw) {
    case 0x01: return SensorId::AccelerometerCalibrated;
    case 0x02: return SensorId::GyroscopeCalibrated;
    case 0x03: return SensorId::MagneticFieldCalibrated;
    case 0x04: return SensorId::LinearAcceleration;
    case 0x05: return SensorId::RotationVector;
    case 0x06: return SensorId::Gravity;
    case 0x07: return SensorId::GyroscopeUncalibrated;
    case 0x08: return SensorId::GameRotationVector;
    case 0x09: return SensorId::GeomagneticRotationVector;
    case 0x0a: return SensorId::Pressure;
    case 0x0b: return SensorId::AmbientLight;
    case 0x0c: return SensorId::Humidity;
    case 0x0d: return SensorId::Proximity;
    case 0x0e: return SensorId::Temperature;
    case 0x0f: return SensorId::MagneticFieldUncalibrated;
    case 0x10: return SensorId::TapDetector;
    case 0x11: return SensorId::StepCounter;
    case 0x12: return SensorId::SignificantMotion;
    case 0x13: return SensorId::StabilityClassifier;
    case 0x14: return SensorId::AccelerometerRaw;
    case 0x15: return SensorId::GyroscopeRaw;
    case 0x16: return SensorId::MagnetometerRaw;
    case 0x18: return SensorId::StepDetector;
    case 0x19: return SensorId::ShakeDetector;
    case 0x1a: return SensorId::FlipDetector;
    case 0x1b: return SensorId::PickupDetector;
    case 0x1c: return SensorId::StabilityDetector;
    case 0x1e: return SensorId::PersonalActivityClassifier;
    case 0x1f: return SensorId::SleepDetector;
    case 0x20: return SensorId::TiltDetector;
    case 0x21: return SensorId::PocketDetector;
    case 0x22: return SensorId::CircleDetector;
    case 0x23: return SensorId::HeartRateMonitor;
    case 0x28: return SensorId::ArVrStabilizedRotationVector;
    case 0x29: return SensorId::ArVrStabilizedGeomagneticVector;
    case 0x2a: return SensorId::GyroIntegratedRotationVector;
    case 0x2b: return SensorId::IzroRequest;
    case 0x2c: return SensorId::RawOpticalFlow;
    case 0x2d: return SensorId::DeadReckoningPose;
    case 0x2e: return SensorId::WheelEncoder;
    default: return SensorId::Reserved17;
  }
}

namespace {

struct NameEntry {
  SensorId id;
  const char* name;
};

constexpr NameEntry kNames[] = {
    {SensorId::AccelerometerCalibrated, "AccelerometerCalibrated"},
    {SensorId::GyroscopeCalibrated, "GyroscopeCalibrated"},
    {SensorId::MagneticFieldCalibrated, "MagneticFieldCalibrated"},
    {SensorId::LinearAcceleration, "LinearAcceleration"},
    {SensorId::RotationVector, "RotationVector"},
    {SensorId::Gravity, "Gravity"},
    {SensorId::GyroscopeUncalibrated, "GyroscopeUncalibrated"},
    {SensorId::GameRotationVector, "GameRotationVector"},
    {SensorId::GeomagneticRotationVector, "GeomagneticRotationVector"},
    {SensorId::Pressure, "Pressure"},
    {SensorId::AmbientLight, "AmbientLight"},
    {SensorId::Humidity, "Humidity"},
    {SensorId::Proximity, "Proximity"},
    {SensorId::Temperature, "Temperature"},
    {SensorId::MagneticFieldUncalibrated, "MagneticFieldUncalibrated"},
    {SensorId::TapDetector, "TapDetector"},
    {SensorId::StepCounter, "StepCounter"},
    {SensorId::SignificantMotion, "SignificantMotion"},
    {SensorId::StabilityClassifier, "StabilityClassifier"},
    {SensorId::AccelerometerRaw, "AccelerometerRaw"},
    {SensorId::GyroscopeRaw, "GyroscopeRaw"},
    {SensorId::MagnetometerRaw, "MagnetometerRaw"},
    {SensorId::Reserved17, "Reserved"},
    {SensorId::StepDetector, "StepDetector"},
    {SensorId::ShakeDetector, "ShakeDetector"},
    {SensorId::FlipDetector, "FlipDetector"},
    {SensorId::PickupDetector, "PickupDetector"},
    {SensorId::StabilityDetector, "StabilityDetector"},
    {SensorId::PersonalActivityClassifier, "PersonalActivityClassifier"},
    {SensorId::SleepDetector, "SleepDetector"},
    {SensorId::TiltDetector, "TiltDetector"},
    {SensorId::PocketDetector, "PocketDetector"},
    {SensorId::CircleDetector, "CircleDetector"},
    {SensorId::HeartRateMonitor, "HeartRateMonitor"},
    {SensorId::ArVrStabilizedRotationVector, "ArVrStabilizedRotationVector"},
    {SensorId::ArVrStabilizedGeomagneticVector, "ArVrStabilizedGeomagneticVector"},
    {SensorId::GyroIntegratedRotationVector, "GyroIntegratedRotationVector"},
    {SensorId::IzroRequest, "IzroRequest"},
    {SensorId::RawOpticalFlow, "RawOpticalFlow"},
    {SensorId::DeadReckoningPose, "DeadReckoningPose"},
    {SensorId::WheelEncoder, "WheelEncoder"},
};

}  // namespace

const char* toString(SensorId id) noexcept {
  for (const auto& e : kNames) {
    if (e.id == id) {
      return e.name;
    }
  }
  return "Unknown";
}

bool isQuaternionReport(SensorId id) noexcept {
  switch (id) {
    case SensorId::RotationVector:
    case SensorId::GameRotationVector:
    case SensorId::GeomagneticRotationVector:
    case SensorId::ArVrStabilizedRotationVector:
    case SensorId::ArVrStabilizedGeomagneticVector:
    case SensorId::GyroIntegratedRotationVector:
      return true;
    default:
      return false;
  }
}

bool isVectorReport(SensorId id) noexcept {
  switch (id) {
    case SensorId::AccelerometerCalibrated:
    case SensorId::GyroscopeCalibrated:
    case SensorId::MagneticFieldCalibrated:
    case SensorId::LinearAcceleration:
    case SensorId::Gravity:
    case SensorId::GyroscopeUncalibrated:
    case SensorId::MagneticFieldUncalibrated:
      return true;
    default:
      return false;
  }
}

bool isEventReport(SensorId id) noexcept {
  switch (id) {
    case SensorId::TapDetector:
    case SensorId::StepCounter:
    case SensorId::StepDetector:
    case SensorId::SignificantMotion:
    case SensorId::StabilityClassifier:
    case SensorId::ShakeDetector:
    case SensorId::FlipDetector:
    case SensorId::PickupDetector:
    case SensorId::StabilityDetector:
    case SensorId::PersonalActivityClassifier:
    case SensorId::SleepDetector:
    case SensorId::TiltDetector:
    case SensorId::PocketDetector:
    case SensorId::CircleDetector:
    case SensorId::HeartRateMonitor:
      return true;
    default:
      return false;
  }
}

const char* toString(SensorAccuracy accuracy) noexcept {
  switch (accuracy) {
    case SensorAccuracy::Unreliable: return "unreliable";
    case SensorAccuracy::Low: return "low";
    case SensorAccuracy::Medium: return "medium";
    case SensorAccuracy::High: return "high";
  }
  return "unknown";
}

const char* toString(StabilityClass cls) noexcept {
  switch (cls) {
    case StabilityClass::Unknown: return "unknown";
    case StabilityClass::OnTable: return "on_table";
    case StabilityClass::Stationary: return "stationary";
    case StabilityClass::Stable: return "stable";
    case StabilityClass::Motion: return "motion";
  }
  return "unknown";
}

const char* toString(ActivityState state) noexcept {
  switch (state) {
    case ActivityState::Unknown: return "unknown";
    case ActivityState::InVehicle: return "in_vehicle";
    case ActivityState::OnBicycle: return "on_bicycle";
    case ActivityState::OnFoot: return "on_foot";
    case ActivityState::Still: return "still";
    case ActivityState::Tilting: return "tilting";
    case ActivityState::Walking: return "walking";
    case ActivityState::Running: return "running";
  }
  return "unknown";
}

const char* toString(AsyncEventKind kind) noexcept {
  switch (kind) {
    case AsyncEventKind::Reset: return "reset";
    case AsyncEventKind::ShtpTxDiscard: return "shtp_tx_discard";
    case AsyncEventKind::ShtpShortFragment: return "shtp_short_fragment";
    case AsyncEventKind::ShtpTooLargePayloads: return "shtp_too_large_payloads";
    case AsyncEventKind::ShtpBadRxChan: return "shtp_bad_rx_chan";
    case AsyncEventKind::ShtpBadTxChan: return "shtp_bad_tx_chan";
    case AsyncEventKind::ShtpBadFragment: return "shtp_bad_fragment";
    case AsyncEventKind::ShtpBadSequence: return "shtp_bad_sequence";
    case AsyncEventKind::ShtpInterruptedPayload: return "shtp_interrupted_payload";
    case AsyncEventKind::GetFeatureResponse: return "get_feature_response";
  }
  return "unknown";
}

const char* toString(OscillatorType type) noexcept {
  switch (type) {
    case OscillatorType::Internal: return "internal";
    case OscillatorType::ExternalCrystal: return "external_crystal";
    case OscillatorType::ExternalClock: return "external_clock";
  }
  return "unknown";
}

const char* toString(CalibrationStatus status) noexcept {
  switch (status) {
    case CalibrationStatus::Success: return "success";
    case CalibrationStatus::NoZro: return "no_zro";
    case CalibrationStatus::NoStationaryDetection: return "no_stationary_detection";
    case CalibrationStatus::RotationOutsideSpec: return "rotation_outside_spec";
    case CalibrationStatus::ZroOutsideSpec: return "zro_outside_spec";
    case CalibrationStatus::ZgoOutsideSpec: return "zgo_outside_spec";
    case CalibrationStatus::GyroGainOutsideSpec: return "gyro_gain_outside_spec";
    case CalibrationStatus::GyroPeriodOutsideSpec: return "gyro_period_outside_spec";
    case CalibrationStatus::GyroDropsOutsideSpec: return "gyro_drops_outside_spec";
  }
  return "unknown";
}

/* -------------------------------------------------------------------------- */
/*  Tap flags                                                                 */
/* -------------------------------------------------------------------------- */

SensorId TapFlags::primaryAxis() const noexcept {
  if (hasZ()) return SensorId::Gravity;  // Z is the vertical axis of the triad
  if (hasY()) return SensorId::LinearAcceleration;
  if (hasX()) return SensorId::AccelerometerCalibrated;
  return SensorId::Reserved17;
}

std::string TapFlags::toString() const {
  std::string out;
  const auto add = [&out](const char* token) {
    if (!out.empty()) {
      out += ',';
    }
    out += token;
  };
  if (bits & kX) add(hasX() && (bits & kXPositive) ? "X+" : "X-");
  if (bits & kY) add((bits & kYPositive) ? "Y+" : "Y-");
  if (bits & kZ) add((bits & kZPositive) ? "Z+" : "Z-");
  if (isDoubleTap()) add("DOUBLE");
  if (out.empty()) out = "none";
  return out;
}

/* -------------------------------------------------------------------------- */
/*  Samples                                                                   */
/* -------------------------------------------------------------------------- */

EulerAnglesDegrees QuaternionSample::eulerDegrees() const noexcept {
  return toEulerDegrees(quaternion);
}

EulerAngles QuaternionSample::eulerRadians() const noexcept {
  return toEulerRadians(quaternion);
}

QuaternionSample SensorEvent::asQuaternion() const noexcept {
  QuaternionSample s;
  static_cast<SampleInfo&>(s) = SampleInfo{sequence, accuracy, device_timestamp, host_timestamp};
  s.quaternion = quaternion;
  s.accuracy_estimate_rad = accuracy_estimate_rad;
  return s;
}

Vector3Sample SensorEvent::asVector3() const noexcept {
  Vector3Sample s;
  static_cast<SampleInfo&>(s) = SampleInfo{sequence, accuracy, device_timestamp, host_timestamp};
  s.value = vector;
  return s;
}

GyroscopeSample SensorEvent::asGyroscope() const noexcept {
  GyroscopeSample s;
  static_cast<SampleInfo&>(s) = SampleInfo{sequence, accuracy, device_timestamp, host_timestamp};
  s.value = vector;
  s.bias = bias;
  s.has_bias = has_bias;
  return s;
}

/* -------------------------------------------------------------------------- */
/*  Calibration mask                                                          */
/* -------------------------------------------------------------------------- */

std::uint8_t DynamicCalibrationConfig::toCalMask() const noexcept {
  std::uint8_t mask = 0;
  if (accel) mask |= SH2_CAL_ACCEL;
  if (gyro) mask |= SH2_CAL_GYRO;
  if (mag) mask |= SH2_CAL_MAG;
  if (planar) mask |= SH2_CAL_PLANAR;
  if (on_table) mask |= SH2_CAL_ON_TABLE;
  mask |= static_cast<std::uint8_t>(static_cast<std::uint8_t>(zero_gyro_control) << 5) &
          SH2_CAL_ZERO_GYRO_CONTROL_MASK;
  return mask;
}

DynamicCalibrationConfig DynamicCalibrationConfig::fromCalMask(std::uint8_t mask) noexcept {
  DynamicCalibrationConfig out;
  out.accel = (mask & SH2_CAL_ACCEL) != 0;
  out.gyro = (mask & SH2_CAL_GYRO) != 0;
  out.mag = (mask & SH2_CAL_MAG) != 0;
  out.planar = (mask & SH2_CAL_PLANAR) != 0;
  out.on_table = (mask & SH2_CAL_ON_TABLE) != 0;
  const std::uint8_t zg = (mask & SH2_CAL_ZERO_GYRO_CONTROL_MASK) >> 5;
  switch (zg) {
    case 0: out.zero_gyro_control = ZeroGyroControl::OnTableDetect; break;
    case 1: out.zero_gyro_control = ZeroGyroControl::Never; break;
    case 2: out.zero_gyro_control = ZeroGyroControl::OnTableClass; break;
    default: out.zero_gyro_control = ZeroGyroControl::OnTableClassOrLongTermStable; break;
  }
  return out;
}

/* -------------------------------------------------------------------------- */
/*  Product ids                                                               */
/* -------------------------------------------------------------------------- */

std::string ProductIdEntry::versionString() const {
  char buf[32];
  if (version_major == 0 && version_minor == 0 && version_patch == 0) {
    return {};
  }
  std::snprintf(buf, sizeof(buf), "%u.%u.%u",
                static_cast<unsigned>(version_major), static_cast<unsigned>(version_minor),
                static_cast<unsigned>(version_patch));
  return std::string(buf);
}

std::string ProductIds::summary() const {
  if (num_entries == 0) {
    return "no product-id records";
  }
  const auto& e = entries[0];
  char buf[128];
  std::snprintf(buf, sizeof(buf), "0x%08x fw %u.%u.%u build %u (reset cause %u)",
                static_cast<unsigned>(e.part_number), static_cast<unsigned>(e.version_major),
                static_cast<unsigned>(e.version_minor), static_cast<unsigned>(e.version_patch),
                static_cast<unsigned>(e.build_number), static_cast<unsigned>(e.reset_cause));
  return std::string(buf);
}

/* -------------------------------------------------------------------------- */
/*  Statistics                                                                */
/* -------------------------------------------------------------------------- */

void Statistics::reset() noexcept {
  *this = Statistics{};
}

double Statistics::eventRateHz() const noexcept {
  // Intentionally simple: rate is derived from the host clock of the caller,
  // which divides by the wall-clock window it measured.  Provided so bindings
  // can report a number without reaching for a platform clock.
  return (sensor_events == 0) ? 0.0 : static_cast<double>(sensor_events);
}

/* -------------------------------------------------------------------------- */
/*  Quaternion <-> Euler (CEVA euler.c)                                       */
/* -------------------------------------------------------------------------- */

EulerAngles toEulerRadians(const Quaternion& input) noexcept {
  const Quaternion q = input.normalized();
  const double w = q.w;
  const double x = q.x;
  const double y = q.y;
  const double z = q.z;

  EulerAngles eu;

  // roll: rotation about +X
  eu.roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));

  // pitch: rotation about +Y.  asin() saturates at the gimbal-lock region, so
  // clamp before calling it and hand back +/-90 deg when |sin| exceeds 1
  // through rounding.
  const double sin_pitch = 2.0 * (w * y - z * x);
  if (sin_pitch >= 1.0) {
    eu.pitch = EulerAngles::kPi / 2.0;
  } else if (sin_pitch <= -1.0) {
    eu.pitch = -EulerAngles::kPi / 2.0;
  } else {
    eu.pitch = std::asin(sin_pitch);
  }

  // yaw: rotation about +Z, positive counter-clockwise seen from above
  eu.yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));

  return eu;
}

EulerAngles hubEulerRadians(const Quaternion& input) noexcept {
  const Quaternion q = input.normalized();

  // Left untouched on purpose: this is the vendor convention, errors and all,
  // because comparing our output against the hub's is the point of the call.
  EulerAngles eu;
  eu.roll = static_cast<double>(q_to_roll(static_cast<float>(q.w), static_cast<float>(q.x),
                                          static_cast<float>(q.y), static_cast<float>(q.z)));
  eu.pitch = static_cast<double>(q_to_pitch(static_cast<float>(q.w), static_cast<float>(q.x),
                                            static_cast<float>(q.y), static_cast<float>(q.z)));
  eu.yaw = static_cast<double>(q_to_yaw(static_cast<float>(q.w), static_cast<float>(q.x),
                                        static_cast<float>(q.y), static_cast<float>(q.z)));
  return eu;
}

EulerAnglesDegrees hubEulerDegrees(const Quaternion& q) noexcept {
  return hubEulerRadians(q).degrees();
}

EulerAnglesDegrees toEulerDegrees(const Quaternion& q) noexcept {
  return toEulerRadians(q).degrees();
}

Quaternion quaternionFromEuler(const EulerAngles& eu) noexcept {
  // ZYX intrinsic (aerospace) convention, matching the inverse of euler.c.
  const double cr = std::cos(eu.roll * 0.5);
  const double sr = std::sin(eu.roll * 0.5);
  const double cp = std::cos(eu.pitch * 0.5);
  const double sp = std::sin(eu.pitch * 0.5);
  const double cy = std::cos(eu.yaw * 0.5);
  const double sy = std::sin(eu.yaw * 0.5);

  Quaternion q;
  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
  return q.normalized();
}

/* -------------------------------------------------------------------------- */
/*  Streaming helpers                                                         */
/* -------------------------------------------------------------------------- */

std::ostream& operator<<(std::ostream& os, const Vector3& v) {
  return os << '(' << v.x << ", " << v.y << ", " << v.z << ')';
}

std::ostream& operator<<(std::ostream& os, const Quaternion& q) {
  return os << "(w=" << q.w << ", x=" << q.x << ", y=" << q.y << ", z=" << q.z << ')';
}

std::ostream& operator<<(std::ostream& os, const EulerAnglesDegrees& e) {
  return os << "(roll=" << e.roll << ", pitch=" << e.pitch << ", yaw=" << e.yaw << ")";
}

}  // namespace bno08x
