/*
 * tests/unit/test_types.cpp - value-type invariants.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

#include <bno08x/types.hpp>

#include <sstream>
#include <string>

using namespace bno08x;

TEST_CASE("types", "SensorId round-trips through the raw report byte") {
  const std::array<SensorId, 20> ids = {
      SensorId::AccelerometerCalibrated, SensorId::GyroscopeCalibrated,
      SensorId::MagneticFieldCalibrated, SensorId::LinearAcceleration,
      SensorId::RotationVector,          SensorId::Gravity,
      SensorId::GyroscopeUncalibrated,   SensorId::GameRotationVector,
      SensorId::GeomagneticRotationVector, SensorId::TapDetector,
      SensorId::StepCounter,             SensorId::StabilityClassifier,
      SensorId::AccelerometerRaw,        SensorId::GyroscopeRaw,
      SensorId::MagnetometerRaw,         SensorId::PersonalActivityClassifier,
      SensorId::ArVrStabilizedRotationVector, SensorId::ArVrStabilizedGeomagneticVector,
      SensorId::GyroIntegratedRotationVector, SensorId::WheelEncoder,
  };
  for (const auto id : ids) {
    CHECK_EQ(sensorIdFromRaw(toRaw(id)), id);
  }
}

TEST_CASE("types", "the report ids demanded by the specification are present") {
  CHECK_EQ(toRaw(SensorId::RotationVector), 0x05);
  CHECK_EQ(toRaw(SensorId::GameRotationVector), 0x08);
  CHECK_EQ(toRaw(SensorId::GeomagneticRotationVector), 0x09);
  CHECK_EQ(toRaw(SensorId::ArVrStabilizedRotationVector), 0x28);
  CHECK_EQ(toRaw(SensorId::GyroIntegratedRotationVector), 0x2a);
  CHECK_EQ(toRaw(SensorId::AccelerometerCalibrated), 0x01);
  CHECK_EQ(toRaw(SensorId::AccelerometerRaw), 0x14);
  CHECK_EQ(toRaw(SensorId::GyroscopeCalibrated), 0x02);
  CHECK_EQ(toRaw(SensorId::GyroscopeRaw), 0x15);
  CHECK_EQ(toRaw(SensorId::MagneticFieldCalibrated), 0x03);
  CHECK_EQ(toRaw(SensorId::MagnetometerRaw), 0x16);
  CHECK_EQ(toRaw(SensorId::LinearAcceleration), 0x04);
  CHECK_EQ(toRaw(SensorId::Gravity), 0x06);
  CHECK_EQ(toRaw(SensorId::StepCounter), 0x11);
  CHECK_EQ(toRaw(SensorId::TapDetector), 0x10);
  CHECK_EQ(toRaw(SensorId::StabilityClassifier), 0x13);
  CHECK_EQ(toRaw(SensorId::PersonalActivityClassifier), 0x1e);
}

TEST_CASE("types", "report classification") {
  CHECK_TRUE(isQuaternionReport(SensorId::RotationVector));
  CHECK_TRUE(isQuaternionReport(SensorId::GyroIntegratedRotationVector));
  CHECK_FALSE(isQuaternionReport(SensorId::AccelerometerCalibrated));

  CHECK_TRUE(isVectorReport(SensorId::Gravity));
  CHECK_TRUE(isVectorReport(SensorId::LinearAcceleration));
  CHECK_FALSE(isVectorReport(SensorId::StepCounter));

  CHECK_TRUE(isEventReport(SensorId::TapDetector));
  CHECK_FALSE(isEventReport(SensorId::RotationVector));
}

TEST_CASE("types", "names are stable and never empty") {
  for (std::uint8_t raw = 0x01; raw <= 0x2e; ++raw) {
    const SensorId id = sensorIdFromRaw(raw);
    const char* name = toString(id);
    CHECK_MSG(name != nullptr && name[0] != '\0', "empty name for raw id");
  }
  CHECK(std::string(toString(SensorAccuracy::High)) == "high");
  CHECK(std::string(toString(StabilityClass::OnTable)) == "on_table");
  CHECK(std::string(toString(ActivityState::Walking)) == "walking");
  CHECK(std::string(toString(OscillatorType::ExternalCrystal)) == "external_crystal");
  CHECK(std::string(toString(CalibrationStatus::Success)) == "success");
  CHECK(std::string(toString(AsyncEventKind::ShtpBadFragment)) == "shtp_bad_fragment");
}

TEST_CASE("types", "accuracy decodes from the two status bits") {
  CHECK_EQ(accuracyFromStatus(0x00), SensorAccuracy::Unreliable);
  CHECK_EQ(accuracyFromStatus(0x01), SensorAccuracy::Low);
  CHECK_EQ(accuracyFromStatus(0x02), SensorAccuracy::Medium);
  CHECK_EQ(accuracyFromStatus(0x03), SensorAccuracy::High);
  // The upper bits of the status byte encode the delay exponent, not accuracy.
  CHECK_EQ(accuracyFromStatus(0b111011), SensorAccuracy::High);
}

TEST_CASE("types", "vector and quaternion maths") {
  const Vector3 v{3.0, 4.0, 0.0};
  CHECK_NEAR(v.norm(), 5.0, 1e-12);
  CHECK_NEAR(v.squaredNorm(), 25.0, 1e-12);
  CHECK_NEAR(v.normalized().norm(), 1.0, 1e-12);

  const Vector3 zero;
  CHECK_NEAR(zero.normalized().norm(), 0.0, 1e-12);

  CHECK_TRUE(Vector3(1, 2, 3).isSane());
  CHECK_FALSE(Vector3(std::numeric_limits<double>::quiet_NaN(), 0, 0).isSane());

  const Quaternion q = Quaternion::Identity();
  CHECK_NEAR(q.norm(), 1.0, 1e-12);

  // Hamilton product of a unit quaternion with its conjugate is the identity.
  const Quaternion a = Quaternion{0.5, 0.5, 0.5, 0.5}.normalized();
  const Quaternion conj{a.w, -a.x, -a.y, -a.z};
  const Quaternion product = a * conj;
  CHECK_NEAR(std::abs(product.w) - 1.0, 0.0, 1e-9);
  CHECK_NEAR(product.x, 0.0, 1e-9);
  CHECK_NEAR(product.y, 0.0, 1e-9);
  CHECK_NEAR(product.z, 0.0, 1e-9);

  CHECK_NEAR(a.dot(a), 1.0, 1e-12);
  CHECK_FALSE(Quaternion{std::numeric_limits<double>::infinity(), 0, 0, 0}.isSane());
}

TEST_CASE("types", "Euler angle conversion of the identity is zero") {
  const auto e = toEulerDegrees(Quaternion::Identity());
  CHECK_NEAR(e.roll, 0.0, 1e-9);
  CHECK_NEAR(e.pitch, 0.0, 1e-9);
  CHECK_NEAR(e.yaw, 0.0, 1e-9);
}

TEST_CASE("types", "Euler angles can be expressed in either unit") {
  EulerAngles rad{0.0, 0.0, 3.14159265358979323846 / 2.0};
  const auto deg = rad.degrees();
  CHECK_NEAR(deg.yaw, 90.0, 1e-6);
  const auto back = deg.radians();
  CHECK_NEAR(back.yaw, 90.0 * EulerAngles::kDegToRad, 1e-9);
  CHECK_NEAR(EulerAngles::normalizeAngle(3.0 * 3.14159265358979) , 1.0 * 3.14159265358979, 1e-6);
}

TEST_CASE("types", "tap flags render and classify") {
  const TapFlags f(TapFlags::kZ | TapFlags::kZPositive | TapFlags::kDouble);
  CHECK_TRUE(f.hasZ());
  CHECK_TRUE(f.isPositiveDirection());
  CHECK_TRUE(f.isDoubleTap());
  CHECK_FALSE(f.hasX());
  CHECK_EQ(std::string(f.toString()), std::string("Z+,DOUBLE"));
  CHECK_EQ(std::string(TapFlags(0).toString()), std::string("none"));
}

TEST_CASE("types", "dynamic calibration mask encodes every documented flag") {
  DynamicCalibrationConfig cal;
  cal.accel = true;
  cal.gyro = true;
  cal.mag = true;
  cal.planar = false;
  cal.on_table = true;
  cal.zero_gyro_control = DynamicCalibrationConfig::ZeroGyroControl::OnTableClass;
  const std::uint8_t mask = cal.toCalMask();
  CHECK_EQ(mask & 0x01, 0x01);  // SH2_CAL_ACCEL
  CHECK_EQ(mask & 0x02, 0x02);  // SH2_CAL_GYRO
  CHECK_EQ(mask & 0x04, 0x04);  // SH2_CAL_MAG
  CHECK_EQ(mask & 0x10, 0x10);  // SH2_CAL_ON_TABLE

  const auto round = DynamicCalibrationConfig::fromCalMask(mask);
  CHECK_TRUE(round.accel);
  CHECK_TRUE(round.gyro);
  CHECK_TRUE(round.mag);
  CHECK_FALSE(round.planar);
  CHECK_TRUE(round.on_table);
  CHECK_EQ(static_cast<int>(round.zero_gyro_control),
           static_cast<int>(DynamicCalibrationConfig::ZeroGyroControl::OnTableClass));

  // Zero must round-trip to an entirely disabled engine.
  DynamicCalibrationConfig none;
  none.accel = none.gyro = none.mag = none.planar = none.on_table = false;
  none.zero_gyro_control = DynamicCalibrationConfig::ZeroGyroControl::Never;
  CHECK_EQ(DynamicCalibrationConfig::fromCalMask(none.toCalMask()).accel, false);
}

TEST_CASE("types", "AxesMask composes and is falsy when empty") {
  CHECK_FALSE(static_cast<bool>(AxesMask()));
  CHECK_TRUE(static_cast<bool>(AxesMask::all()));
  const auto m = AxesMask::axes(true, false, true);
  CHECK_TRUE(m.hasX());
  CHECK_FALSE(m.hasY());
  CHECK_TRUE(m.hasZ());
  CHECK_EQ(m.bits, static_cast<std::uint32_t>(AxesMask::kX | AxesMask::kZ));

  const auto pre = AxesMask(AxesMask::kAll | AxesMask::kSequencePre);
  CHECK_EQ(pre.bits & AxesMask::kSequencePre, static_cast<std::uint32_t>(AxesMask::kSequencePre));
}

TEST_CASE("types", "statistics reset clears every counter") {
  Statistics s;
  s.shtp_transfers_read = 12;
  s.sensor_events = 4;
  s.reset();
  CHECK_EQ(s.shtp_transfers_read, 0u);
  CHECK_EQ(s.sensor_events, 0u);
  CHECK_NEAR(s.eventRateHz(), 0.0, 1e-12);
}

TEST_CASE("types", "product id summary is human readable") {
  ProductIds ids;
  ids.num_entries = 1;
  ids.entries[0].part_number = 0x0000a809;
  ids.entries[0].version_major = 1;
  ids.entries[0].version_minor = 0;
  ids.entries[0].version_patch = 44;
  ids.entries[0].build_number = 12345;
  ids.entries[0].reset_cause = 2;
  const std::string s = ids.summary();
  CHECK_TRUE(s.find("1.0.44") != std::string::npos);
  CHECK_TRUE(s.find("12345") != std::string::npos);
  CHECK_EQ(ids.entries[0].versionString(), std::string("1.0.44"));

  ProductIds empty;
  CHECK(std::string(empty.summary()).find("no product-id") != std::string::npos);
}

TEST_CASE("types", "stream operators render all components") {
  std::ostringstream os;
  os << Vector3(1.5, -2.5, 3.0) << ' ' << Quaternion(0.5, 0.5, 0.5, 0.5) << ' '
     << EulerAnglesDegrees(1, 2, 3);
  const std::string text = os.str();
  CHECK_TRUE(text.find("1.5") != std::string::npos);
  CHECK_TRUE(text.find("w=0.5") != std::string::npos);
  CHECK_TRUE(text.find("yaw=3") != std::string::npos);
}

TEST_CASE("types", "FRS record ids match the SH-2 reference manual") {
  CHECK_EQ(frs::kSystemOrientation, 0x2d3e);
  CHECK_EQ(frs::kDynamicCalibration, 0x1f1f);
  CHECK_EQ(frs::kStaticCalibrationAgm, 0x7979);
  CHECK_EQ(frs::kSerialNumber, 0x4b4b);
  CHECK_EQ(frs::kGyroIntegratedRvConfig, 0xa1a2);
}

TEST_CASE("types", "sample aggregates carry provenance") {
  QuaternionSample s;
  static_cast<SampleInfo&>(s) = SampleInfo{7, SensorAccuracy::High, Microseconds(1234),
                                           Nanoseconds(4321)};
  s.quaternion = Quaternion{1, 0, 0, 0};
  CHECK_EQ(s.sequence, 7u);
  CHECK_EQ(static_cast<int>(s.accuracy), static_cast<int>(SensorAccuracy::High));
  CHECK_EQ(s.device_timestamp.count(), 1234);
  CHECK_EQ(s.host_timestamp.count(), 4321);

  RawImuSample raw;
  raw.x = 1;
  raw.y = 2;
  raw.z = 3;
  CHECK_NEAR(raw.asVector().z, 3.0, 1e-12);

  ActivitySample act;
  act.confidence[6] = 200;
  CHECK_EQ(act.confidence[6], 200);
}
