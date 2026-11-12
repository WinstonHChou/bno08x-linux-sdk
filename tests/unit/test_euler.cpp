/*
 * tests/unit/test_euler.cpp - Quaternion to Euler conversion, checked two ways:
 * against an independent double-precision restatement of the aerospace ZYX
 * formulas the SDK publishes, and against the vendor euler.c formulas the SDK
 * exposes as the "hub convention".
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#include "unit_test.hpp"

#include <bno08x/types.hpp>

#include <cmath>
#include <vector>

using namespace bno08x;

namespace {

/// Independent restatement of the three CEVA formulas.
///
/// The reference evaluates in float exactly like euler.c does: the CEVA helpers
/// take float arguments, so reproducing their rounding is what makes the check
/// meaningful - comparing a double against a float result near a singularity
/// (den == 0) would otherwise report a spurious mismatch of up to pi.
/// A mistaken argument order in the SDK wrapper still shows up as a mismatch,
/// because every formula reads the four components at a different position.
struct Reference {
  static double roll(double r, double i, double j, double k) {
    const float fr = static_cast<float>(r), fi = static_cast<float>(i);
    const float fj = static_cast<float>(j), fk = static_cast<float>(k);
    const float num = -2.0f * fi * fk + 2.0f * fr * fj;
    const float den = 2.0f * fr * fr + 2.0f * fk * fk - 1.0f;
    return static_cast<double>(std::atan2(static_cast<double>(num), static_cast<double>(den)));
  }
  static double pitch(double r, double i, double j, double k) {
    const float fr = static_cast<float>(r), fi = static_cast<float>(i);
    const float fj = static_cast<float>(j), fk = static_cast<float>(k);
    float arg = 2.0f * fj * fk + 2.0f * fr * fi;
    if (arg > 1.0f) arg = 1.0f;
    if (arg < -1.0f) arg = -1.0f;
    return static_cast<double>(std::asin(static_cast<double>(arg)));
  }
  static double yaw(double r, double i, double j, double k) {
    const float fr = static_cast<float>(r), fi = static_cast<float>(i);
    const float fj = static_cast<float>(j), fk = static_cast<float>(k);
    const float num = 2.0f * fi * fj - 2.0f * fr * fk;
    const float den = 2.0f * fr * fr + 2.0f * fj * fj - 1.0f;
    return static_cast<double>(std::atan2(static_cast<double>(num), static_cast<double>(den)));
  }
};

/// The convention the SDK publishes: intrinsic ZYX, roll about X, pitch about
/// Y, yaw about Z, positive counter-clockwise looking down the positive axis.
struct Aerospace {
  static double roll(double w, double x, double y, double z) {
    return std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  }
  static double pitch(double w, double x, double y, double z) {
    double a = 2.0 * (w * y - z * x);
    if (a > 1.0) a = 1.0;
    if (a < -1.0) a = -1.0;
    return std::asin(a);
  }
  static double yaw(double w, double x, double y, double z) {
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  }
};

/// Quaternion built from a single-axis rotation, used to pin down which of the
/// two conventions maps to which physical rotation.
Quaternion rotationAbout(char axis, double angle) {
  const double half = angle * 0.5;
  const double c = std::cos(half);
  const double s = std::sin(half);
  if (axis == 'x') return Quaternion{c, s, 0.0, 0.0};
  if (axis == 'y') return Quaternion{c, 0.0, s, 0.0};
  return Quaternion{c, 0.0, 0.0, s};
}

struct QuaternionCase {
  double w, x, y, z;
};

/// Deliberately asymmetric inputs: every component differs, so swapping any two
/// of them changes all three outputs.
const std::vector<QuaternionCase> kCases = {
    {1.0, 0.0, 0.0, 0.0},
    {0.9238, 0.0, 0.0, 0.3827},
    {0.7071, 0.7071, 0.0, 0.0},
    {0.6533, 0.6533, 0.2706, 0.2706},
    {0.5, 0.5, 0.5, 0.5},
    {0.8756, 0.2677, 0.4017, 0.0638},
    {0.1234, -0.4567, 0.6789, -0.5612},
};

}  // namespace

TEST_CASE("euler", "identity quaternion maps to zero angles") {
  const auto e = toEulerRadians(Quaternion::Identity());
  CHECK_NEAR(e.roll, 0.0, 1e-9);
  CHECK_NEAR(e.pitch, 0.0, 1e-9);
  CHECK_NEAR(e.yaw, 0.0, 1e-9);
}

TEST_CASE("euler", "toEulerRadians matches the aerospace reference") {
  for (const auto& c : kCases) {
    const Quaternion q = Quaternion{c.w, c.x, c.y, c.z}.normalized();
    const auto got = toEulerRadians(q);
    CHECK_NEAR(got.roll, Aerospace::roll(q.w, q.x, q.y, q.z), 1e-12);
    CHECK_NEAR(got.pitch, Aerospace::pitch(q.w, q.x, q.y, q.z), 1e-12);
    CHECK_NEAR(got.yaw, Aerospace::yaw(q.w, q.x, q.y, q.z), 1e-12);
  }
}

TEST_CASE("euler", "single-axis rotations land on the expected angle") {
  // These are the checks that actually catch a sign or axis mix-up: a rotation
  // of theta about +Z must read as +theta yaw, and so on.
  for (double angle : {0.3, 1.0, -0.75}) {
    const auto about_z = toEulerRadians(rotationAbout('z', angle));
    CHECK_NEAR(about_z.yaw, angle, 1e-12);
    CHECK_NEAR(about_z.roll, 0.0, 1e-12);
    CHECK_NEAR(about_z.pitch, 0.0, 1e-12);

    const auto about_x = toEulerRadians(rotationAbout('x', angle));
    CHECK_NEAR(about_x.roll, angle, 1e-12);
    CHECK_NEAR(about_x.yaw, 0.0, 1e-12);

    const auto about_y = toEulerRadians(rotationAbout('y', angle));
    CHECK_NEAR(about_y.pitch, angle, 1e-12);
    CHECK_NEAR(about_y.roll, 0.0, 1e-12);
  }
}

TEST_CASE("euler", "hubEulerRadians preserves the vendor convention verbatim") {
  for (const auto& c : kCases) {
    const Quaternion q = Quaternion{c.w, c.x, c.y, c.z}.normalized();
    const auto hub = hubEulerRadians(q);
    CHECK_NEAR(hub.roll, Reference::roll(q.w, q.x, q.y, q.z), 1e-6);
    CHECK_NEAR(hub.pitch, Reference::pitch(q.w, q.x, q.y, q.z), 1e-6);
    CHECK_NEAR(hub.yaw, Reference::yaw(q.w, q.x, q.y, q.z), 1e-6);
  }

  // And here is why the two must not be confused: for a rotation about +Z the
  // hub reports a negated heading (it is a compass bearing), while its "pitch"
  // carries the rotation we call roll.
  const auto about_z = toEulerRadians(rotationAbout('z', 1.0));
  const auto hub_z = hubEulerRadians(rotationAbout('z', 1.0));
  CHECK_NEAR(about_z.yaw, 1.0, 1e-9);
  CHECK_NEAR(hub_z.yaw, -1.0, 1e-3);

  const auto about_x = toEulerRadians(rotationAbout('x', 1.0));
  const auto hub_x = hubEulerRadians(rotationAbout('x', 1.0));
  CHECK_NEAR(about_x.roll, 1.0, 1e-9);
  CHECK_NEAR(hub_x.pitch, 1.0, 1e-3);

  const auto about_y = toEulerRadians(rotationAbout('y', 1.0));
  const auto hub_y = hubEulerRadians(rotationAbout('y', 1.0));
  CHECK_NEAR(about_y.pitch, 1.0, 1e-9);
  CHECK_NEAR(hub_y.roll, 1.0, 1e-3);
}

TEST_CASE("euler", "quaternionFromEuler and toEulerRadians are inverses") {
  const std::vector<EulerAngles> angles = {
      {0.0, 0.0, 0.0}, {0.25, -0.1, 0.6}, {-0.7, 0.45, -1.2}, {1.1, 0.2, 3.0}};
  for (const auto& eu : angles) {
    const Quaternion q = quaternionFromEuler(eu);
    const auto back = toEulerRadians(q);
    CHECK_NEAR(back.roll, eu.roll, 1e-9);
    CHECK_NEAR(back.pitch, eu.pitch, 1e-9);
    CHECK_NEAR(back.yaw, EulerAngles::normalizeAngle(eu.yaw), 1e-9);
  }
}

TEST_CASE("euler", "a permutation of the components changes the result") {
  // Guards the argument order: (w, x, y, z) must not be swapped with (x, y, z, w).
  const Quaternion q{0.8756, 0.2677, 0.4017, 0.0638};
  const auto correct = toEulerRadians(q);
  const auto swapped = toEulerRadians(Quaternion{q.z, q.w, q.x, q.y});

  const double delta = std::abs(correct.roll - swapped.roll) +
                       std::abs(correct.pitch - swapped.pitch) +
                       std::abs(correct.yaw - swapped.yaw);
  CHECK_MSG(delta > 1e-3, "component permutation must change the Euler triple");
}

TEST_CASE("euler", "degrees and radians agree") {
  for (const auto& c : kCases) {
    const Quaternion q = Quaternion{c.w, c.x, c.y, c.z}.normalized();
    const auto rad = toEulerRadians(q);
    const auto deg = toEulerDegrees(q);
    CHECK_NEAR(deg.roll, rad.roll * 180.0 / 3.14159265358979323846, 1e-9);
    CHECK_NEAR(deg.pitch, rad.pitch * 180.0 / 3.14159265358979323846, 1e-9);
    CHECK_NEAR(deg.yaw, rad.yaw * 180.0 / 3.14159265358979323846, 1e-9);
  }
}

TEST_CASE("euler", "non-unit input is normalised before conversion") {
  const Quaternion scaled{2.0, 0.0, 0.0, 0.0};
  const auto from_scaled = toEulerRadians(scaled);
  const auto from_unit = toEulerRadians(Quaternion::Identity());
  CHECK_NEAR(from_scaled.yaw, from_unit.yaw, 1e-9);
  CHECK_NEAR(from_scaled.roll, from_unit.roll, 1e-9);
}

TEST_CASE("euler", "quaternionFromEuler produces a unit quaternion") {
  const EulerAngles eu{0.3, -0.2, 0.7};
  const Quaternion q = quaternionFromEuler(eu);
  CHECK_NEAR(q.norm(), 1.0, 1e-12);
  CHECK_TRUE(q.isSane());
}

TEST_CASE("euler", "SampleInfo based helpers agree with the free functions") {
  QuaternionSample s;
  static_cast<SampleInfo&>(s) = SampleInfo{};
  s.quaternion = Quaternion{0.6533, 0.6533, 0.2706, 0.2706}.normalized();

  const auto via_sample = s.eulerDegrees();
  const auto via_free = toEulerDegrees(s.quaternion);
  CHECK_NEAR(via_sample.roll, via_free.roll, 1e-12);
  CHECK_NEAR(via_sample.pitch, via_free.pitch, 1e-12);
  CHECK_NEAR(via_sample.yaw, via_free.yaw, 1e-12);
}
