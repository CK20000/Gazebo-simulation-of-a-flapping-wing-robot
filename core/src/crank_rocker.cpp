#include "ornithopter/crank_rocker.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "ornithopter/math.hpp"

namespace ornithopter {

namespace {

double interiorAngleAtHinge(const CrankRockerGeometry& g, double crank_pin_to_lever_joint_distance) {
  // Triangle O-H-P with |OH| = d, |HP| = a and |OP| given: angle at H.
  const double cosine = (g.ground_length * g.ground_length + g.rocker_length * g.rocker_length -
                         crank_pin_to_lever_joint_distance * crank_pin_to_lever_joint_distance) /
                        (2.0 * g.ground_length * g.rocker_length);
  return std::acos(clampValue(cosine, -1.0, 1.0));
}

}  // namespace

CrankRocker::CrankRocker(const CrankRockerGeometry& geometry) : geometry_(geometry) {
  const double r = geometry.crank_radius;
  const double l = geometry.coupler_length;
  const double a = geometry.rocker_length;
  const double d = geometry.ground_length;
  if (!(r > 0.0 && l > 0.0 && a > 0.0 && d > 0.0)) {
    throw std::invalid_argument("CrankRocker: all link lengths must be positive");
  }
  // The crank can turn fully when the pushrod/lever pair can span every hinge-to-pin distance d-r .. d+r.
  const double margin = 1e-9;
  if (!(r < d && std::fabs(a - l) < d - r - margin && d + r < a + l - margin)) {
    throw std::invalid_argument("CrankRocker: the lengths do not form a crank-rocker");
  }

  // Dead centres: crank and pushrod in line, |OP| = l + r (extended) and l - r (folded).
  const double angle_extended = interiorAngleAtHinge(geometry, l + r);
  const double angle_folded = interiorAngleAtHinge(geometry, l - r);
  amplitude_ = 0.5 * (angle_extended - angle_folded);
  // With the lever joint kept on the +y side of the ground line, its direction seen from the hinge
  // is pi - (interior angle).
  mid_direction_ = kPi - 0.5 * (angle_extended + angle_folded);

  const auto transmission = [&](double hinge_to_pin) {
    const double cosine = (l * l + a * a - hinge_to_pin * hinge_to_pin) / (2.0 * l * a);
    return std::acos(clampValue(cosine, -1.0, 1.0));
  };
  const double near = transmission(d - r);
  const double far = transmission(d + r);
  min_transmission_angle_ = std::min(std::min(near, far), std::min(kPi - near, kPi - far));
}

CrankRockerGeometry CrankRocker::designSymmetric(double amplitude, double crank_radius, double rocker_length) {
  const double lever_swing = rocker_length * std::sin(amplitude);
  if (!(amplitude > 0.0 && amplitude < 0.5 * kPi && crank_radius > 0.0 && lever_swing > crank_radius)) {
    throw std::invalid_argument("CrankRocker::designSymmetric: need rocker_length * sin(amplitude) > crank_radius");
  }
  // Symmetric swing about the perpendicular position:
  //   l * r = a * d * sin(A)   and   l^2 + r^2 = d^2 + a^2
  const double k = lever_swing / crank_radius;
  CrankRockerGeometry geometry;
  geometry.crank_radius = crank_radius;
  geometry.rocker_length = rocker_length;
  geometry.ground_length =
      std::sqrt((rocker_length * rocker_length - crank_radius * crank_radius) / (k * k - 1.0));
  geometry.coupler_length = k * geometry.ground_length;
  return geometry;
}

CrankRockerGeometry CrankRocker::designForHinge(double amplitude, double rocker_length, double ground_length) {
  if (!(amplitude > 0.0 && amplitude < 0.5 * kPi && rocker_length > 0.0 && ground_length > 0.0)) {
    throw std::invalid_argument("CrankRocker::designForHinge: need 0 < amplitude < pi/2 and positive lengths");
  }
  // l * r = a * d * sin(A) and l^2 + r^2 = d^2 + a^2 give (l + r)^2 and (l - r)^2 directly.
  const double product = rocker_length * ground_length * std::sin(amplitude);
  const double squares = rocker_length * rocker_length + ground_length * ground_length;
  const double sum = std::sqrt(squares + 2.0 * product);
  const double difference = std::sqrt(std::max(squares - 2.0 * product, 0.0));
  CrankRockerGeometry geometry;
  geometry.rocker_length = rocker_length;
  geometry.ground_length = ground_length;
  geometry.coupler_length = 0.5 * (sum + difference);
  geometry.crank_radius = 0.5 * (sum - difference);
  return geometry;
}

double CrankRocker::rawRockerDirection(double crank_angle) const {
  const double r = geometry_.crank_radius;
  const double l = geometry_.coupler_length;
  const double a = geometry_.rocker_length;
  const double d = geometry_.ground_length;
  // Crank shaft O at the origin, hinge H at (d, 0), crank pin C.
  const double pin_x = r * std::cos(crank_angle) - d;  // relative to H
  const double pin_y = r * std::sin(crank_angle);
  const double hinge_to_pin = std::sqrt(pin_x * pin_x + pin_y * pin_y);
  const double direction_to_pin = std::atan2(pin_y, pin_x);
  const double cosine = (a * a + hinge_to_pin * hinge_to_pin - l * l) / (2.0 * a * hinge_to_pin);
  const double angle_at_hinge = std::acos(clampValue(cosine, -1.0, 1.0));
  return direction_to_pin - angle_at_hinge;  // lever joint P on the +y side
}

double CrankRocker::rockerAngle(double crank_angle) const {
  return wrapPi(rawRockerDirection(crank_angle) - mid_direction_);
}

double CrankRocker::ratio(double crank_angle) const {
  const double r = geometry_.crank_radius;
  const double a = geometry_.rocker_length;
  const double d = geometry_.ground_length;
  const double direction = rawRockerDirection(crank_angle);
  const double joint_x = d + a * std::cos(direction);
  const double joint_y = a * std::sin(direction);
  const double pin_x = r * std::cos(crank_angle);
  const double pin_y = r * std::sin(crank_angle);
  const double rod_x = joint_x - pin_x;
  const double rod_y = joint_y - pin_y;
  // Differentiating |P - C|^2 = l^2:  a (P-C).t_rocker d(rocker) = r (P-C).t_crank d(crank)
  const double numerator = r * (rod_x * -std::sin(crank_angle) + rod_y * std::cos(crank_angle));
  const double denominator = a * (rod_x * -std::sin(direction) + rod_y * std::cos(direction));
  if (std::fabs(denominator) < 1e-15) {
    return 0.0;
  }
  return numerator / denominator;
}

double CrankRocker::ratioDerivative(double crank_angle) const {
  const double step = 1e-4;
  return (ratio(crank_angle + step) - ratio(crank_angle - step)) / (2.0 * step);
}

double CrankRocker::crankAngleNear(double rocker_angle) const {
  const int samples = 720;
  double best_angle = 0.0;
  double best_error = 1e300;
  for (int index = 0; index < samples; ++index) {
    const double candidate = kTwoPi * index / samples;
    const double error = std::fabs(rockerAngle(candidate) - rocker_angle);
    if (error < best_error) {
      best_error = error;
      best_angle = candidate;
    }
  }
  // Polish the coarse result with a few Newton steps (skipped near the dead centres, where the
  // ratio vanishes).
  double refined = best_angle;
  for (int iteration = 0; iteration < 6; ++iteration) {
    const double slope = ratio(refined);
    if (std::fabs(slope) < 1e-3) {
      break;
    }
    const double correction = (rockerAngle(refined) - rocker_angle) / slope;
    refined -= clampValue(correction, -0.02, 0.02);
  }
  if (std::fabs(rockerAngle(refined) - rocker_angle) < best_error) {
    best_angle = refined;
  }
  return best_angle;
}

}  // namespace ornithopter
