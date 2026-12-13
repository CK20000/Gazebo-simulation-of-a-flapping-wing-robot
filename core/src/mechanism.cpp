#include "ornithopter/mechanism.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "ornithopter/math.hpp"

namespace ornithopter {

namespace {

double angleBetween(double ux, double uy, double vx, double vy) {
  const double nu = std::sqrt(ux * ux + uy * uy);
  const double nv = std::sqrt(vx * vx + vy * vy);
  if (nu < 1e-15 || nv < 1e-15) {
    return 0.0;
  }
  return std::acos(clampValue((ux * vx + uy * vy) / (nu * nv), -1.0, 1.0));
}

/// Angle travelled from `from` to `to` in the positive sense, in [0, 2 pi).
double forwardAngle(double from, double to) {
  double difference = std::fmod(to - from, kTwoPi);
  if (difference < 0.0) {
    difference += kTwoPi;
  }
  return difference;
}

}  // namespace

// ------------------------------------------------------------------------------------------- WingLinkage

void WingLinkage::analyse(double lever_angle) {
  lever_angle_ = lever_angle;
  // Sample a revolution: extremes of the lever direction (unwrapped around its direction at crank
  // angle 0, the lever swings less than half a turn), transmission angle, force factor.
  const double reference = leverDirection(0.0);
  const auto relative = [&](double psi) { return wrapPi(leverDirection(psi) - reference); };
  const int samples = 3600;
  double low = 1e300;
  double high = -1e300;
  min_transmission_ = kPi;
  max_force_per_torque_ = 0.0;
  for (int k = 0; k < samples; ++k) {
    const double psi = kTwoPi * k / samples;
    const double angle = relative(psi);
    if (angle < low) {
      low = angle;
      crank_at_min_ = psi;
    }
    if (angle > high) {
      high = angle;
      crank_at_max_ = psi;
    }
    const double mu = transmissionAngle(psi);
    min_transmission_ = std::min(min_transmission_, std::min(mu, kPi - mu));
    // A hinge torque T is carried by a pushrod force F = T / arm.
    const double arm = pushrodLeverArm(psi);
    if (arm > 1e-12) {
      max_force_per_torque_ = std::max(max_force_per_torque_, 1.0 / arm);
    }
  }
  // Refine the extremes (golden-section search in a small bracket).
  const auto refine = [&](double centre, bool maximum) {
    double lower = centre - kTwoPi / samples;
    double upper = centre + kTwoPi / samples;
    for (int iteration = 0; iteration < 40; ++iteration) {
      const double m1 = lower + (upper - lower) * 0.381966;
      const double m2 = lower + (upper - lower) * 0.618034;
      if ((relative(m1) > relative(m2)) == maximum) {
        upper = m2;
      } else {
        lower = m1;
      }
    }
    return 0.5 * (lower + upper);
  };
  crank_at_max_ = refine(crank_at_max_, true);
  crank_at_min_ = refine(crank_at_min_, false);
  direction_max_ = reference + relative(crank_at_max_);
  direction_min_ = reference + relative(crank_at_min_);
  angle_max_ = direction_max_ - lever_angle_;
  angle_min_ = direction_min_ - lever_angle_;
  crank_at_max_ = forwardAngle(0.0, crank_at_max_);
  crank_at_min_ = forwardAngle(0.0, crank_at_min_);
  const double downstroke = forwardAngle(crank_at_max_, crank_at_min_);  // top -> bottom with the crank turning +
  const double upstroke = kTwoPi - downstroke;
  downstroke_ratio_ = upstroke > 1e-12 ? downstroke / upstroke : 1.0;
}

double WingLinkage::wingAngle(double crank_angle) const {
  // Measured from the middle of the stroke, so the result is continuous over the whole swing.
  const double middle = 0.5 * (direction_min_ + direction_max_);
  return middle - lever_angle_ + wrapPi(leverDirection(crank_angle) - middle);
}

double WingLinkage::crankAngleNear(double wing_angle) const {
  const int samples = 720;
  double best_angle = 0.0;
  double best_error = 1e300;
  for (int index = 0; index < samples; ++index) {
    const double candidate = kTwoPi * index / samples;
    const double error = std::fabs(wingAngle(candidate) - wing_angle);
    if (error < best_error) {
      best_error = error;
      best_angle = candidate;
    }
  }
  double refined = best_angle;
  for (int iteration = 0; iteration < 6; ++iteration) {
    const double slope = ratio(refined);
    if (std::fabs(slope) < 1e-3) {
      break;
    }
    refined -= clampValue((wingAngle(refined) - wing_angle) / slope, -0.02, 0.02);
  }
  if (std::fabs(wingAngle(refined) - wing_angle) < best_error) {
    best_angle = refined;
  }
  return best_angle;  // not wrapped: a value just below zero starts the first revolution (v2 convention)
}

// ----------------------------------------------------------------------------------------------- FourBar

FourBar::FourBar(const FourBarGeometry& geometry) : geometry_(geometry) {
  const double r = geometry.crank_radius;
  const double l = geometry.coupler_length;
  const double a = geometry.rocker_length;
  const double d = std::hypot(geometry.hinge_u, geometry.hinge_v);
  if (!(r > 0.0 && l > 0.0 && a > 0.0 && d > 0.0)) {
    throw std::invalid_argument("FourBar: all lengths must be positive");
  }
  // The crank turns fully when the pushrod and lever can span every hinge-to-pin distance d-r .. d+r.
  const double margin = 1e-9;
  if (!(r < d && std::fabs(a - l) < d - r - margin && d + r < a + l - margin)) {
    throw std::invalid_argument("FourBar: the lengths do not form a crank-rocker (the crank cannot turn fully)");
  }
  if (geometry_.branch == 0) {
    geometry_.branch = 1;
  }
  analyse(geometry_.lever_angle);
}

void FourBar::points(double crank_angle, double& pin_u, double& pin_v, double& joint_u, double& joint_v) const {
  const double r = geometry_.crank_radius;
  const double l = geometry_.coupler_length;
  const double a = geometry_.rocker_length;
  pin_u = r * std::cos(crank_angle);
  pin_v = r * std::sin(crank_angle);
  // Circle intersection: P with |P - H| = a and |P - C| = l.
  const double dx = pin_u - geometry_.hinge_u;
  const double dy = pin_v - geometry_.hinge_v;
  const double distance = std::sqrt(dx * dx + dy * dy);
  const double direction = std::atan2(dy, dx);
  const double cosine = (a * a + distance * distance - l * l) / (2.0 * a * std::max(distance, 1e-15));
  const double beta = std::acos(clampValue(cosine, -1.0, 1.0));
  const double theta = direction + static_cast<double>(geometry_.branch) * beta;
  joint_u = geometry_.hinge_u + a * std::cos(theta);
  joint_v = geometry_.hinge_v + a * std::sin(theta);
}

double FourBar::leverDirection(double crank_angle) const {
  double pin_u = 0.0;
  double pin_v = 0.0;
  double joint_u = 0.0;
  double joint_v = 0.0;
  points(crank_angle, pin_u, pin_v, joint_u, joint_v);
  return std::atan2(joint_v - geometry_.hinge_v, joint_u - geometry_.hinge_u);
}

double FourBar::ratio(double crank_angle) const {
  double pin_u = 0.0;
  double pin_v = 0.0;
  double joint_u = 0.0;
  double joint_v = 0.0;
  points(crank_angle, pin_u, pin_v, joint_u, joint_v);
  const double theta = std::atan2(joint_v - geometry_.hinge_v, joint_u - geometry_.hinge_u);
  const double rod_u = joint_u - pin_u;
  const double rod_v = joint_v - pin_v;
  // |P - C|^2 = l^2:  a (P-C).t_theta dtheta = r (P-C).t_psi dpsi
  const double numerator =
      geometry_.crank_radius * (rod_u * -std::sin(crank_angle) + rod_v * std::cos(crank_angle));
  const double denominator = geometry_.rocker_length * (rod_u * -std::sin(theta) + rod_v * std::cos(theta));
  if (std::fabs(denominator) < 1e-15) {
    return 0.0;
  }
  return numerator / denominator;
}

double FourBar::transmissionAngle(double crank_angle) const {
  double pin_u = 0.0;
  double pin_v = 0.0;
  double joint_u = 0.0;
  double joint_v = 0.0;
  points(crank_angle, pin_u, pin_v, joint_u, joint_v);
  return angleBetween(joint_u - pin_u, joint_v - pin_v, joint_u - geometry_.hinge_u, joint_v - geometry_.hinge_v);
}

double FourBar::pushrodLeverArm(double crank_angle) const {
  return geometry_.rocker_length * std::fabs(std::sin(transmissionAngle(crank_angle)));
}

// -------------------------------------------------------------------------------------------- PlaneCrank

PlaneCrank::PlaneCrank(const PlaneCrankGeometry& geometry) : geometry_(geometry) {
  const PlaneCrankGeometry& g = geometry_;
  if (!(g.crank_radius > 0.0 && g.coupler_length > 0.0 && g.rocker_length > 0.0)) {
    throw std::invalid_argument("PlaneCrank: crank radius, pushrod and lever must be positive");
  }
  if (geometry_.branch == 0) {
    geometry_.branch = 1;
  }
  // Assembly: |K / R| <= 1 at every crank angle (see leverDirection).
  for (int k = 0; k < 720; ++k) {
    const double psi = kTwoPi * k / 720.0;
    const double dx = g.lever_x - g.crank_radius * std::cos(psi);
    const double ay = g.hinge_y - g.pin_offset;
    const double bz = g.hinge_z - g.crank_radius * std::sin(psi);
    const double reach = std::hypot(ay, bz);
    const double k_value = (g.coupler_length * g.coupler_length - dx * dx - ay * ay - bz * bz -
                            g.rocker_length * g.rocker_length) / (2.0 * g.rocker_length);
    if (!(reach > 1e-9) || std::fabs(k_value) > reach * (1.0 - 1e-9)) {
      throw std::invalid_argument("PlaneCrank: the pushrod cannot reach the lever at every crank angle");
    }
  }
  analyse(geometry_.lever_angle);
}

double PlaneCrank::leverDirection(double crank_angle) const {
  // |P - C|^2 = l^2 with P = (x_l, y_h + a cos phi, z_h + a sin phi), C = (r cos psi, s, r sin psi):
  //   A cos phi + B sin phi = K,  A = y_h - s,  B = z_h - r sin psi,
  //   K = (l^2 - (x_l - r cos psi)^2 - A^2 - B^2 - a^2) / (2 a).
  const PlaneCrankGeometry& g = geometry_;
  const double dx = g.lever_x - g.crank_radius * std::cos(crank_angle);
  const double ay = g.hinge_y - g.pin_offset;
  const double bz = g.hinge_z - g.crank_radius * std::sin(crank_angle);
  const double reach = std::hypot(ay, bz);
  const double k_value =
      (g.coupler_length * g.coupler_length - dx * dx - ay * ay - bz * bz - g.rocker_length * g.rocker_length) /
      (2.0 * g.rocker_length);
  const double delta = std::atan2(bz, ay);
  return delta + static_cast<double>(g.branch) * std::acos(clampValue(k_value / std::max(reach, 1e-15), -1.0, 1.0));
}

void PlaneCrank::points(double crank_angle, double pin[3], double joint[3]) const {
  const PlaneCrankGeometry& g = geometry_;
  pin[0] = g.crank_radius * std::cos(crank_angle);
  pin[1] = g.pin_offset;
  pin[2] = g.crank_radius * std::sin(crank_angle);
  const double phi = leverDirection(crank_angle);
  joint[0] = g.lever_x;
  joint[1] = g.hinge_y + g.rocker_length * std::cos(phi);
  joint[2] = g.hinge_z + g.rocker_length * std::sin(phi);
}

double PlaneCrank::ratio(double crank_angle) const {
  // d/dt |P - C|^2 = 0:  (P - C).dP = (P - C).dC,  dP = a t_phi dphi,  dC = r t_psi dpsi.
  double pin[3];
  double joint[3];
  points(crank_angle, pin, joint);
  const double phi = leverDirection(crank_angle);
  const double rod[3] = {joint[0] - pin[0], joint[1] - pin[1], joint[2] - pin[2]};
  const double crank_tangent[3] = {-std::sin(crank_angle), 0.0, std::cos(crank_angle)};
  const double lever_tangent[3] = {0.0, -std::sin(phi), std::cos(phi)};
  const double numerator = geometry_.crank_radius *
                           (rod[0] * crank_tangent[0] + rod[1] * crank_tangent[1] + rod[2] * crank_tangent[2]);
  const double denominator = geometry_.rocker_length *
                             (rod[0] * lever_tangent[0] + rod[1] * lever_tangent[1] + rod[2] * lever_tangent[2]);
  if (std::fabs(denominator) < 1e-15) {
    return 0.0;
  }
  return numerator / denominator;
}

double PlaneCrank::transmissionAngle(double crank_angle) const {
  // Angle between the pushrod and the lever (both from the lever joint): 90 deg when the rod pushes
  // along the path of the joint.  The rod also leans fore and aft; only its component in the plane
  // of the lever turns the wing, which pushrodLeverArm() accounts for.
  double pin[3];
  double joint[3];
  points(crank_angle, pin, joint);
  const double rod[3] = {joint[0] - pin[0], joint[1] - pin[1], joint[2] - pin[2]};
  const double lever[3] = {0.0, joint[1] - geometry_.hinge_y, joint[2] - geometry_.hinge_z};
  const double dot_product = rod[0] * lever[0] + rod[1] * lever[1] + rod[2] * lever[2];
  const double rod_norm = std::sqrt(rod[0] * rod[0] + rod[1] * rod[1] + rod[2] * rod[2]);
  const double lever_norm = std::sqrt(lever[1] * lever[1] + lever[2] * lever[2]);
  return std::acos(clampValue(dot_product / std::max(rod_norm * lever_norm, 1e-15), -1.0, 1.0));
}

double PlaneCrank::pushrodLeverArm(double crank_angle) const {
  // Hinge torque = a * (F e . t_phi), e the unit vector along the rod, t_phi the path of the joint.
  double pin[3];
  double joint[3];
  points(crank_angle, pin, joint);
  const double phi = leverDirection(crank_angle);
  const double rod[3] = {joint[0] - pin[0], joint[1] - pin[1], joint[2] - pin[2]};
  const double rod_norm = std::sqrt(rod[0] * rod[0] + rod[1] * rod[1] + rod[2] * rod[2]);
  const double along = (rod[1] * -std::sin(phi) + rod[2] * std::cos(phi)) / std::max(rod_norm, 1e-15);
  return geometry_.rocker_length * std::fabs(along);
}

// ------------------------------------------------------------------------------------------ FlapMechanism

MechanismLayout parseMechanismLayout(const std::string& text) {
  if (text == "dual_crank" || text == "symmetric") {
    return MechanismLayout::kDualCrank;
  }
  if (text == "single_crank") {
    return MechanismLayout::kSingleCrank;
  }
  if (text == "plane_crank") {
    return MechanismLayout::kPlaneCrank;
  }
  throw std::invalid_argument("unknown mechanism layout \"" + text + "\" (dual_crank, single_crank or plane_crank)");
}

std::string mechanismLayoutName(MechanismLayout layout) {
  switch (layout) {
    case MechanismLayout::kSingleCrank:
      return "single_crank";
    case MechanismLayout::kPlaneCrank:
      return "plane_crank";
    case MechanismLayout::kDualCrank:
      break;
  }
  return "dual_crank";
}

FlapMechanism::FlapMechanism(const FourBarGeometry& left, MechanismLayout layout)
    : linkage_(std::make_shared<FourBar>(left)), layout_(layout) {
  if (layout_ == MechanismLayout::kPlaneCrank) {
    throw std::invalid_argument("FlapMechanism: the plane crank needs a PlaneCrankGeometry");
  }
}

FlapMechanism::FlapMechanism(const PlaneCrankGeometry& left)
    : linkage_(std::make_shared<PlaneCrank>(left)), layout_(MechanismLayout::kPlaneCrank) {}

const FourBar& FlapMechanism::fourBar() const {
  const FourBar* four_bar = dynamic_cast<const FourBar*>(linkage_.get());
  if (four_bar == nullptr) {
    throw std::logic_error("FlapMechanism::fourBar: this mechanism is a plane crank");
  }
  return *four_bar;
}

double FlapMechanism::sideCrankAngle(int side, double crank_angle) const {
  if (side == 1 && layout_ == MechanismLayout::kSingleCrank) {
    return kPi - crank_angle;
  }
  return crank_angle;
}

double FlapMechanism::wingAngle(int side, double crank_angle) const {
  return linkage_->wingAngle(sideCrankAngle(side, crank_angle));
}

double FlapMechanism::ratio(int side, double crank_angle) const {
  const double sign = (side == 1 && layout_ == MechanismLayout::kSingleCrank) ? -1.0 : 1.0;
  return sign * linkage_->ratio(sideCrankAngle(side, crank_angle));
}

double FlapMechanism::pushrodLeverArm(int side, double crank_angle) const {
  return linkage_->pushrodLeverArm(sideCrankAngle(side, crank_angle));
}

double FlapMechanism::phaseDifference() const {
  if (layout_ != MechanismLayout::kSingleCrank) {
    return 0.0;
  }
  // Crank angle at which each side reaches the top of its stroke.
  const double left_top = linkage_->crankAngleAtTop();
  // Right side: pi - psi = top  =>  psi = pi - top.  The right wing moves the other way round, so its
  // stroke runs backwards: compare the angles at which each wing passes the top.
  const double right_top = forwardAngle(0.0, kPi - linkage_->crankAngleAtTop());
  return wrapPi(right_top - left_top);
}

double FlapMechanism::crankAngleNear(double mean_angle) const {
  if (layout_ != MechanismLayout::kSingleCrank) {
    return linkage_->crankAngleNear(mean_angle);
  }
  const int samples = 720;
  double best_angle = 0.0;
  double best_error = 1e300;
  for (int index = 0; index < samples; ++index) {
    const double candidate = kTwoPi * index / samples;
    const double mean = 0.5 * (wingAngle(0, candidate) + wingAngle(1, candidate));
    const double error = std::fabs(mean - mean_angle);
    if (error < best_error) {
      best_error = error;
      best_angle = candidate;
    }
  }
  return best_angle;
}

FourBarGeometry designSymmetricFourBar(double amplitude, double rocker_length, double hinge_distance) {
  if (!(amplitude > 0.0 && amplitude < 0.5 * kPi && rocker_length > 0.0 && hinge_distance > 0.0)) {
    throw std::invalid_argument("designSymmetricFourBar: need 0 < amplitude < pi/2 and positive lengths");
  }
  // l r = a d sin(A) and l^2 + r^2 = d^2 + a^2 (v2, CrankRocker::designForHinge).
  const double product = rocker_length * hinge_distance * std::sin(amplitude);
  const double squares = rocker_length * rocker_length + hinge_distance * hinge_distance;
  const double sum = std::sqrt(squares + 2.0 * product);
  const double difference = std::sqrt(std::max(squares - 2.0 * product, 0.0));
  FourBarGeometry geometry;
  geometry.rocker_length = rocker_length;
  geometry.coupler_length = 0.5 * (sum + difference);
  geometry.crank_radius = 0.5 * (sum - difference);
  geometry.hinge_u = 0.0;
  geometry.hinge_v = hinge_distance;
  // The assembly of v2's CrankRocker (lever joint on the side that makes the wing dwell slightly
  // longer in the upper half of the stroke, mean wing angle +1.35 deg for the default design).
  geometry.branch = -1;
  geometry.lever_angle = 0.0;
  // Centre the stroke on zero wing angle.
  const FourBar four_bar(geometry);
  geometry.lever_angle = four_bar.midDirection();
  return geometry;
}

FourBarGeometry designFourBar(const FourBarTarget& target) {
  if (!(target.amplitude > 0.0 && target.amplitude < 1.4 && target.rocker_length > 0.0 &&
        target.downstroke_ratio > 0.5 && target.downstroke_ratio < 2.0)) {
    throw std::invalid_argument("designFourBar: amplitude, lever or downstroke ratio out of range");
  }
  const double d = std::hypot(target.hinge_u, target.hinge_v);
  if (!(d > 0.0)) {
    throw std::invalid_argument("designFourBar: the hinge must not sit on the crank centre");
  }
  // Start from the symmetric design for the same distance, then Newton on (r, l) for the swing and
  // the time ratio.  The branch with the lever pointing away from the crank side is used.
  FourBarGeometry geometry;
  geometry.rocker_length = target.rocker_length;
  geometry.hinge_u = target.hinge_u;
  geometry.hinge_v = target.hinge_v;
  geometry.branch = 1;
  {
    const double product = target.rocker_length * d * std::sin(target.amplitude);
    const double squares = target.rocker_length * target.rocker_length + d * d;
    const double sum = std::sqrt(squares + 2.0 * product);
    const double difference = std::sqrt(std::max(squares - 2.0 * product, 0.0));
    geometry.coupler_length = 0.5 * (sum + difference);
    geometry.crank_radius = 0.5 * (sum - difference);
  }
  const auto evaluate = [&](const FourBarGeometry& candidate, double& swing, double& log_ratio) {
    const FourBar four_bar(candidate);
    swing = four_bar.amplitude();
    log_ratio = std::log(four_bar.downstrokeRatio());
  };
  const double wanted_log_ratio = std::log(target.downstroke_ratio);
  for (int iteration = 0; iteration < 60; ++iteration) {
    double swing = 0.0;
    double log_ratio = 0.0;
    evaluate(geometry, swing, log_ratio);
    // The sense of rotation decides which half is the downstroke; the ratio of the other sense is
    // the inverse.  Choose the sense that is closer to the target at the start.
    if (iteration == 0 && std::fabs(-log_ratio - wanted_log_ratio) < std::fabs(log_ratio - wanted_log_ratio) &&
        std::fabs(log_ratio) > 1e-6) {
      geometry.branch = -geometry.branch;
      evaluate(geometry, swing, log_ratio);
    }
    const double e1 = swing - target.amplitude;
    const double e2 = log_ratio - wanted_log_ratio;
    if (std::fabs(e1) < 1e-7 && std::fabs(e2) < 1e-6) {
      break;
    }
    const double h = 1e-7;
    FourBarGeometry dr = geometry;
    dr.crank_radius += h;
    FourBarGeometry dl = geometry;
    dl.coupler_length += h;
    double s_r = 0.0;
    double q_r = 0.0;
    double s_l = 0.0;
    double q_l = 0.0;
    evaluate(dr, s_r, q_r);
    evaluate(dl, s_l, q_l);
    const double j11 = (s_r - swing) / h;
    const double j12 = (s_l - swing) / h;
    const double j21 = (q_r - log_ratio) / h;
    const double j22 = (q_l - log_ratio) / h;
    const double determinant = j11 * j22 - j12 * j21;
    if (std::fabs(determinant) < 1e-12) {
      throw std::invalid_argument("designFourBar: the target cannot be reached (singular design)");
    }
    double step_r = (-e1 * j22 + e2 * j12) / determinant;
    double step_l = (-e2 * j11 + e1 * j21) / determinant;
    const double limit = 0.2 * geometry.crank_radius;
    const double scale = std::max(1.0, std::max(std::fabs(step_r), std::fabs(step_l)) / limit);
    step_r /= scale;
    step_l /= scale;
    // Damped step that keeps a valid crank-rocker.
    double factor = 1.0;
    for (int attempt = 0; attempt < 30; ++attempt) {
      FourBarGeometry next = geometry;
      next.crank_radius += factor * step_r;
      next.coupler_length += factor * step_l;
      try {
        FourBar check(next);
        (void)check;
        geometry = next;
        break;
      } catch (const std::invalid_argument&) {
        factor *= 0.5;
      }
    }
  }
  const FourBar four_bar(geometry);
  if (std::fabs(four_bar.amplitude() - target.amplitude) > 1e-4 ||
      std::fabs(four_bar.downstrokeRatio() - target.downstroke_ratio) > 1e-3) {
    throw std::invalid_argument("designFourBar: no crank-rocker meets the target with this crank and hinge position");
  }
  geometry.lever_angle = 0.0;
  const FourBar unbiased(geometry);
  geometry.lever_angle = unbiased.midDirection() - target.mid_stroke;
  return geometry;
}

PlaneCrankGeometry designPlaneCrank(const PlaneCrankTarget& target) {
  if (!(target.amplitude > 0.0 && target.amplitude < 1.2 && target.rocker_length > 0.0)) {
    throw std::invalid_argument("designPlaneCrank: amplitude or lever out of range");
  }
  const double a = target.rocker_length;
  const double ay = target.hinge_y - target.pin_offset;
  // Swing (half the range of the lever direction) and smallest transmission angle of a candidate,
  // sampled coarsely; negative swing when the linkage does not assemble at every crank angle.
  int branch = 1;
  const auto evaluate = [&](double r, double l, double& transmission) {
    const int samples = 180;
    double low = 1e300;
    double high = -1e300;
    double reference = 0.0;
    transmission = kPi;
    for (int k = 0; k < samples; ++k) {
      const double psi = kTwoPi * k / samples;
      const double dx = target.lever_x - r * std::cos(psi);
      const double bz = target.hinge_z - r * std::sin(psi);
      const double reach = std::hypot(ay, bz);
      const double k_value = (l * l - dx * dx - ay * ay - bz * bz - a * a) / (2.0 * a);
      if (!(reach > 1e-12) || std::fabs(k_value) > reach * (1.0 - 1e-9)) {
        return -1.0;
      }
      const double phi = std::atan2(bz, ay) + static_cast<double>(branch) * std::acos(k_value / reach);
      if (k == 0) {
        reference = phi;
      }
      const double relative = wrapPi(phi - reference);
      low = std::min(low, relative);
      high = std::max(high, relative);
      // transmission angle between rod and lever at the joint
      const double joint[3] = {target.lever_x, target.hinge_y + a * std::cos(phi), target.hinge_z + a * std::sin(phi)};
      const double rod[3] = {joint[0] - r * std::cos(psi), joint[1] - target.pin_offset, joint[2] - r * std::sin(psi)};
      const double lever[2] = {a * std::cos(phi), a * std::sin(phi)};
      const double cosine = (rod[1] * lever[0] + rod[2] * lever[1]) /
                            std::max(std::sqrt(rod[0] * rod[0] + rod[1] * rod[1] + rod[2] * rod[2]) * a, 1e-15);
      const double mu = std::acos(clampValue(cosine, -1.0, 1.0));
      transmission = std::min(transmission, std::min(mu, kPi - mu));
    }
    return 0.5 * (high - low);
  };
  // Largest crank that assembles with pushrod l, then the crank that gives the amplitude (bisections).
  const auto radiusFor = [&](double l, double& transmission) {
    double t = 0.0;
    double ok = 0.0;
    double bad = 0.95 * a;
    if (evaluate(1e-4, l, t) < 0.0) {
      transmission = 0.0;
      return -1.0;
    }
    ok = 1e-4;
    if (evaluate(bad, l, t) >= 0.0) {
      ok = bad;
    } else {
      for (int iteration = 0; iteration < 40; ++iteration) {
        const double middle = 0.5 * (ok + bad);
        (evaluate(middle, l, t) >= 0.0 ? ok : bad) = middle;
      }
    }
    if (evaluate(ok, l, t) < target.amplitude) {
      transmission = 0.0;
      return -1.0;  // this pushrod cannot give the stroke
    }
    double low = 1e-4;
    double high = ok;
    for (int iteration = 0; iteration < 50; ++iteration) {
      const double middle = 0.5 * (low + high);
      (evaluate(middle, l, t) > target.amplitude ? high : low) = middle;
    }
    const double r = 0.5 * (low + high);
    evaluate(r, l, transmission);
    return r;
  };
  const double span = std::sqrt(target.lever_x * target.lever_x + std::pow(ay + a, 2) + target.hinge_z * target.hinge_z);
  // Both assemblies; the lever must point outboard of its hinge (else the two levers and pushrods
  // would cross in the plane of symmetry), then the better smallest transmission angle wins.
  double best_l = -1.0;
  double best_score = -1.0;
  int best_branch = 1;
  for (const int candidate_branch : {1, -1}) {
    branch = candidate_branch;
    for (int k = 0; k <= 40; ++k) {
      const double l = span * (0.5 + 0.03 * k);
      double transmission = 0.0;
      const double r = radiusFor(l, transmission);
      if (!(r > 0.0) || transmission <= best_score) {
        continue;
      }
      // direction of the lever at crank angle 0 and pi/2 decides inboard / outboard
      const double dx = target.lever_x - r;
      const double bz = target.hinge_z;
      const double reach = std::hypot(ay, bz);
      const double k_value = (l * l - dx * dx - ay * ay - bz * bz - a * a) / (2.0 * a);
      const double phi = std::atan2(bz, ay) + static_cast<double>(branch) * std::acos(clampValue(k_value / reach, -1.0, 1.0));
      if (target.hinge_y + a * std::cos(phi) <= target.hinge_y + 1e-6) {
        continue;  // lever pointing inboard
      }
      best_score = transmission;
      best_l = l;
      best_branch = candidate_branch;
    }
  }
  if (best_l < 0.0) {
    throw std::invalid_argument("designPlaneCrank: no linkage with an outboard lever reaches the amplitude with this hinge and lever");
  }
  branch = best_branch;
  const auto score = [&](double l) {
    double transmission = 0.0;
    return radiusFor(l, transmission) > 0.0 ? transmission : -1.0;
  };
  double lower = best_l - 0.03 * span;
  double upper = best_l + 0.03 * span;
  for (int iteration = 0; iteration < 30; ++iteration) {
    const double m1 = lower + (upper - lower) * 0.381966;
    const double m2 = lower + (upper - lower) * 0.618034;
    (score(m1) > score(m2) ? upper : lower) = (score(m1) > score(m2) ? m2 : m1);
  }
  PlaneCrankGeometry geometry;
  geometry.rocker_length = a;
  geometry.pin_offset = target.pin_offset;
  geometry.lever_x = target.lever_x;
  geometry.hinge_y = target.hinge_y;
  geometry.hinge_z = target.hinge_z;
  geometry.branch = branch;
  geometry.coupler_length = 0.5 * (lower + upper);
  double transmission = 0.0;
  geometry.crank_radius = radiusFor(geometry.coupler_length, transmission);
  if (!(geometry.crank_radius > 0.0)) {
    throw std::invalid_argument("designPlaneCrank: no linkage reaches the amplitude with this hinge and lever");
  }
  // Polish the amplitude with the full analysis (the coarse sampling can miss the extreme slightly).
  for (int iteration = 0; iteration < 4; ++iteration) {
    geometry.lever_angle = 0.0;
    const PlaneCrank trial(geometry);
    geometry.crank_radius *= std::sin(target.amplitude) / std::max(std::sin(trial.amplitude()), 1e-9);
  }
  geometry.lever_angle = 0.0;
  const PlaneCrank unbiased(geometry);
  geometry.lever_angle = unbiased.midDirection() - target.mid_stroke;
  return geometry;
}

}  // namespace ornithopter
