#include "mini_test.hpp"

#include <algorithm>
#include <cmath>

#include "ornithopter/crank_rocker.hpp"
#include "ornithopter/math.hpp"
#include "ornithopter/mechanism.hpp"

using namespace ornithopter;

TEST_CASE(mechanism, four_bar_reproduces_v2_crank_rocker) {
  // v2's design: +/-0.35 rad from a 16 mm lever and a 33.65 mm crank-to-hinge distance.
  const CrankRocker v2(CrankRocker::designForHinge(0.35, 0.016, 0.03365));
  const FourBar v3(designSymmetricFourBar(0.35, 0.016, 0.03365));
  CHECK_NEAR(v3.amplitude(), 0.35, 1e-6);
  CHECK_NEAR(v3.midStroke(), 0.0, 1e-6);
  // Same motion up to a phase: compare sorted samples and the mean wing angle (+1.35 deg for v2).
  double mean_v2 = 0.0;
  double mean_v3 = 0.0;
  std::vector<double> a;
  std::vector<double> b;
  for (int k = 0; k < 3600; ++k) {
    const double psi = kTwoPi * k / 3600.0;
    a.push_back(v2.rockerAngle(psi));
    b.push_back(v3.wingAngle(psi));
    mean_v2 += a.back() / 3600.0;
    mean_v3 += b.back() / 3600.0;
  }
  std::sort(a.begin(), a.end());
  std::sort(b.begin(), b.end());
  double largest = 0.0;
  for (std::size_t k = 0; k < a.size(); ++k) {
    largest = std::max(largest, std::fabs(a[k] - b[k]));
  }
  CHECK_VALUE(largest < 2e-3, largest);
  CHECK_NEAR(mean_v3, mean_v2, 1e-4);
  CHECK_NEAR(radToDeg(mean_v3), 1.35, 0.01);
  CHECK_NEAR(v3.minTransmissionAngle(), v2.minTransmissionAngle(), 1e-3);
  // The default geometry of the library is this design.
  const FourBar defaults{FourBarGeometry{}};
  CHECK_NEAR(defaults.amplitude(), 0.35, 1e-6);
  CHECK_NEAR(defaults.midStroke(), 0.0, 1e-6);
}

TEST_CASE(mechanism, ratio_is_the_derivative_of_the_wing_angle) {
  FourBarTarget target;
  target.amplitude = degToRad(30.0);
  target.mid_stroke = degToRad(6.0);
  target.downstroke_ratio = 1.15;
  target.rocker_length = 0.018;
  target.hinge_u = 0.004;
  target.hinge_v = 0.036;
  const FourBar four_bar(designFourBar(target));
  for (int k = 0; k < 72; ++k) {
    const double psi = kTwoPi * k / 72.0 + 0.013;
    const double h = 1e-6;
    const double numeric = (four_bar.wingAngle(psi + h) - four_bar.wingAngle(psi - h)) / (2.0 * h);
    CHECK_NEAR(four_bar.ratio(psi), numeric, 1e-5);
  }
}

TEST_CASE(mechanism, target_design_meets_stroke_bias_and_quick_return) {
  for (double ratio : {0.9, 1.0, 1.1, 1.25}) {
    for (double mid_deg : {0.0, 8.0}) {
      FourBarTarget target;
      target.amplitude = degToRad(28.0);
      target.mid_stroke = degToRad(mid_deg);
      target.downstroke_ratio = ratio;
      target.rocker_length = 0.016;
      target.hinge_u = 0.0;
      target.hinge_v = 0.034;
      const FourBar four_bar(designFourBar(target));
      CHECK_NEAR(four_bar.amplitude(), target.amplitude, 2e-4);
      CHECK_NEAR(four_bar.midStroke(), target.mid_stroke, 2e-4);
      CHECK_NEAR(four_bar.downstrokeRatio(), ratio, 2e-3);
      // The stroke really is there: sampled extremes.
      double high = -10.0;
      double low = 10.0;
      for (int k = 0; k < 720; ++k) {
        const double angle = four_bar.wingAngle(kTwoPi * k / 720.0);
        high = std::max(high, angle);
        low = std::min(low, angle);
      }
      CHECK_NEAR(high, target.mid_stroke + target.amplitude, 2e-3);
      CHECK_NEAR(low, target.mid_stroke - target.amplitude, 2e-3);
    }
  }
  FourBarTarget impossible;
  impossible.amplitude = 1.45;
  CHECK_THROWS(designFourBar(impossible));
}

TEST_CASE(mechanism, single_crank_flaps_the_wings_out_of_phase_dual_crank_does_not) {
  // Hinges 8.5 mm off the plane of symmetry, crank on the plane 32.6 mm below (v2-like): the two
  // pushrods lean to opposite sides and the wings flap with a phase difference of about 20 deg.
  FourBarGeometry geometry = designSymmetricFourBar(0.35, 0.016, 0.03365);
  geometry.hinge_u = 0.0085;
  geometry.hinge_v = std::sqrt(0.03365 * 0.03365 - 0.0085 * 0.0085);
  const FlapMechanism single(geometry, MechanismLayout::kSingleCrank);
  const FlapMechanism dual(geometry, MechanismLayout::kDualCrank);
  // Phase from the cross-correlation of the two wing angles.
  const auto phase = [](const FlapMechanism& mechanism) {
    double best = 0.0;
    double best_value = -1e300;
    for (int shift = -180; shift <= 180; ++shift) {
      double sum = 0.0;
      for (int k = 0; k < 360; ++k) {
        const double psi = degToRad(k);
        sum += mechanism.wingAngle(0, psi) * mechanism.wingAngle(1, psi + degToRad(shift));
      }
      if (sum > best_value) {
        best_value = sum;
        best = shift;
      }
    }
    return std::fabs(best);
  };
  CHECK_NEAR(phase(dual), 0.0, 0.5);
  const double single_phase = phase(single);
  CHECK_VALUE(single_phase > 10.0 && single_phase < 40.0, single_phase);
  // Both layouts give each wing the full stroke.
  for (int side : {0, 1}) {
    double high = -10.0;
    double low = 10.0;
    for (int k = 0; k < 720; ++k) {
      high = std::max(high, single.wingAngle(side, kTwoPi * k / 720.0));
      low = std::min(low, single.wingAngle(side, kTwoPi * k / 720.0));
    }
    CHECK_NEAR(high - low, 2.0 * single.fourBar().amplitude(), 1e-3);
  }
  // Ratio of the mirrored side is the derivative of its angle.
  const double psi = 1.234;
  const double h = 1e-6;
  CHECK_NEAR(single.ratio(1, psi), (single.wingAngle(1, psi + h) - single.wingAngle(1, psi - h)) / (2.0 * h), 1e-5);
}

TEST_CASE(mechanism, transmission_angle_and_pushrod_load) {
  const FourBar four_bar(designSymmetricFourBar(0.35, 0.016, 0.03365));
  double smallest = kPi;
  for (int k = 0; k < 3600; ++k) {
    const double mu = four_bar.transmissionAngle(kTwoPi * k / 3600.0);
    CHECK(mu > 0.0 && mu < kPi);
    smallest = std::min(smallest, std::min(mu, kPi - mu));
  }
  CHECK_NEAR(smallest, four_bar.minTransmissionAngle(), 1e-3);
  // F = T / (a sin(mu)): never less than 1 / a per unit torque.
  CHECK(four_bar.maxPushrodForcePerTorque() >= 1.0 / 0.016);
  CHECK_NEAR(four_bar.maxPushrodForcePerTorque(), 1.0 / (0.016 * std::sin(four_bar.minTransmissionAngle())), 0.5);
  // Bad geometry is rejected with an exception.
  FourBarGeometry broken;
  broken.crank_radius = 0.05;
  CHECK_THROWS(FourBar{broken});
}


namespace {

PlaneCrankTarget planeTarget() {
  PlaneCrankTarget target;
  target.amplitude = degToRad(20.0);
  target.mid_stroke = degToRad(4.0);
  target.rocker_length = 0.020;
  target.pin_offset = 0.005;
  target.lever_x = 0.0;
  target.hinge_y = 0.0085;
  target.hinge_z = 0.0336;
  return target;
}

}  // namespace

TEST_CASE(mechanism, plane_crank_closes_and_flaps_both_wings_alike) {
  const PlaneCrankGeometry geometry = designPlaneCrank(planeTarget());
  const PlaneCrank linkage(geometry);
  CHECK_NEAR(linkage.amplitude(), degToRad(20.0), 1e-4);
  CHECK_NEAR(linkage.midStroke(), degToRad(4.0), 1e-6);
  // The pushrod keeps its length (ball centre to ball centre) at every crank angle.
  for (int k = 0; k < 360; k += 7) {
    const double psi = degToRad(k);
    double pin[3];
    double joint[3];
    linkage.points(psi, pin, joint);
    const double length = std::sqrt((joint[0] - pin[0]) * (joint[0] - pin[0]) + (joint[1] - pin[1]) * (joint[1] - pin[1]) +
                                    (joint[2] - pin[2]) * (joint[2] - pin[2]));
    CHECK_NEAR(length, geometry.coupler_length, 1e-12);
    // the lever joint stays on its circle about the hinge, in its plane
    CHECK_NEAR(joint[0], geometry.lever_x, 1e-15);
    CHECK_NEAR(std::hypot(joint[1] - geometry.hinge_y, joint[2] - geometry.hinge_z), geometry.rocker_length, 1e-12);
  }
  // One crank shaft, crank arms on both sides of the keel: the wings move exactly alike.
  const FlapMechanism mechanism(geometry);
  CHECK(mechanism.layout() == MechanismLayout::kPlaneCrank);
  CHECK_NEAR(mechanism.phaseDifference(), 0.0, 1e-15);
  for (int k = 0; k < 360; k += 5) {
    const double psi = degToRad(k);
    CHECK_NEAR(mechanism.wingAngle(0, psi), mechanism.wingAngle(1, psi), 1e-15);
  }
  CHECK_THROWS(mechanism.fourBar());
}

TEST_CASE(mechanism, plane_crank_ratio_timing_and_force_factor) {
  const PlaneCrankGeometry geometry = designPlaneCrank(planeTarget());
  const PlaneCrank linkage(geometry);
  // ratio = d(wing angle)/d(crank angle)
  for (double psi : {0.1, 1.3, 2.9, 4.4, 5.8}) {
    const double h = 1e-6;
    CHECK_NEAR(linkage.ratio(psi), (linkage.wingAngle(psi + h) - linkage.wingAngle(psi - h)) / (2.0 * h), 1e-6);
  }
  // Lever plane through the crank axis: the pin's fore-aft motion is the same going up and down,
  // so down- and upstroke take equally long; a lever plane ahead of the crank makes a quick return.
  CHECK_NEAR(linkage.downstrokeRatio(), 1.0, 2e-3);
  PlaneCrankTarget offset = planeTarget();
  offset.lever_x = 0.012;
  const PlaneCrank skewed(designPlaneCrank(offset));
  CHECK(std::fabs(skewed.downstrokeRatio() - 1.0) > 0.01);
  // The design keeps the transmission well away from the dead points.
  CHECK_VALUE(linkage.minTransmissionAngle() > degToRad(45.0), radToDeg(linkage.minTransmissionAngle()));
  CHECK(linkage.maxPushrodForcePerTorque() >= 1.0 / geometry.rocker_length);
  // Virtual work: a pushrod force F along the rod gives the hinge torque F * arm.
  const double psi = 0.7;
  const double h = 1e-7;
  double pin0[3];
  double joint0[3];
  double pin1[3];
  double joint1[3];
  linkage.points(psi, pin0, joint0);
  linkage.points(psi + h, pin1, joint1);
  // displacement of the lever joint along the rod direction per radian of wing rotation = arm
  const double rod[3] = {joint0[0] - pin0[0], joint0[1] - pin0[1], joint0[2] - pin0[2]};
  const double rod_length = std::sqrt(rod[0] * rod[0] + rod[1] * rod[1] + rod[2] * rod[2]);
  const double along = ((joint1[0] - joint0[0]) * rod[0] + (joint1[1] - joint0[1]) * rod[1] + (joint1[2] - joint0[2]) * rod[2]) /
                       rod_length;
  const double wing_step = linkage.wingAngle(psi + h) - linkage.wingAngle(psi);
  CHECK_NEAR(std::fabs(along / wing_step), linkage.pushrodLeverArm(psi), 1e-6);
  // A pushrod too short to reach is rejected.
  PlaneCrankGeometry broken = geometry;
  broken.coupler_length = 0.005;
  CHECK_THROWS(PlaneCrank{broken});
}
