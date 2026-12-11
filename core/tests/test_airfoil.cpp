#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/airfoil.hpp"
#include "ornithopter/math.hpp"

using namespace ornithopter;

TEST_CASE(airfoil, attached_flow_follows_the_lift_slope) {
  AirfoilParams params;
  const double alpha = degToRad(3.0);
  const AirfoilCoefficients c = evaluateAirfoil(params, alpha);
  CHECK_NEAR(c.cl, params.lift_slope * alpha, 0.02 * params.lift_slope * alpha);
  CHECK_NEAR(c.cd, params.cd0 + params.induced_drag_factor * c.cl * c.cl, 2e-3);
  CHECK(c.separation < 0.01);
  CHECK_NEAR(c.cp, 0.25, 0.01);
}

TEST_CASE(airfoil, symmetric_section_is_antisymmetric_in_lift) {
  AirfoilParams params;
  for (double degrees = 1.0; degrees < 180.0; degrees += 7.0) {
    const AirfoilCoefficients positive = evaluateAirfoil(params, degToRad(degrees));
    const AirfoilCoefficients negative = evaluateAirfoil(params, degToRad(-degrees));
    CHECK_NEAR(positive.cl, -negative.cl, 1e-12);
    CHECK_NEAR(positive.cd, negative.cd, 1e-12);
  }
}

TEST_CASE(airfoil, plate_normal_to_the_flow) {
  AirfoilParams params;
  const AirfoilCoefficients c = evaluateAirfoil(params, 0.5 * kPi);
  CHECK_NEAR(c.cl, 0.0, 1e-9);
  CHECK_NEAR(c.cd, params.cd0 + params.cn_separated, 1e-9);
  CHECK_NEAR(c.cp, 0.5, 1e-9);
  CHECK(c.separation > 0.999);
}

TEST_CASE(airfoil, smooth_bounded_and_periodic_over_the_full_circle) {
  AirfoilParams params;
  double previous_cl = evaluateAirfoil(params, -kPi).cl;
  double previous_cd = evaluateAirfoil(params, -kPi).cd;
  double max_cl = 0.0;
  double alpha_of_max = 0.0;
  for (int step = 1; step <= 3600; ++step) {
    const double alpha = -kPi + kTwoPi * step / 3600.0;
    const AirfoilCoefficients c = evaluateAirfoil(params, alpha);
    CHECK(std::isfinite(c.cl) && std::isfinite(c.cd));
    CHECK(c.cd >= 0.0);
    CHECK(std::fabs(c.cl - previous_cl) < 0.02);  // no jump between 0.1 deg steps
    CHECK(std::fabs(c.cd - previous_cd) < 0.02);
    if (c.cl > max_cl) {
      max_cl = c.cl;
      alpha_of_max = alpha;
    }
    previous_cl = c.cl;
    previous_cd = c.cd;
  }
  // Periodic: the same coefficients one full turn later.
  CHECK_NEAR(evaluateAirfoil(params, 0.4).cl, evaluateAirfoil(params, 0.4 + kTwoPi).cl, 1e-9);
  CHECK_NEAR(evaluateAirfoil(params, -kPi).cl, evaluateAirfoil(params, kPi).cl, 1e-9);
  // Maximum lift near the stall angle, in the range of thin plates / membranes.
  CHECK_VALUE(max_cl > 0.8 && max_cl < 1.6, max_cl);
  CHECK_VALUE(alpha_of_max > degToRad(8.0) && alpha_of_max < degToRad(50.0), radToDeg(alpha_of_max));
}

TEST_CASE(airfoil, camber_shifts_the_zero_lift_angle) {
  AirfoilParams params;
  params.alpha_zero_lift = degToRad(-3.0);
  CHECK_NEAR(evaluateAirfoil(params, degToRad(-3.0)).cl, 0.0, 1e-9);
  CHECK(evaluateAirfoil(params, 0.0).cl > 0.2);
}

TEST_CASE(airfoil, finite_wing_lift_slope_limits) {
  CHECK_NEAR(finiteWingLiftSlope(1e6), kTwoPi, 1e-3);
  CHECK_NEAR(finiteWingLiftSlope(0.2), 0.5 * kPi * 0.2, 0.02);
  CHECK_VALUE(finiteWingLiftSlope(8.7) > 4.8 && finiteWingLiftSlope(8.7) < 5.2, finiteWingLiftSlope(8.7));
  CHECK_NEAR(finiteWingLiftSlope(0.0), 0.0, 0.0);
}

TEST_CASE(airfoil, lost_leading_edge_suction_turns_the_resultant_normal_to_the_chord) {
  AirfoilParams plate;
  plate.lift_slope = 5.0;
  plate.cd0 = 0.0;
  plate.induced_drag_factor = 0.0;
  plate.alpha_stall = degToRad(40.0);  // keeps the flow attached at the angles below
  plate.stall_blend = degToRad(2.0);
  for (double alpha_deg : {-8.0, 3.0, 9.0}) {
    const double alpha = degToRad(alpha_deg);
    const double potential_lift = plate.lift_slope * alpha;

    // Full suction (round nose): pure lift, the resultant is normal to the wind.
    plate.suction_efficiency = 1.0;
    const AirfoilCoefficients round_nose = evaluateAirfoil(plate, alpha);
    CHECK_NEAR(round_nose.cl, potential_lift, 1e-6);
    CHECK_NEAR(round_nose.cd, 0.0, 1e-6);

    // No suction (sharp plate): nothing acts along the chord, the normal force is the potential one,
    // and the wind sees it as drag CL * tan(alpha).
    plate.suction_efficiency = 0.0;
    const AirfoilCoefficients sharp = evaluateAirfoil(plate, alpha);
    const double along_chord = sharp.cl * std::sin(alpha) - sharp.cd * std::cos(alpha);  // forward positive
    const double normal = sharp.cl * std::cos(alpha) + sharp.cd * std::sin(alpha);
    CHECK_NEAR(along_chord, 0.0, 1e-6);
    CHECK_NEAR(normal, potential_lift * std::cos(alpha), 1e-6);
    CHECK_NEAR(sharp.cd, sharp.cl * std::tan(alpha), 1e-6);
    CHECK(sharp.cd > 0.0);

    // In between the lost part scales with (1 - efficiency).
    plate.suction_efficiency = 0.5;
    CHECK_NEAR(evaluateAirfoil(plate, alpha).cd, 0.5 * sharp.cd, 1e-6);
  }
  // The efficiency is clamped to 0 .. 1.
  plate.suction_efficiency = 3.0;
  CHECK_NEAR(evaluateAirfoil(plate, degToRad(5.0)).cd, 0.0, 1e-6);
}
