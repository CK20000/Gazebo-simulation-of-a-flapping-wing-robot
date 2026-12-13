#include "mini_test.hpp"

#include <cmath>
#include <vector>

#include "ornithopter/surface.hpp"

using namespace ornithopter;

namespace {

const double kRho = 1.23;

// Rectangular test wing in its link frame: x = chord (forward), y = normal (up), z = span.
// The root is at the origin and the quarter-chord line lies on the z axis.
SurfaceModel rectangularWing(double span, double chord, int strips) {
  const std::vector<PlanformStation> stations = {{0.0, chord, 0.25 * chord}, {1.0, chord, 0.25 * chord}};
  PlanformLayout layout;
  layout.root = Vec3{0.0, 0.0, 0.0};
  layout.span_axis = Vec3{0.0, 0.0, 1.0};
  layout.span_length = span;
  SurfaceModel model;
  model.geometry = buildSurfaceGeometry("test_wing", stations, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, strips);
  model.added_mass_factor = 0.0;
  return model;
}

}  // namespace

TEST_CASE(blade_element, steady_glide_gives_textbook_lift_and_drag) {
  const SurfaceModel wing = rectangularWing(1.0, 0.15, 10);
  const double speed = 8.0;
  const double alpha = degToRad(5.0);
  SurfaceMotion motion;
  // Moving forward and towards the lower side: the air meets the lower surface, alpha > 0.
  motion.linear_velocity = Vec3{speed * std::cos(alpha), -speed * std::sin(alpha), 0.0};
  const SurfaceLoads loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho, true);

  const AirfoilCoefficients expected = evaluateAirfoil(wing.airfoil, alpha);
  const double q_area = 0.5 * kRho * speed * speed * wing.geometry.area();
  const Vec3 velocity_direction = normalized(motion.linear_velocity);
  const Vec3 lift_direction{std::sin(alpha), std::cos(alpha), 0.0};  // normal to the velocity, upper side
  CHECK_NEAR(dot(lift_direction, velocity_direction), 0.0, 1e-12);
  CHECK_NEAR(dot(loads.force, lift_direction), q_area * expected.cl, 1e-9 * q_area);
  CHECK_NEAR(dot(loads.force, velocity_direction), -q_area * expected.cd, 1e-9 * q_area);
  CHECK_NEAR(loads.force.z, 0.0, 1e-12);
  CHECK_NEAR(wing.geometry.area(), 0.15, 1e-12);
  for (const StripLoad& strip : loads.strips) {
    CHECK_NEAR(strip.alpha, alpha, 1e-12);
    CHECK_NEAR(strip.speed, speed, 1e-12);
  }
}

TEST_CASE(blade_element, flap_rate_sets_the_local_angle_of_attack) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 10);
  const double speed = 6.0;
  const double flap_rate = 3.0;  // rad/s about +x: a wing along +z moves towards -y (its lower side)
  SurfaceMotion motion;
  motion.linear_velocity = Vec3{speed, 0.0, 0.0};
  motion.angular_velocity = Vec3{flap_rate, 0.0, 0.0};
  const SurfaceLoads loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho, true);
  REQUIRE(loads.strips.size() == wing.geometry.strips.size());
  for (std::size_t i = 0; i < loads.strips.size(); ++i) {
    const double radius = wing.geometry.strips[i].leading_edge.z;
    CHECK_NEAR(loads.strips[i].alpha, std::atan2(flap_rate * radius, speed), 1e-12);
    CHECK_NEAR(loads.strips[i].speed, std::hypot(speed, flap_rate * radius), 1e-12);
  }
  // Downstroke: the force on the wing points up (+y) and its hinge moment opposes the motion.
  CHECK(loads.force.y > 0.0);
  CHECK(loads.torque_about_origin.x < 0.0);
}

TEST_CASE(blade_element, lift_tilts_forward_on_both_strokes) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 10);
  for (double flap_rate : {2.0, -2.0}) {
    SurfaceMotion motion;
    motion.linear_velocity = Vec3{6.0, 0.0, 0.0};
    motion.angular_velocity = Vec3{flap_rate, 0.0, 0.0};
    const SurfaceLoads loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho, true);
    const StripLoad& tip = loads.strips.back();
    CHECK(std::fabs(tip.alpha) < wing.airfoil.alpha_stall);  // attached flow in this case
    CHECK(tip.lift.x > 0.0);                                  // thrust component of the lift
    CHECK(tip.drag.x < 0.0);
    // The vertical force changes sign with the stroke.
    CHECK(loads.force.y * flap_rate > 0.0);
  }
}

TEST_CASE(blade_element, symmetric_strokes_cancel_for_a_symmetric_wing) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 12);
  const double amplitude = 0.35;
  const double omega = kTwoPi * 4.0;
  const int samples = 400;
  double vertical_sum = 0.0;
  double vertical_peak = 0.0;
  for (int k = 0; k < samples; ++k) {
    const double phase = kTwoPi * (k + 0.5) / samples;
    const double angle = amplitude * std::sin(phase);
    SurfaceMotion motion;
    motion.orientation = Quat::fromAxisAngle(Vec3{1.0, 0.0, 0.0}, angle);
    motion.linear_velocity = Vec3{7.0, 0.0, 0.0};
    motion.angular_velocity = Vec3{amplitude * omega * std::cos(phase), 0.0, 0.0};
    const SurfaceLoads loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho);
    vertical_sum += loads.force.y;
    vertical_peak = std::max(vertical_peak, std::fabs(loads.force.y));
  }
  CHECK(vertical_peak > 0.5);                                   // large instantaneous forces ...
  CHECK_NEAR(vertical_sum / samples, 0.0, 1e-9 * vertical_peak);  // ... with zero mean at zero incidence
}

TEST_CASE(blade_element, strip_count_converges) {
  SurfaceMotion motion;
  motion.linear_velocity = Vec3{6.0, 0.0, 0.0};
  motion.angular_velocity = Vec3{4.0, 0.0, 0.0};
  const SurfaceLoads coarse = computeSurfaceLoads(rectangularWing(0.5, 0.12, 12), motion, Vec3{}, kRho);
  const SurfaceLoads fine = computeSurfaceLoads(rectangularWing(0.5, 0.12, 96), motion, Vec3{}, kRho);
  CHECK_NEAR(coarse.force.y, fine.force.y, 0.01 * std::fabs(fine.force.y));
  CHECK_NEAR(coarse.torque_about_origin.x, fine.torque_about_origin.x, 0.01 * std::fabs(fine.torque_about_origin.x));
}

TEST_CASE(blade_element, added_mass_opposes_normal_acceleration_only) {
  SurfaceModel wing = rectangularWing(0.5, 0.12, 10);
  wing.added_mass_factor = 1.0;
  const double added_mass = 0.25 * kPi * kRho * 0.12 * 0.12 * 0.5;

  SurfaceMotion normal_acceleration;
  normal_acceleration.linear_acceleration = Vec3{0.0, 30.0, 0.0};
  const SurfaceLoads normal = computeSurfaceLoads(wing, normal_acceleration, Vec3{}, kRho);
  CHECK_NEAR(normal.force.y, -added_mass * 30.0, 1e-12);
  CHECK_NEAR(normal.force.x, 0.0, 1e-12);
  CHECK_NEAR(normal.circulatory_force.norm(), 0.0, 1e-12);

  SurfaceMotion chordwise_acceleration;
  chordwise_acceleration.linear_acceleration = Vec3{30.0, 0.0, 0.0};
  CHECK_NEAR(computeSurfaceLoads(wing, chordwise_acceleration, Vec3{}, kRho).force.norm(), 0.0, 1e-12);

  // Angular acceleration about the hinge (x axis): torque = -(added inertia) * acceleration.
  SurfaceMotion flap_acceleration;
  flap_acceleration.angular_acceleration = Vec3{200.0, 0.0, 0.0};
  const SurfaceLoads flap = computeSurfaceLoads(wing, flap_acceleration, Vec3{}, kRho);
  double added_inertia = 0.0;
  for (const StripGeometry& strip : wing.geometry.strips) {
    const double strip_mass = 0.25 * kPi * kRho * strip.chord * strip.chord * strip.width;
    added_inertia += strip_mass * strip.leading_edge.z * strip.leading_edge.z;
  }
  CHECK_NEAR(flap.torque_about_origin.x, -added_inertia * 200.0, 1e-10);

  // The factor scales it; zero switches it off.
  wing.added_mass_factor = 0.5;
  CHECK_NEAR(computeSurfaceLoads(wing, normal_acceleration, Vec3{}, kRho).force.y, -0.5 * added_mass * 30.0, 1e-12);
}

TEST_CASE(blade_element, passive_twist_feathers_the_tip) {
  SurfaceModel wing = rectangularWing(0.5, 0.12, 10);
  wing.twist.rate_gain = 0.05;
  wing.twist.max_dynamic_twist = 0.3;

  SurfaceMotion upstroke;
  upstroke.linear_velocity = Vec3{6.0, 0.0, 0.0};
  upstroke.flap_rate = 4.0;  // tip up
  const SurfaceLoads up = computeSurfaceLoads(wing, upstroke, Vec3{}, kRho, true);
  for (std::size_t i = 0; i < up.strips.size(); ++i) {
    CHECK_NEAR(up.strips[i].twist, 0.05 * wing.geometry.strips[i].span_fraction * 4.0, 1e-12);
  }

  SurfaceMotion fast;
  fast.linear_velocity = Vec3{6.0, 0.0, 0.0};
  fast.flap_rate = -40.0;
  const SurfaceLoads clamped = computeSurfaceLoads(wing, fast, Vec3{}, kRho, true);
  CHECK_NEAR(clamped.strips.back().twist, -0.3, 1e-12);

  // Downstroke of a wing along +z: rotation about +x, "tip up" rate negative.  Feathering reduces
  // the angle of attack at the tip compared with the rigid wing.
  SurfaceModel rigid = wing;
  rigid.twist.rate_gain = 0.0;
  SurfaceMotion downstroke;
  downstroke.linear_velocity = Vec3{6.0, 0.0, 0.0};
  downstroke.angular_velocity = Vec3{4.0, 0.0, 0.0};
  downstroke.flap_rate = -4.0;
  const double alpha_rigid = computeSurfaceLoads(rigid, downstroke, Vec3{}, kRho, true).strips.back().alpha;
  const double alpha_twisted = computeSurfaceLoads(wing, downstroke, Vec3{}, kRho, true).strips.back().alpha;
  CHECK(alpha_rigid > 0.0);
  CHECK(alpha_twisted < alpha_rigid);
  CHECK_NEAR(alpha_twisted, alpha_rigid - 0.05 * wing.geometry.strips.back().span_fraction * 4.0, 0.01);
}

TEST_CASE(blade_element, only_the_velocity_relative_to_the_air_matters) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 8);
  SurfaceMotion moving;
  moving.linear_velocity = Vec3{7.0, -0.6, 0.3};
  const SurfaceLoads in_still_air = computeSurfaceLoads(wing, moving, Vec3{}, kRho);
  SurfaceMotion standing;
  const SurfaceLoads in_wind = computeSurfaceLoads(wing, standing, Vec3{-7.0, 0.6, -0.3}, kRho);
  CHECK_NEAR(in_still_air.force.x, in_wind.force.x, 1e-12);
  CHECK_NEAR(in_still_air.force.y, in_wind.force.y, 1e-12);
  CHECK_NEAR(in_still_air.torque_about_origin.x, in_wind.torque_about_origin.x, 1e-12);
}

TEST_CASE(blade_element, world_results_rotate_with_the_link) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 8);
  SurfaceMotion local;
  local.linear_velocity = Vec3{7.0, -0.8, 0.0};
  local.angular_velocity = Vec3{2.0, 0.0, 0.0};
  const SurfaceLoads reference = computeSurfaceLoads(wing, local, Vec3{}, kRho);

  const Quat turn = Quat::fromRpy(0.4, -0.7, 1.9);
  SurfaceMotion rotated;
  rotated.orientation = turn;
  rotated.linear_velocity = turn.rotate(local.linear_velocity);
  rotated.angular_velocity = turn.rotate(local.angular_velocity);
  const SurfaceLoads turned = computeSurfaceLoads(wing, rotated, Vec3{}, kRho);
  const Vec3 expected_force = turn.rotate(reference.force);
  const Vec3 expected_torque = turn.rotate(reference.torque_about_origin);
  CHECK_NEAR(turned.force.x, expected_force.x, 1e-10);
  CHECK_NEAR(turned.force.y, expected_force.y, 1e-10);
  CHECK_NEAR(turned.force.z, expected_force.z, 1e-10);
  CHECK_NEAR(turned.torque_about_origin.x, expected_torque.x, 1e-10);
  CHECK_NEAR(turned.torque_about_origin.y, expected_torque.y, 1e-10);
  CHECK_NEAR(turned.torque_about_origin.z, expected_torque.z, 1e-10);
}

TEST_CASE(blade_element, torque_is_the_sum_of_strip_moments) {
  SurfaceModel wing = rectangularWing(0.5, 0.12, 9);
  wing.added_mass_factor = 0.0;
  SurfaceMotion motion;
  motion.linear_velocity = Vec3{6.0, -1.0, 0.0};
  motion.angular_velocity = Vec3{3.0, 0.5, 0.0};
  const SurfaceLoads loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho, true);
  Vec3 torque{};
  Vec3 force{};
  for (const StripLoad& strip : loads.strips) {
    force += strip.lift + strip.drag;
    torque += cross(strip.application_point, strip.lift + strip.drag);
  }
  CHECK_NEAR((force - loads.force).norm(), 0.0, 1e-12);
  CHECK_NEAR((torque - loads.torque_about_origin).norm(), 0.0, 1e-12);
}

TEST_CASE(blade_element, no_air_speed_no_force_and_no_nan) {
  const SurfaceModel wing = rectangularWing(0.5, 0.12, 8);
  const SurfaceLoads loads = computeSurfaceLoads(wing, SurfaceMotion{}, Vec3{}, kRho);
  CHECK_NEAR(loads.force.norm(), 0.0, 0.0);
  CHECK(isFinite(loads.torque_about_origin));

  // Backwards with the lower side exposed: the plate is still pushed towards its upper side.
  SurfaceMotion backwards;
  backwards.linear_velocity = Vec3{-5.0, -1.0, 0.0};
  const SurfaceLoads reversed = computeSurfaceLoads(wing, backwards, Vec3{}, kRho);
  CHECK(isFinite(reversed.force));
  CHECK(reversed.force.y > 0.0);
  CHECK(reversed.force.x > 0.0);  // drag opposes the backward motion
}

TEST_CASE(blade_element, planform_table_becomes_strips_of_the_same_area) {
  const std::vector<PlanformStation> taper = {{0.0, 0.20, 0.05}, {1.0, 0.10, 0.02}};
  PlanformLayout layout;
  layout.span_axis = Vec3{0.0, 0.0, -1.0};
  layout.span_length = 0.6;
  const SurfaceGeometry geometry =
      buildSurfaceGeometry("taper", taper, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 7);
  CHECK_NEAR(geometry.area(), 0.6 * 0.15, 1e-12);
  CHECK_NEAR(geometry.span(), 0.6, 1e-12);
  // Mean aerodynamic chord of a linear taper: 2/3 c0 (1 + t + t^2) / (1 + t), t = 0.5.
  CHECK_NEAR(geometry.meanAerodynamicChord(), 2.0 / 3.0 * 0.20 * 1.75 / 1.5, 0.002);
  CHECK(geometry.strips.front().leading_edge.z < 0.0);
  CHECK(geometry.strips.back().leading_edge.z > -0.6);
  CHECK(geometry.strips.front().chord > geometry.strips.back().chord);

  CHECK_THROWS(buildSurfaceGeometry("bad", {{0.0, 0.1, 0.0}}, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 4));
  CHECK_THROWS(buildSurfaceGeometry("bad", taper, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 0));
  const std::vector<PlanformStation> unordered = {{0.5, 0.1, 0.0}, {0.2, 0.1, 0.0}};
  CHECK_THROWS(buildSurfaceGeometry("bad", unordered, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 4));
}

// ---------------------------------------------------------------------------------- compliant wing skin

namespace {

// Advances a compliant wing in a steady motion until camber and twist have settled.
SurfaceLoads settleSkin(const SurfaceModel& wing, const SurfaceMotion& motion, SurfaceState& state, int steps = 400) {
  SurfaceLoads loads;
  for (int k = 0; k < steps; ++k) {
    loads = computeSurfaceLoads(wing, motion, Vec3{}, kRho, true, 0.001, &state);
  }
  return loads;
}

SurfaceMotion glide(double speed, double alpha) {
  SurfaceMotion motion;
  motion.linear_velocity = Vec3{speed * std::cos(alpha), -speed * std::sin(alpha), 0.0};
  return motion;
}

}  // namespace

TEST_CASE(membrane, camber_law_matches_theory) {
  // No slack, no pretension: camber = 0.3606 * (p L / (E h))^(1/3).
  for (double pressure : {5.0, 40.0, 150.0}) {
    const double expected = 0.3606 * std::cbrt(pressure * 0.1 / 8000.0);
    CHECK_NEAR(membraneCamber(pressure, 0.1, 8000.0, 0.0, 0.0), expected, 2e-4 * expected + 1e-7);
    CHECK_NEAR(membraneCamber(-pressure, 0.1, 8000.0, 0.0, 0.0), expected, 2e-4 * expected + 1e-7);  // either side
  }
  CHECK_NEAR(membraneCamber(0.0, 0.1, 8000.0, 5.0, 0.01), 0.0, 0.0);

  // While the slack is not used up only the pretension carries the load: camber = p L / (8 T0).
  CHECK_NEAR(membraneCamber(20.0, 0.1, 8000.0, 10.0, 0.02), 20.0 * 0.1 / 80.0, 1e-12);

  // A slack skin without pretension bulges to the slack camber sqrt(3 slack / 8) under any small load ...
  const double slack_camber = std::sqrt(3.0 * 0.01 / 8.0);
  const double light = membraneCamber(0.01, 0.1, 8000.0, 0.0, 0.01);
  CHECK_VALUE(light >= slack_camber && light < 1.02 * slack_camber, light);
  // ... and then stiffens: a 1000 times larger load adds little.
  const double heavy = membraneCamber(10.0, 0.1, 8000.0, 0.0, 0.01);
  CHECK_VALUE(heavy > light && heavy < 1.25 * slack_camber, heavy);

  // More load never means less camber.
  double previous = 0.0;
  for (double pressure = 1.0; pressure < 400.0; pressure *= 1.5) {
    const double camber = membraneCamber(pressure, 0.09, 12000.0, 5.0, 0.005);
    CHECK(camber >= previous);
    previous = camber;
  }
}

TEST_CASE(membrane, compliant_skin_raises_the_lift_of_a_glide) {
  const SurfaceModel rigid = rectangularWing(1.0, 0.15, 10);
  SurfaceModel skin = rigid;
  skin.membrane.enabled = true;
  skin.membrane.twist_compliance = 0.0;  // camber only
  const double speed = 8.0;
  const double alpha = degToRad(5.0);
  const SurfaceMotion motion = glide(speed, alpha);

  const SurfaceLoads plate = computeSurfaceLoads(rigid, motion, Vec3{}, kRho, true);
  SurfaceState state;
  const SurfaceLoads loads = settleSkin(skin, motion, state);
  REQUIRE(state.camber.size() == 10);
  const double camber = state.camber[4];
  CHECK_VALUE(camber > 0.005 && camber < skin.membrane.max_camber, camber);  // bulges towards the suction side
  for (double value : state.camber) {
    CHECK_NEAR(value, camber, 1e-9);  // rectangular wing in uniform flow
  }
  // Thin-aerofoil theory: the zero-lift angle moves by -2 * camber.
  const AirfoilCoefficients flat = evaluateAirfoil(rigid.airfoil, alpha);
  AirfoilParams cambered = rigid.airfoil;
  cambered.alpha_zero_lift = -2.0 * camber;
  cambered.alpha_stall += skin.membrane.stall_gain * camber;
  const AirfoilCoefficients curved = evaluateAirfoil(cambered, alpha);
  CHECK(curved.cl > 1.1 * flat.cl);
  CHECK_NEAR(loads.force.y / plate.force.y, (curved.cl * std::cos(alpha) + curved.cd * std::sin(alpha)) /
                                                (flat.cl * std::cos(alpha) + flat.cd * std::sin(alpha)), 2e-3);
  // The cambered section carries a nose-down couple (the nose-up axis of this wing is +z).
  const double q_area = 0.5 * kRho * speed * speed * rigid.geometry.area();
  CHECK_VALUE(loads.torque_about_origin.z - plate.torque_about_origin.z < -0.5 * kPi * camber * q_area * 0.15,
              loads.torque_about_origin.z - plate.torque_about_origin.z);
}

TEST_CASE(membrane, camber_follows_the_sign_of_the_load) {
  SurfaceModel skin = rectangularWing(1.0, 0.15, 6);
  skin.membrane.enabled = true;
  skin.membrane.twist_compliance = 0.0;
  SurfaceState state;
  const SurfaceLoads up = settleSkin(skin, glide(8.0, degToRad(5.0)), state);
  CHECK(state.camber[0] > 0.0);
  CHECK(up.force.y > 0.0);
  // The same wing loaded from above: the skin flips to the other side and pulls down harder than a plate.
  const SurfaceLoads down = settleSkin(skin, glide(8.0, degToRad(-5.0)), state);
  CHECK(state.camber[0] < 0.0);
  CHECK_NEAR(down.force.y, -up.force.y, 1e-6);
  const SurfaceLoads plate = computeSurfaceLoads(rectangularWing(1.0, 0.15, 6), glide(8.0, degToRad(-5.0)), Vec3{}, kRho);
  CHECK(down.force.y < 1.1 * plate.force.y);  // both negative
}

TEST_CASE(membrane, rigid_when_disabled_or_without_memory) {
  const SurfaceModel rigid = rectangularWing(0.5, 0.12, 8);
  SurfaceModel skin = rigid;
  skin.membrane.enabled = true;
  const SurfaceMotion motion = glide(7.0, degToRad(6.0));
  const SurfaceLoads plate = computeSurfaceLoads(rigid, motion, Vec3{}, kRho);

  // No memory: nothing can deform.
  const SurfaceLoads stateless = computeSurfaceLoads(skin, motion, Vec3{}, kRho, false, 0.001, nullptr);
  CHECK_NEAR((stateless.force - plate.force).norm(), 0.0, 1e-12);
  // Switched off: the state is left alone.
  SurfaceState state;
  const SurfaceLoads off = settleSkin(rigid, motion, state, 50);
  CHECK_NEAR((off.force - plate.force).norm(), 0.0, 1e-12);
  CHECK(state.camber.empty());
  CHECK_NEAR(state.twist, 0.0, 0.0);
}

TEST_CASE(membrane, aeroelastic_twist_washes_out_under_load_and_feathers_while_flapping) {
  SurfaceModel skin = rectangularWing(0.55, 0.14, 12);
  skin.membrane.enabled = true;
  skin.membrane.twist_compliance = 4.0;
  skin.twist.rate_gain = 0.05;  // must be ignored: the aeroelastic twist replaces the twist law
  SurfaceModel camber_only = skin;
  camber_only.membrane.twist_compliance = 0.0;
  camber_only.twist.rate_gain = 0.0;

  // Glide: the upward load twists the wing nose-down, more at the tip, and sheds some lift.
  SurfaceState state;
  const SurfaceLoads twisted = settleSkin(skin, glide(8.0, degToRad(8.0)), state, 1500);
  SurfaceState other;
  const SurfaceLoads untwisted = settleSkin(camber_only, glide(8.0, degToRad(8.0)), other, 1500);
  CHECK_VALUE(state.twist < -0.01 && state.twist > -skin.twist.max_dynamic_twist, state.twist);
  CHECK(twisted.strips.back().twist < twisted.strips.front().twist);
  CHECK(twisted.force.y > 0.0 && twisted.force.y < untwisted.force.y);
  CHECK(std::isfinite(twisted.force.norm()));

  // Flapping at constant rate in a head wind: nose-down on the downstroke, nose-up on the upstroke
  // (what the twist law of the rigid-plate model prescribes, here it follows from the load).
  // The rate keeps the tip of the untwisted wing below its stall (10 deg of inflow), so that the
  // two wings can be compared in attached flow; a stalled tip would carry less than a feathered one.
  for (double flap_rate : {2.0, -2.0}) {  // about +x: positive = a wing along +z moves down
    SurfaceMotion motion;
    motion.linear_velocity = Vec3{6.0, 0.0, 0.0};
    motion.angular_velocity = Vec3{flap_rate, 0.0, 0.0};
    SurfaceState stroke;
    const SurfaceLoads loads = settleSkin(skin, motion, stroke, 1500);
    CHECK_VALUE(flap_rate > 0.0 ? stroke.twist < -0.01 : stroke.twist > 0.01, stroke.twist);
    // The washout unloads the wing (smaller hinge moment than the same skin held untwisted)
    // and it still pulls forward.
    SurfaceState held;
    const SurfaceLoads untwisted_stroke = settleSkin(camber_only, motion, held, 1500);
    CHECK_VALUE(std::fabs(loads.torque_about_origin.x) < std::fabs(untwisted_stroke.torque_about_origin.x),
                loads.torque_about_origin.x);
    CHECK_VALUE(loads.force.x > 0.0, loads.force.x);
  }
}

// ---------------------------------------------------------------------------------------- unsteady lift

TEST_CASE(unsteady, plunging_plate_reproduces_theodorsens_function) {
  // One strip of a 2-D thin plate (lift slope 2 pi, no stall, no drag) plunging harmonically in a
  // steady stream.  With R. T. Jones' two lag terms the lift must follow Theodorsen's C(k) = F + iG.
  SurfaceModel plate = rectangularWing(1.0, 0.2, 1);
  plate.airfoil.lift_slope = kTwoPi;
  plate.airfoil.alpha_stall = 1.2;
  plate.airfoil.cd0 = 0.0;
  plate.airfoil.induced_drag_factor = 0.0;
  plate.unsteady.enabled = true;
  plate.unsteady.amplitude_1 = 0.165;
  plate.unsteady.rate_1 = 0.0455;
  plate.unsteady.amplitude_2 = 0.335;
  plate.unsteady.rate_2 = 0.3;

  const double speed = 10.0;
  const double amplitude = 0.02;  // of the angle of attack [rad]
  const double q_area = 0.5 * kRho * speed * speed * plate.geometry.area();
  struct Reference {
    double k;
    double f;
    double g;
  };
  for (const Reference& reference : {Reference{0.1, 0.8319, -0.1723}, Reference{0.3, 0.6650, -0.1793},
                                     Reference{0.6, 0.5788, -0.1378}}) {
    const double omega = reference.k * 2.0 * speed / 0.2;
    const int steps_per_cycle = 2000;
    const double dt = kTwoPi / omega / steps_per_cycle;
    SurfaceState state;
    double in_phase = 0.0;
    double quadrature = 0.0;
    const int cycles = 8;
    for (int step = 0; step < cycles * steps_per_cycle; ++step) {
      const double phase = omega * (step + 1) * dt;
      SurfaceMotion motion;
      // Sinking (towards -y) raises the angle of attack: alpha = amplitude * sin(phase).
      motion.linear_velocity = Vec3{speed, -speed * std::tan(amplitude * std::sin(phase)), 0.0};
      const SurfaceLoads loads = computeSurfaceLoads(plate, motion, Vec3{}, kRho, false, dt, &state);
      if (step >= (cycles - 1) * steps_per_cycle) {
        in_phase += loads.force.y * std::sin(phase) * 2.0 / steps_per_cycle;
        quadrature += loads.force.y * std::cos(phase) * 2.0 / steps_per_cycle;
      }
    }
    const double quasi_steady = q_area * kTwoPi * amplitude;
    CHECK_NEAR(in_phase / quasi_steady, reference.f, 0.02);
    CHECK_NEAR(quadrature / quasi_steady, reference.g, 0.02);
  }
}

TEST_CASE(unsteady, steady_flow_is_unchanged_and_a_step_builds_up_gradually) {
  SurfaceModel wing = rectangularWing(1.0, 0.15, 4);
  const SurfaceMotion motion = glide(8.0, degToRad(5.0));
  const SurfaceLoads quasi_steady = computeSurfaceLoads(wing, motion, Vec3{}, kRho);
  wing.unsteady.enabled = true;  // finite-wing defaults: one lag term

  // From rest in the air stream at zero angle, then a step to 5 deg: the lift starts at
  // (1 - A1) of its final value and reaches it after some chords of travel.
  SurfaceState state;
  computeSurfaceLoads(wing, glide(8.0, 0.0), Vec3{}, kRho, false, 0.001, &state);
  const SurfaceLoads first = computeSurfaceLoads(wing, motion, Vec3{}, kRho, false, 0.001, &state);
  CHECK_VALUE(first.force.y > 0.55 * quasi_steady.force.y && first.force.y < 0.70 * quasi_steady.force.y,
              first.force.y / quasi_steady.force.y);
  SurfaceLoads later = first;
  double previous = first.force.y;
  bool monotonic = true;
  for (int k = 0; k < 600; ++k) {
    later = computeSurfaceLoads(wing, motion, Vec3{}, kRho, false, 0.001, &state);
    monotonic = monotonic && later.force.y >= previous - 1e-12;
    previous = later.force.y;
  }
  CHECK(monotonic);
  CHECK_NEAR(later.force.y, quasi_steady.force.y, 1e-3 * quasi_steady.force.y);
}
