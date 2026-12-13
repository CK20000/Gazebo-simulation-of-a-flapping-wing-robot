#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/aero_logic.hpp"
#include "ornithopter/flight_sim.hpp"
#include "ornithopter/wake.hpp"
#include "test_support.hpp"

using namespace ornithopter;

namespace {

/// Lift and drag of a fixed wing in a steady glide at angle of attack alpha after the wake settled.
FlapAverages glide(const Airframe& airframe, double alpha, double speed = 10.0) {
  PrescribedCondition condition;
  condition.frequency = 0.0;
  condition.speed = speed;
  condition.pitch_up = alpha;
  condition.settle_cycles = 2;   // 2 x 0.5 s
  condition.average_cycles = 1;
  condition.steps_per_cycle = 400;
  return averagePrescribedFlapping(airframe, condition);
}

Airframe rectangle(double span, double chord, int strips, bool wake, bool halves = false) {
  Json json = test_support::rectangularWing(span, chord, strips, wake, halves);
  return airframeFromJson(json);
}

}  // namespace

TEST_CASE(wake, segment_velocity_is_biot_savart) {
  // Long straight vortex along +x, circulation 1, point 1 m away on +y: 1/(2 pi) along +z.
  const Vec3 v = VortexWake::segmentVelocity(Vec3{-1000.0, 0.0, 0.0}, Vec3{1000.0, 0.0, 0.0}, 1.0, Vec3{0.0, 1.0, 0.0}, 0.0);
  CHECK_NEAR(v.z, 1.0 / kTwoPi, 1e-6);
  CHECK_NEAR(v.x, 0.0, 1e-12);
  CHECK_NEAR(v.y, 0.0, 1e-12);
  // Semi-infinite vortex starting at the foot of the perpendicular: half of that.
  const Vec3 half = VortexWake::segmentVelocity(Vec3{0.0, 0.0, 0.0}, Vec3{1e6, 0.0, 0.0}, 1.0, Vec3{0.0, 1.0, 0.0}, 0.0);
  CHECK_NEAR(half.z, 0.5 / kTwoPi, 1e-6);
  // The core keeps the velocity finite on the vortex line and leaves it unchanged far away.
  const Vec3 on_line = VortexWake::segmentVelocity(Vec3{-1.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}, 1.0, Vec3{0.0, 1e-9, 0.0}, 0.01);
  CHECK(std::isfinite(on_line.z) && std::fabs(on_line.z) < 1.0);
  const Vec3 far = VortexWake::segmentVelocity(Vec3{-1000.0, 0.0, 0.0}, Vec3{1000.0, 0.0, 0.0}, 1.0, Vec3{0.0, 1.0, 0.0}, 0.01);
  CHECK_NEAR(far.z, 1.0 / kTwoPi, 1e-4);
}

TEST_CASE(wake, steady_wing_gives_the_lifting_line_slope_and_induced_drag) {
  // Rectangular wing of aspect ratio 8 with a 2-D slope of 2 pi.  Prandtl's lifting line: about
  // 4.9 .. 5.0 per radian and an induced drag CL^2 / (pi AR e) with e 0.95 .. 1.
  const double span = 1.6;
  const double chord = 0.2;
  const Airframe airframe = rectangle(span, chord, 24, true);
  const double q = 0.5 * 1.225 * 100.0;
  const double area = span * chord;
  const double alpha = degToRad(4.0);
  const FlapAverages a = glide(airframe, alpha);
  const FlapAverages b = glide(airframe, -alpha);
  const double slope = (a.lift - b.lift) / (2.0 * alpha) / (q * area);
  CHECK_VALUE(slope > 4.75 && slope < 5.15, slope);
  const double cl = a.lift / (q * area);
  const double cdi = -a.thrust / (q * area);
  const double efficiency = cl * cl / (kPi * 8.0 * cdi);
  CHECK_VALUE(efficiency > 0.85 && efficiency < 1.08, efficiency);
  // Without the wake the same wing uses the Helmbold slope: the two models agree on the lift.
  const FlapAverages quasi = glide(rectangle(span, chord, 24, false), alpha);
  CHECK_NEAR(a.lift, quasi.lift, 0.06 * quasi.lift);
}

TEST_CASE(wake, two_halves_with_a_shared_root_equal_one_wing) {
  const double alpha = degToRad(5.0);
  const FlapAverages whole = glide(rectangle(1.6, 0.2, 24, true, false), alpha);
  const FlapAverages halves = glide(rectangle(1.6, 0.2, 24, true, true), alpha);
  CHECK_NEAR(halves.lift, whole.lift, 0.02 * whole.lift);
  CHECK_NEAR(halves.thrust, whole.thrust, 0.08 * std::fabs(whole.thrust));
  CHECK_NEAR(halves.roll_moment_right, 0.0, 1e-3 * whole.lift);
}

TEST_CASE(wake, a_sudden_start_follows_wagner) {
  // Wing of aspect ratio 20 started from rest in the air at 10 m/s and 5 degrees: the lift builds up
  // as the starting vortex moves away (Wagner's function), then the 3-D wake settles.
  Json json = test_support::rectangularWing(4.0, 0.2, 20, true);
  json.setPath("aero.wake.shed_interval", "0.002");
  const Airframe airframe = airframeFromJson(json);
  AeroLogic aero(airframe);
  LinkState body;
  body.position = Vec3{0.0, 0.0, 50.0};
  body.orientation = Quat::fromRpy(0.0, -degToRad(5.0), 0.0);
  body.linear_velocity = Vec3{10.0, 0.0, 0.0};
  const double dt = 0.0005;
  std::vector<double> lift;
  for (int k = 0; k < 2400; ++k) {
    AeroInput input;
    input.time = k * dt;
    input.dt = dt;
    input.links = {body};
    lift.push_back(aero.update(input).forces.lift);
    body.position += body.linear_velocity * dt;
  }
  const double final_lift = lift.back();
  const auto ratio_at = [&](double s) {  // s = semi-chords travelled = 2 V t / c
    const double time = s * 0.2 / (2.0 * 10.0);
    return lift[static_cast<std::size_t>(time / dt)] / final_lift;
  };
  const auto wagner = [](double s) { return 1.0 - 0.165 * std::exp(-0.0455 * s) - 0.335 * std::exp(-0.3 * s); };
  for (double s : {4.0, 10.0, 20.0}) {
    CHECK_VALUE(std::fabs(ratio_at(s) - wagner(s)) < 0.08, ratio_at(s));
  }
  CHECK(ratio_at(1.0) < 0.75);       // the start is not instantaneous
  CHECK(lift[100] < lift[1000]);     // and the lift grows
}

TEST_CASE(wake, ground_effect_cuts_the_induced_drag) {
  const double alpha = degToRad(5.0);
  Json json = test_support::rectangularWing(1.6, 0.2, 24, true);
  json.setPath("aero.wake.ground_effect", "true");
  json.setPath("aero.wake.ground_effect_height", "100");
  const Airframe airframe = airframeFromJson(json);
  // averagePrescribedFlapping flies 10 m up; put the ground 0.32 m (h / b = 0.2) or 50 m below.
  Json near_json = json;
  near_json.setPath("aero.wake.ground_height", "9.68");
  Json far_json = json;
  far_json.setPath("aero.wake.ground_height", "-40");
  const FlapAverages near = glide(airframeFromJson(near_json), alpha);
  const FlapAverages far = glide(airframeFromJson(far_json), alpha);
  const double drag_near = -near.thrust;
  const double drag_far = -far.thrust;
  // Wieselsberger: induced drag factor (16 h/b)^2 / (1 + (16 h/b)^2) = 0.91 at h/b = 0.2.
  CHECK_VALUE(drag_near < 0.97 * drag_far && drag_near > 0.75 * drag_far, drag_near / drag_far);
  CHECK(near.lift > far.lift);
}

TEST_CASE(wake, wind_carries_the_wake_and_only_the_airspeed_matters) {
  const double alpha = degToRad(4.0);
  const Airframe still = rectangle(1.6, 0.2, 16, true);
  Json windy_json = test_support::rectangularWing(1.6, 0.2, 16, true);
  windy_json.setPath("aero.wind", "[-3.0, 0.0, 0.0]");
  const Airframe windy = airframeFromJson(windy_json);
  const FlapAverages a = glide(still, alpha, 10.0);
  const FlapAverages b = glide(windy, alpha, 7.0);  // 7 m/s ground speed into a 3 m/s head wind
  CHECK_NEAR(a.lift, b.lift, 0.01 * a.lift);
  CHECK_NEAR(a.thrust, b.thrust, 0.03 * std::fabs(a.thrust) + 1e-4);
}

TEST_CASE(wake, flapping_bird2_with_the_wake_stays_plausible) {
  // The vortex wake replaces the finite-wing correction and the simple downwash: cycle averages of
  // the flapping bird2 should stay in the neighbourhood of the quasi-steady model.
  const Airframe quasi = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  const Airframe wake = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"), {"aero.wake.enabled=true"});
  PrescribedCondition condition;
  condition.frequency = 7.0;
  condition.speed = 10.5;
  condition.pitch_up = degToRad(5.6);
  condition.elevator = 0.08;
  condition.steps_per_cycle = 200;
  condition.settle_cycles = 3;
  condition.average_cycles = 2;
  const FlapAverages a = averagePrescribedFlapping(quasi, condition);
  const FlapAverages b = averagePrescribedFlapping(wake, condition);
  CHECK_VALUE(std::fabs(b.lift - a.lift) < 0.25 * a.lift, b.lift);
  CHECK_VALUE(b.thrust > a.thrust - 0.4 && b.thrust < a.thrust + 0.4, b.thrust);
  CHECK(std::isfinite(b.pitch_moment_nose_up));
  CHECK_NEAR(b.roll_moment_right, 0.0, 0.02);
}
