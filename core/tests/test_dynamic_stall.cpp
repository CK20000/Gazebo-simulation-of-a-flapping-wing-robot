#include "mini_test.hpp"

#include <algorithm>
#include <cmath>

#include "ornithopter/surface.hpp"

using namespace ornithopter;

namespace {

SurfaceModel strip(bool dynamic_stall) {
  SurfaceModel model;
  std::vector<PlanformStation> stations = {{0.0, 0.1, 0.0}, {1.0, 0.1, 0.0}};
  PlanformLayout layout;
  layout.span_axis = Vec3{0.0, 0.0, 1.0};
  layout.span_length = 0.1;
  model.geometry = buildSurfaceGeometry("strip", stations, layout, Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}, 1);
  model.airfoil.lift_slope = 5.0;
  model.airfoil.alpha_stall = degToRad(14.0);
  model.airfoil.stall_blend = degToRad(4.0);
  model.added_mass_factor = 0.0;
  model.dynamic_stall.enabled = dynamic_stall;
  return model;
}

/// Lift coefficient of a strip in a 10 m/s stream pitched to `alpha` (the link turns, the air does not).
double liftAt(const SurfaceModel& model, double alpha, double dt, SurfaceState* state) {
  SurfaceMotion motion;
  motion.orientation = Quat::fromAxisAngle(Vec3{0.0, 0.0, 1.0}, alpha);  // nose up about +z (span)
  const Vec3 air{-10.0, 0.0, 0.0};
  const SurfaceLoads loads = computeSurfaceLoads(model, motion, air, 1.0, true, dt, state);
  const double q_area = 0.5 * 1.0 * 100.0 * 0.1 * 0.1;
  return loads.strips[0].lift.norm() * (loads.strips[0].lift.y >= 0.0 ? 1.0 : -1.0) / q_area;
}

}  // namespace

TEST_CASE(dynamic_stall, slow_motion_follows_the_static_polar) {
  const SurfaceModel quasi = strip(false);
  const SurfaceModel dynamic = strip(true);
  SurfaceState state;
  for (double degrees = 0.0; degrees <= 30.0; degrees += 2.0) {
    const double alpha = degToRad(degrees);
    double value = 0.0;
    for (int k = 0; k < 2000; ++k) {  // hold the angle for 2 s: the state settles
      value = liftAt(dynamic, alpha, 0.001, &state);
    }
    CHECK_NEAR(value, liftAt(quasi, alpha, 0.0, nullptr), 1e-3);
  }
}

TEST_CASE(dynamic_stall, fast_pitch_up_overshoots_and_the_return_lags) {
  const SurfaceModel quasi = strip(false);
  const SurfaceModel dynamic = strip(true);
  double static_max = 0.0;
  for (double degrees = 0.0; degrees <= 40.0; degrees += 0.25) {
    static_max = std::max(static_max, liftAt(quasi, degToRad(degrees), 0.0, nullptr));
  }
  // Pitch from 0 to 30 deg and back in 0.1 s each (reduced frequency about 0.08).
  SurfaceState state;
  const double dt = 0.0005;
  double dynamic_max = 0.0;
  double up_at_20 = 0.0;
  double down_at_20 = 0.0;
  for (int k = 0; k <= 400; ++k) {
    const double time = k * dt;
    const double alpha = degToRad(time <= 0.1 ? 300.0 * time : 300.0 * (0.2 - time));
    const double cl = liftAt(dynamic, alpha, dt, &state);
    dynamic_max = std::max(dynamic_max, cl);
    if (k == 133) {  // 20 deg on the way up
      up_at_20 = cl;
    }
    if (k == 267) {  // 20 deg on the way down
      down_at_20 = cl;
    }
  }
  CHECK_VALUE(dynamic_max > 1.15 * static_max, dynamic_max / static_max);
  CHECK_VALUE(up_at_20 > down_at_20 + 0.1, up_at_20 - down_at_20);  // hysteresis loop
}
