#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/bird2.hpp"
#include "ornithopter/bird2_planform_data.hpp"
#include "ornithopter/crank_rocker.hpp"
#include "ornithopter/flight_sim.hpp"
#include "ornithopter/multibody.hpp"

using namespace ornithopter;

TEST_CASE(bird2_model, mass_budget_is_the_original_total) {
  const Bird2Model model = makeBird2Model();
  CHECK_NEAR(model.totalMass(), kBird2TotalMass, 1e-12);
  CHECK(model.body.mass > 0.3);
  // Realistic wing mass: tens of grams, not the 2 mg of the original file.
  CHECK(model.surface_bodies[kLeftWing].mass > 0.010 && model.surface_bodies[kLeftWing].mass < 0.040);
  CHECK_NEAR(model.surface_bodies[kLeftWing].mass, model.surface_bodies[kRightWing].mass, 1e-12);
  CHECK(model.surface_bodies[kLeftTail].mass > 0.002 && model.surface_bodies[kLeftTail].mass < 0.010);
  // Mass and inertia of a wing are consistent: radius of gyration about the span-wise centre well
  // inside the 0.55 m wing.
  const RigidBodyProperties& wing = model.surface_bodies[kLeftWing];
  const double gyration = std::sqrt(wing.inertia(0, 0) / wing.mass);
  CHECK_VALUE(gyration > 0.08 && gyration < 0.25, gyration);
}

TEST_CASE(bird2_model, airframe_is_symmetric_about_its_plane) {
  const Bird2Model model = makeBird2Model();
  const double plane = model.symmetry_plane_y;
  // Centre of mass on the plane of symmetry (no built-in roll moment in level flight).
  CHECK_NEAR(model.centreOfMass().y, plane, 3e-4);

  const SurfaceGeometry& left = model.surfaces[kLeftWing].geometry;
  const SurfaceGeometry& right = model.surfaces[kRightWing].geometry;
  REQUIRE(left.strips.size() == right.strips.size());
  CHECK_NEAR(left.area(), right.area(), 1e-12);
  for (std::size_t i = 0; i < left.strips.size(); ++i) {
    const Vec3 a = model.hinges[kLeftWing].rest_pose.transformPoint(left.strips[i].leading_edge);
    const Vec3 b = model.hinges[kRightWing].rest_pose.transformPoint(right.strips[i].leading_edge);
    CHECK_NEAR(a.y - plane, -(b.y - plane), 1.5e-3);
    CHECK_NEAR(a.z, b.z, 1e-4);
    CHECK_NEAR(a.x, b.x, 3e-3);  // the CAD export has the two leading edges 2 mm apart
    CHECK(a.y > plane && b.y < plane);
  }
  // Tail halves mirror each other too.
  const Vec3 tail_left = model.hinges[kLeftTail].rest_pose.transformPoint(
      model.surfaces[kLeftTail].geometry.areaCentroidQuarterChord());
  const Vec3 tail_right = model.hinges[kRightTail].rest_pose.transformPoint(
      model.surfaces[kRightTail].geometry.areaCentroidQuarterChord());
  CHECK_NEAR(tail_left.y - plane, -(tail_right.y - plane), 1e-9);
  CHECK(tail_left.x < -0.15);  // behind the wing
}

TEST_CASE(bird2_model, planform_matches_the_meshes) {
  const Bird2Model model = makeBird2Model();
  CHECK_NEAR(model.surfaces[kLeftWing].geometry.area(), bird2_data::kWingMeshArea, 0.03 * bird2_data::kWingMeshArea);
  CHECK_NEAR(model.surfaces[kLeftTail].geometry.area(), bird2_data::kTailMeshArea, 0.03 * bird2_data::kTailMeshArea);
  CHECK_VALUE(model.wingSpan() > 1.08 && model.wingSpan() < 1.14, model.wingSpan());
  CHECK_VALUE(model.wingAspectRatio() > 7.5 && model.wingAspectRatio() < 9.5, model.wingAspectRatio());
  CHECK_VALUE(model.meanAerodynamicChord() > 0.12 && model.meanAerodynamicChord() < 0.16, model.meanAerodynamicChord());
  // Strip count does not change the area.
  Bird2AeroOptions fine;
  fine.wing_strips = 40;
  CHECK_NEAR(makeBird2Model(fine).wingArea(), model.wingArea(), 0.005 * model.wingArea());
}

TEST_CASE(bird2_model, surfaces_face_up_and_forward_at_rest) {
  const Bird2Model model = makeBird2Model();
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    const Quat& rest = model.hinges[i].rest_pose.orientation;
    const Vec3 normal = rest.rotate(model.surfaces[i].geometry.normal_axis);
    const Vec3 chord = rest.rotate(model.surfaces[i].geometry.chord_axis);
    CHECK_VALUE(normal.z > 0.99, normal.z);  // upper side up (wings: 5.8 deg of dihedral)
    CHECK_VALUE(chord.x > 0.999, chord.x);   // leading edge towards the nose
  }
  // Dihedral: both wing normals lean towards the plane of symmetry.
  const Vec3 left_normal =
      model.hinges[kLeftWing].rest_pose.orientation.rotate(model.surfaces[kLeftWing].geometry.normal_axis);
  const Vec3 right_normal =
      model.hinges[kRightWing].rest_pose.orientation.rotate(model.surfaces[kRightWing].geometry.normal_axis);
  CHECK(left_normal.y < 0.0);
  CHECK(right_normal.y > 0.0);
}

TEST_CASE(bird2_model, up_sign_conventions_of_every_joint) {
  const Bird2Model model = makeBird2Model();
  const TreeDynamics dynamics(makeBird2Tree(model));
  const TreeState rest = dynamics.restState();

  // Reference points in the link frames: a wing tip, and a point on a tail trailing edge.
  const Vec3 probes[kSurfaceCount] = {Vec3{0.05, 0.05, -0.54}, Vec3{-0.06, 0.05, 0.54}, Vec3{-0.24, 0.0, -0.03},
                                      Vec3{-0.24, 0.0, 0.03}};
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    TreeState moved = rest;
    moved.q[i] = model.hinges[i].up_sign * 0.2;  // +0.2 rad in the "up" direction
    const LinkKinematics before = dynamics.linkKinematics(rest, i);
    const LinkKinematics after = dynamics.linkKinematics(moved, i);
    const double z_before = (before.position + before.orientation.rotate(probes[i])).z;
    const double z_after = (after.position + after.orientation.rotate(probes[i])).z;
    CHECK_VALUE(z_after > z_before + 0.02, z_after - z_before);
    // hingeAngle() about upAxis() reports the same "up" angle.
    CHECK_NEAR(hingeAngle(moved.orientation, after.orientation, model.hinges[i].rest_pose.orientation,
                          model.hinges[i].upAxis()),
               0.2, 1e-9);
  }
  // The raw joint coordinates of the SDF: +q lowers the left wing tip, raises the right one.
  CHECK_NEAR(model.hinges[kLeftWing].up_sign, -1.0, 0.0);
  CHECK_NEAR(model.hinges[kRightWing].up_sign, 1.0, 0.0);
  CHECK_NEAR(model.hinges[kLeftTail].up_sign, -1.0, 0.0);
  CHECK_NEAR(model.hinges[kRightTail].up_sign, -1.0, 0.0);
}

TEST_CASE(bird2_model, joint_limits_leave_room_for_the_mechanism) {
  const Bird2Model model = makeBird2Model();
  const CrankRocker mechanism(CrankRocker::designSymmetric(kBird2FlapAmplitude, 0.005, 0.016));
  for (std::size_t wing : {static_cast<std::size_t>(kLeftWing), static_cast<std::size_t>(kRightWing)}) {
    CHECK(model.hinges[wing].upper_limit > mechanism.amplitude() + 0.05);
    CHECK(model.hinges[wing].lower_limit < -mechanism.amplitude() - 0.05);
    CHECK(model.hinges[wing].effort_limit > 1.0);    // the original SDF had 0, which blocks every torque
    // Room for the fastest wingbeat of the drive.
    CHECK(model.hinges[wing].velocity_limit > kBird2FlapAmplitude * kTwoPi * SpeedControlParams().max_frequency);
  }
  for (std::size_t tail : {static_cast<std::size_t>(kLeftTail), static_cast<std::size_t>(kRightTail)}) {
    CHECK_NEAR(model.hinges[tail].upper_limit, 0.52, 1e-12);
    CHECK(model.hinges[tail].effort_limit > 0.5);
    CHECK(model.hinges[tail].velocity_limit > 5.0);
  }
}

TEST_CASE(bird2_model, legacy_lift_table_lookup) {
  for (int frequency = 1; frequency <= 8; ++frequency) {
    CHECK_NEAR(legacyLiftAt(frequency), kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)], 1e-15);
  }
  CHECK_NEAR(legacyLiftAt(0.0), 0.0, 0.0);
  CHECK_NEAR(legacyLiftAt(-3.0), 0.0, 0.0);
  CHECK_NEAR(legacyLiftAt(0.5), 0.5 * kLegacyLiftTable[0], 1e-15);
  CHECK_NEAR(legacyLiftAt(3.5), 0.5 * (kLegacyLiftTable[2] + kLegacyLiftTable[3]), 1e-12);
  CHECK_NEAR(legacyLiftAt(11.0), kLegacyLiftTable[7], 0.0);
  CHECK_NEAR(legacyLiftAt(std::nan("")), 0.0, 0.0);
}

TEST_CASE(bird2_model, centre_of_mass_is_ahead_of_the_neutral_point) {
  const AeroConfig config;
  // At the cruise condition the margin is the 10 % of the mean chord the centre of mass was placed for.
  const StaticStability stability = staticStability(config, config.launch_speed, config.start_pitch_up);
  CHECK(stability.lift_slope > 0.0);
  CHECK_VALUE(stability.moment_slope_nose_up < 0.0, stability.moment_slope_nose_up);
  CHECK_VALUE(stability.static_margin > 0.07 && stability.static_margin < 0.13, stability.static_margin);
  // The neutral point lies between the wing leading edge and the tail hinge.
  CHECK_VALUE(stability.neutral_point_x < 0.10 && stability.neutral_point_x > -0.10, stability.neutral_point_x);

  // With the centre of mass of the original file the same airframe would be unstable.
  const Bird2Model model = makeBird2Model();
  const double original_body_x = 0.018317;
  const double shift = (kBird2BodyComX - original_body_x) * model.body.mass / model.totalMass();
  const double original_cm_x = stability.centre_of_mass_x - shift;
  CHECK_VALUE(original_cm_x < stability.neutral_point_x, original_cm_x);
}
