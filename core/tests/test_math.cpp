#include "mini_test.hpp"

#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"

using namespace ornithopter;

namespace {

void checkVec(const Vec3& actual, const Vec3& expected, double tolerance) {
  CHECK_NEAR(actual.x, expected.x, tolerance);
  CHECK_NEAR(actual.y, expected.y, tolerance);
  CHECK_NEAR(actual.z, expected.z, tolerance);
}

}  // namespace

TEST_CASE(math, vector_products) {
  const Vec3 x{1.0, 0.0, 0.0};
  const Vec3 y{0.0, 1.0, 0.0};
  checkVec(cross(x, y), Vec3{0.0, 0.0, 1.0}, 1e-15);
  CHECK_NEAR(dot(Vec3{1.0, 2.0, 3.0}, Vec3{4.0, -5.0, 6.0}), 12.0, 1e-12);
  CHECK_NEAR(Vec3(3.0, 4.0, 12.0).norm(), 13.0, 1e-12);
  checkVec(normalized(Vec3{0.0, 0.0, 0.0}, Vec3{0.0, 0.0, 1.0}), Vec3{0.0, 0.0, 1.0}, 0.0);
}

TEST_CASE(math, quaternion_rotations_follow_the_right_hand_rule) {
  const double quarter = 0.5 * kPi;
  // +90 deg about z turns x into y.
  checkVec(Quat::fromAxisAngle(Vec3{0.0, 0.0, 1.0}, quarter).rotate(Vec3{1.0, 0.0, 0.0}), Vec3{0.0, 1.0, 0.0}, 1e-12);
  // +90 deg about x (the rest pose of every bird2 joint frame) turns y into z.
  checkVec(Quat::fromRpy(quarter, 0.0, 0.0).rotate(Vec3{0.0, 1.0, 0.0}), Vec3{0.0, 0.0, 1.0}, 1e-12);
  // A positive pitch about +y (y points left) lowers the nose.
  const Vec3 nose = Quat::fromRpy(0.0, 0.2, 0.0).rotate(Vec3{1.0, 0.0, 0.0});
  CHECK(nose.z < 0.0);
}

TEST_CASE(math, rpy_matches_rotation_matrices) {
  const Quat q = Quat::fromRpy(0.3, -0.4, 1.1);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const Quat composed = Quat::fromAxisAngle(Vec3{0.0, 0.0, 1.0}, 1.1) * Quat::fromAxisAngle(Vec3{0.0, 1.0, 0.0}, -0.4) *
                        Quat::fromAxisAngle(Vec3{1.0, 0.0, 0.0}, 0.3);
  const Vec3 v{0.3, -0.7, 0.2};
  checkVec(q.rotate(v), composed.rotate(v), 1e-12);
  checkVec(q.toMatrix() * v, q.rotate(v), 1e-12);
  checkVec(q.inverseRotate(q.rotate(v)), v, 1e-12);
}

TEST_CASE(math, orientation_integration) {
  Quat orientation;
  const Vec3 rate{0.0, 0.0, 1.0};
  for (int step = 0; step < 1000; ++step) {
    orientation = integrateOrientation(orientation, rate, 0.001);
  }
  CHECK_NEAR(attitudeFromOrientation(orientation).heading, 1.0, 1e-9);
}

TEST_CASE(math, attitude_signs_are_what_the_names_say) {
  // Nose up 0.2 rad = negative rotation about +y.
  const Attitude nose_up = attitudeFromOrientation(Quat::fromRpy(0.0, -0.2, 0.0));
  CHECK_NEAR(nose_up.pitch_up, 0.2, 1e-12);
  CHECK_NEAR(nose_up.roll_right, 0.0, 1e-12);

  // Right wing down 0.3 rad = positive rotation about +x (forward).
  const Quat banked = Quat::fromRpy(0.3, 0.0, 0.0);
  const Attitude right_down = attitudeFromOrientation(banked);
  CHECK_NEAR(right_down.roll_right, 0.3, 1e-12);
  const Vec3 right_tip = banked.rotate(Vec3{0.0, -1.0, 0.0});
  CHECK(right_tip.z < 0.0);

  const Attitude turned = attitudeFromOrientation(Quat::fromRpy(0.0, 0.0, 0.7));
  CHECK_NEAR(turned.heading, 0.7, 1e-12);

  const Attitude combined = attitudeFromOrientation(Quat::fromRpy(0.25, -0.15, -2.0));
  CHECK_NEAR(combined.roll_right, 0.25, 1e-12);
  CHECK_NEAR(combined.pitch_up, 0.15, 1e-12);
  CHECK_NEAR(combined.heading, -2.0, 1e-12);
}

TEST_CASE(math, hinge_angle_and_rate_from_link_states) {
  const Quat parent = Quat::fromRpy(0.1, -0.3, 0.8);
  const Quat rest = Quat::fromRpy(1.5708, 0.0, 0.0);
  const Vec3 axis{-1.0, 0.0, 0.0};
  const double angle = 0.27;
  LinkState child;
  child.orientation = parent * rest * Quat::fromAxisAngle(axis, angle);
  CHECK_NEAR(hingeAngle(parent, child.orientation, rest, axis), angle, 1e-12);
  // The same rotation seen about the opposite axis has the opposite sign.
  CHECK_NEAR(hingeAngle(parent, child.orientation, rest, -axis), -angle, 1e-12);

  const Vec3 parent_rate{0.2, -0.1, 0.4};
  child.angular_velocity = parent_rate + child.orientation.rotate(axis) * 1.7;
  CHECK_NEAR(hingeRate(parent_rate, child, axis), 1.7, 1e-12);
}

TEST_CASE(math, spanwise_component_is_removed_along_the_span) {
  const Vec3 velocity{4.0, 1.0, 0.5};
  const Vec3 spanwise{0.0, 1.0, 0.0};
  const Vec3 in_plane = removeSpanwiseComponent(velocity, spanwise);
  checkVec(in_plane, Vec3{4.0, 0.0, 0.5}, 1e-12);
  CHECK_NEAR(dot(in_plane, spanwise), 0.0, 1e-12);

  // What the original plugin computed: vel - vel.Dot(spanwise) * velocity_direction.
  const Vec3 original = velocity - normalized(velocity) * dot(velocity, spanwise);
  CHECK(std::fabs(dot(original, spanwise)) > 0.5);  // the spanwise part was still there
}

TEST_CASE(math, angle_wrapping_and_tolerant_comparison) {
  CHECK_NEAR(wrapPi(3.0 * kPi), kPi, 1e-12);
  CHECK_NEAR(wrapPi(-0.5 * kPi), -0.5 * kPi, 1e-12);
  CHECK_NEAR(wrapPi(kTwoPi + 0.1), 0.1, 1e-12);
  CHECK(nearlyEqual(0.1 + 0.2, 0.3));
  CHECK(!nearlyEqual(1.0, 1.001));
}

TEST_CASE(math, wrench_shift_keeps_the_same_physical_load) {
  // A force of 2 N along z acting at the origin, re-expressed about the point (1, 0, 0).
  const Wrench at_origin{Vec3{0.0, 0.0, 2.0}, Vec3{}};
  const Wrench shifted = shiftWrench(at_origin, Vec3{1.0, 0.0, 0.0});
  // About (1,0,0) the force sits at r = (-1,0,0): torque = r x F = (0, 2, 0).
  checkVec(shifted.torque, Vec3{0.0, 2.0, 0.0}, 1e-12);
  checkVec(shiftWrench(shifted, Vec3{-1.0, 0.0, 0.0}).torque, Vec3{}, 1e-12);
}

TEST_CASE(math, pose_composition) {
  const Pose parent{Vec3{1.0, 2.0, 3.0}, Quat::fromRpy(0.0, 0.0, 0.5 * kPi)};
  const Pose child{Vec3{1.0, 0.0, 0.0}, Quat::identity()};
  const Pose combined = parent * child;
  checkVec(combined.position, Vec3{1.0, 3.0, 3.0}, 1e-12);
  checkVec(combined.transformPoint(Vec3{1.0, 0.0, 0.0}), Vec3{1.0, 4.0, 3.0}, 1e-12);
}
