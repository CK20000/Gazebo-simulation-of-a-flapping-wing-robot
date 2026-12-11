// What a simulator reports for one link, and helpers to turn link states into hinge angles.
#pragma once

#include "ornithopter/math.hpp"

namespace ornithopter {

/// Pose and velocity of a link frame in world axes.
struct LinkState {
  Vec3 position{};           ///< link frame origin
  Quat orientation{};        ///< link frame -> world
  Vec3 linear_velocity{};    ///< of the link frame origin
  Vec3 angular_velocity{};
};

/// Angle of a hinge from the orientations of the two links it connects.
///   rest_orientation: child frame relative to the parent frame at zero angle
///   axis:             unit hinge axis in the child frame
inline double hingeAngle(const Quat& parent_orientation, const Quat& child_orientation, const Quat& rest_orientation,
                         const Vec3& axis) {
  const Quat relative = (parent_orientation * rest_orientation).conjugate() * child_orientation;
  return twistAngleAbout(relative, axis);
}

/// Rate of a hinge from the angular velocities of the two links.
inline double hingeRate(const Vec3& parent_angular_velocity, const LinkState& child, const Vec3& axis) {
  return dot(child.angular_velocity - parent_angular_velocity, child.orientation.rotate(axis));
}

/// Velocity component in the plane normal to `spanwise` (unit vector): v - (v . s) s.
/// (The original lift_drag_plugin multiplied by the velocity direction instead of `spanwise`.)
inline Vec3 removeSpanwiseComponent(const Vec3& velocity, const Vec3& spanwise_unit) {
  return velocity - spanwise_unit * dot(velocity, spanwise_unit);
}

}  // namespace ornithopter
