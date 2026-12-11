// Rigid multibody dynamics of a free-floating base with revolute children (one level deep):
// exactly the topology of bird2 (body + two wings + two tail halves).
//
// This is the "simulator" used by the Windows tests and tools in place of Gazebo.  It takes the
// same inputs a Gazebo plugin produces (a wrench on every link, a torque on every joint) and
// returns the same outputs a plugin reads back (link poses and velocities, joint angles and rates).
#pragma once

#include <cstddef>
#include <vector>

#include "ornithopter/bird2.hpp"
#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"

namespace ornithopter {

struct TreeJoint {
  Pose rest_pose{};                ///< child frame in the base frame at zero joint angle
  Vec3 axis{1.0, 0.0, 0.0};        ///< unit, in the child frame
  RigidBodyProperties body{};
  double lower_limit{-1e9};
  double upper_limit{1e9};
  double damping{0.0};             ///< viscous joint damping [N m s / rad]
  // End stops as explicit spring-dampers.  Kept soft enough for a 1 ms step even when the joint
  // works against the small roll inertia of the fuselage (see LinkageParams in drive.hpp).
  double limit_stiffness{30.0};    ///< stiffness of the end stops [N m / rad]
  double limit_damping{0.02};      ///< damping of the end stops [N m s / rad]
};

struct TreeModel {
  RigidBodyProperties base{};
  std::vector<TreeJoint> joints;
  Vec3 gravity{0.0, 0.0, -kGravity};
  /// true: every step ends with the exact momentum balance of the whole system - linear and
  /// angular momentum change by (external force, external moment) * dt and the centre of mass
  /// moves accordingly - so joint torques, joint damping and end stops can never push the bird
  /// as a whole.  The corrections are of second order in the step, like the integrator's error.
  bool conserve_momentum{true};
};

/// State; base quantities refer to the base frame origin and are in world axes.
struct TreeState {
  Vec3 position{};
  Quat orientation{};
  Vec3 linear_velocity{};
  Vec3 angular_velocity{};
  std::vector<double> q;
  std::vector<double> qd;
};

/// Loads for one step, world axes.  Every wrench is a force acting at the frame origin of its link
/// plus a torque about that origin.
struct TreeLoads {
  Wrench base{};
  std::vector<Wrench> links;
  std::vector<double> joint_torque;

  explicit TreeLoads(std::size_t joint_count = 0) : links(joint_count), joint_torque(joint_count, 0.0) {}
};

/// Pose and velocity of a link frame in world axes (what a simulator reports for a link).
using LinkKinematics = LinkState;

struct TreeAccelerations {
  Vec3 linear{};            ///< of the base frame origin
  Vec3 angular{};
  std::vector<double> qdd;
};

class TreeDynamics {
 public:
  explicit TreeDynamics(TreeModel model);

  const TreeModel& model() const { return model_; }
  std::size_t jointCount() const { return model_.joints.size(); }

  /// A state at rest with every joint at zero.
  TreeState restState() const;

  LinkKinematics baseKinematics(const TreeState& state) const;
  LinkKinematics linkKinematics(const TreeState& state, std::size_t joint) const;

  TreeAccelerations accelerations(const TreeState& state, const TreeLoads& loads, bool fixed_base = false) const;

  /// Semi-implicit Euler step.  With `fixed_base` the base keeps its velocity (wind-tunnel mount).
  void step(TreeState& state, const TreeLoads& loads, double dt, bool fixed_base = false) const;

  double kineticEnergy(const TreeState& state) const;
  double potentialEnergy(const TreeState& state) const;
  Vec3 linearMomentum(const TreeState& state) const;
  Vec3 angularMomentum(const TreeState& state, const Vec3& about_world_point) const;
  Vec3 centreOfMass(const TreeState& state) const;
  double totalMass() const;

 private:
  struct JointFrame {
    Vec3 arm;          ///< base origin -> joint origin, world axes
    Vec3 axis;         ///< joint axis, world axes
    Quat orientation;  ///< child frame -> world
    Vec3 com_offset;   ///< joint origin -> child centre of mass, world axes
    Vec3 angular_velocity;
    Mat3 inertia;      ///< child inertia about its centre of mass, world axes
  };

  JointFrame jointFrame(const TreeState& state, std::size_t joint) const;
  std::vector<double> inertialForces(const TreeState& state, const Vec3& base_linear, const Vec3& base_angular,
                                     const std::vector<double>& qdd) const;
  std::vector<double> appliedForces(const TreeState& state, const TreeLoads& loads) const;
  /// Inertia tensor of the whole system with all joints locked, about a world point, world axes.
  Mat3 lockedInertia(const TreeState& state, const Vec3& about_world_point) const;
  void requireSaneState(const TreeState& state) const;

  TreeModel model_;
};

/// The bird2 airframe as a tree: joints in SurfaceIndex order (left wing, right wing, left tail, right tail).
TreeModel makeBird2Tree(const Bird2Model& model);

/// Solves A x = b for a small dense system (Gaussian elimination with partial pivoting).
/// `a` is row-major n x n and is overwritten.  Returns false when the matrix is singular.
bool solveLinearSystem(std::vector<double>& a, std::vector<double>& b, std::size_t n);

}  // namespace ornithopter
