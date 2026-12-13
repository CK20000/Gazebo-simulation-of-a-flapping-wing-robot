// Rigid multibody dynamics of a floating base with a tree of revolute and fixed joints.
//
// This is the "simulator" used by the tests and tools in place of Gazebo.  It takes the same inputs
// a Gazebo system produces (a wrench on every link, a torque on every joint) and returns the same
// outputs a system reads back (link poses and velocities, joint angles and rates).  Any depth of
// tree is allowed (wings of several segments, a tail on a boom, ...); v2's version handled only a
// base with direct children.
//
// Equations of motion: recursive Newton-Euler in world axes; the mass matrix is assembled column
// by column from unit accelerations at rest, the bias from the actual velocities; semi-implicit
// Euler; every step ends with the exact momentum balance of the whole tree, so joint torques,
// joint damping and end stops can never push the bird as a whole.
#pragma once

#include <cstddef>
#include <vector>

#include "ornithopter/body_aero.hpp"
#include "ornithopter/link_state.hpp"
#include "ornithopter/math.hpp"

namespace ornithopter {

struct TreeLink {
  int parent{-1};                  ///< index of the parent link; -1 for the base (link 0)
  bool revolute{false};            ///< false: fixed to its parent
  Pose rest_pose{};                ///< link frame in the parent frame at zero joint angle
  Vec3 axis{1.0, 0.0, 0.0};        ///< unit, in the link frame
  RigidBodyProperties body{};
  double lower_limit{-1e9};
  double upper_limit{1e9};
  double damping{0.0};             ///< viscous joint damping [N m s / rad]
  // End stops as explicit spring-dampers, soft enough for a 1 ms step.
  double limit_stiffness{30.0};    ///< [N m / rad]
  double limit_damping{0.02};      ///< [N m s / rad]
  int dof{-1};                     ///< index of the joint coordinate (filled by TreeDynamics)
};

struct TreeModel {
  std::vector<TreeLink> links;     ///< links[0] is the base; every parent comes before its children
  Vec3 gravity{0.0, 0.0, -kGravity};
  bool conserve_momentum{true};
};

/// State; base quantities refer to the base frame origin and are in world axes.
struct TreeState {
  Vec3 position{};
  Quat orientation{};
  Vec3 linear_velocity{};
  Vec3 angular_velocity{};
  std::vector<double> q;   ///< one per revolute joint, in link order
  std::vector<double> qd;
};

/// Loads for one step, world axes.  Every wrench is a force acting at the frame origin of its link
/// plus a torque about that origin.
struct TreeLoads {
  std::vector<Wrench> links;          ///< one per link (links[0] = base)
  std::vector<double> joint_torque;   ///< one per revolute joint

  TreeLoads() = default;
  TreeLoads(std::size_t link_count, std::size_t dof_count) : links(link_count), joint_torque(dof_count, 0.0) {}
};

struct TreeAccelerations {
  Vec3 linear{};            ///< of the base frame origin
  Vec3 angular{};
  std::vector<double> qdd;
};

class TreeDynamics {
 public:
  explicit TreeDynamics(TreeModel model);

  const TreeModel& model() const { return model_; }
  std::size_t linkCount() const { return model_.links.size(); }
  std::size_t dofCount() const { return dof_count_; }

  /// A state at rest with every joint at zero.
  TreeState restState() const;

  /// Pose and velocity of every link frame in world axes.
  std::vector<LinkState> linkStates(const TreeState& state) const;
  LinkState linkState(const TreeState& state, std::size_t link) const;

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
  struct Frame {
    Vec3 origin;             ///< link origin, world
    Quat orientation;        ///< link -> world
    Vec3 axis;               ///< joint axis, world (zero for fixed links)
    Vec3 com;                ///< centre of mass, world
    Vec3 angular_velocity;
    Vec3 linear_velocity;    ///< of the link origin
    Mat3 inertia;            ///< about the centre of mass, world axes
  };

  std::vector<Frame> frames(const TreeState& state) const;
  /// Generalised inertial forces (base force, base moment about its origin, joint torques).
  std::vector<double> inertialForces(const TreeState& state, const std::vector<Frame>& frames, const Vec3& base_linear,
                                     const Vec3& base_angular, const std::vector<double>& qdd, bool with_velocity) const;
  std::vector<double> appliedForces(const TreeState& state, const std::vector<Frame>& frames,
                                    const TreeLoads& loads) const;
  Mat3 lockedInertia(const std::vector<Frame>& frames, const Vec3& about_world_point) const;
  void requireSaneState(const TreeState& state) const;

  TreeModel model_;
  std::size_t dof_count_{0};
};

/// Solves A x = b for a small dense system (Gaussian elimination with partial pivoting).
/// `a` is row-major n x n and is overwritten.  Returns false when the matrix is singular.
bool solveLinearSystem(std::vector<double>& a, std::vector<double>& b, std::size_t n);

}  // namespace ornithopter
