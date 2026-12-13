#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/multibody.hpp"

using namespace ornithopter;

namespace {

RigidBodyProperties box(double mass, const Vec3& com, double i) {
  RigidBodyProperties body;
  body.mass = mass;
  body.com = com;
  body.inertia = Mat3::inertia(i, 1.3 * i, 0.8 * i, 0.1 * i, -0.05 * i, 0.02 * i);
  return body;
}

/// Base with a two-segment arm on each side (revolute - revolute) and a fixed tail link: depth 2 and a
/// fixed joint, none of which v2's one-level tree could hold.
TreeModel deepTree() {
  TreeModel model;
  TreeLink base;
  base.body = box(0.3, Vec3{0.02, 0.0, -0.01}, 1e-3);
  model.links.push_back(base);
  const auto add = [&](int parent, bool revolute, const Vec3& position, const Vec3& axis, double mass, const Vec3& com) {
    TreeLink link;
    link.parent = parent;
    link.revolute = revolute;
    link.rest_pose = Pose{position, Quat::fromRpy(0.1 * parent, 0.05, -0.02 * parent)};
    link.axis = axis;
    link.body = box(mass, com, 2e-5);
    model.links.push_back(link);
    return static_cast<int>(model.links.size()) - 1;
  };
  const int left_inner = add(0, true, Vec3{0.0, 0.02, 0.03}, Vec3{1.0, 0.0, 0.0}, 0.02, Vec3{0.0, 0.08, 0.0});
  add(left_inner, true, Vec3{0.0, 0.16, 0.0}, Vec3{0.3, 0.2, 1.0}, 0.01, Vec3{-0.01, 0.07, 0.0});
  const int right_inner = add(0, true, Vec3{0.0, -0.02, 0.03}, Vec3{1.0, 0.0, 0.0}, 0.02, Vec3{0.0, -0.08, 0.0});
  add(right_inner, true, Vec3{0.0, -0.16, 0.0}, Vec3{0.0, 0.0, 1.0}, 0.01, Vec3{-0.01, -0.07, 0.0});
  add(0, false, Vec3{-0.25, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}, 0.03, Vec3{-0.05, 0.0, 0.01});
  model.gravity = Vec3{};
  return model;
}

}  // namespace

TEST_CASE(multibody, deep_tree_keeps_momentum_and_energy_without_external_loads) {
  const TreeDynamics dynamics(deepTree());
  CHECK(dynamics.dofCount() == 4);
  TreeState state = dynamics.restState();
  state.linear_velocity = Vec3{1.0, -0.3, 0.2};
  state.angular_velocity = Vec3{0.5, -1.0, 2.0};
  state.qd = {3.0, -4.0, 2.5, 1.0};
  state.q = {0.2, -0.3, 0.1, 0.4};
  const Vec3 momentum = dynamics.linearMomentum(state);
  const Vec3 com = dynamics.centreOfMass(state);
  const Vec3 spin = dynamics.angularMomentum(state, com);
  const double energy = dynamics.kineticEnergy(state);
  TreeLoads loads(dynamics.linkCount(), dynamics.dofCount());
  for (int k = 0; k < 2000; ++k) {
    dynamics.step(state, loads, 0.0005);
  }
  const Vec3 momentum_after = dynamics.linearMomentum(state);
  const Vec3 spin_after = dynamics.angularMomentum(state, dynamics.centreOfMass(state));
  CHECK_NEAR(momentum_after.x, momentum.x, 1e-9);
  CHECK_NEAR(momentum_after.y, momentum.y, 1e-9);
  CHECK_NEAR(momentum_after.z, momentum.z, 1e-9);
  CHECK_NEAR(spin_after.x, spin.x, 1e-9);
  CHECK_NEAR(spin_after.y, spin.y, 1e-9);
  CHECK_NEAR(spin_after.z, spin.z, 1e-9);
  // The centre of mass moves in a straight line.
  const Vec3 expected = com + momentum * (1.0 / dynamics.totalMass());
  const Vec3 actual = dynamics.centreOfMass(state);
  CHECK_NEAR(actual.x, expected.x, 1e-6);
  CHECK_NEAR(actual.y, expected.y, 1e-6);
  CHECK_NEAR(actual.z, expected.z, 1e-6);
  // Semi-implicit Euler does not conserve energy exactly; with this step it stays within 1 %.
  CHECK_NEAR(dynamics.kineticEnergy(state), energy, 0.01 * energy);
}

TEST_CASE(multibody, joint_torques_do_the_work_the_kinetic_energy_gains) {
  // No gravity, no damping, from rest: the work of the joint torques is the kinetic energy gained
  // (mass matrix and generalised forces consistent with each other).
  const TreeDynamics dynamics(deepTree());
  TreeState state = dynamics.restState();
  state.q = {0.3, -0.2, 0.4, 0.1};
  TreeLoads loads(dynamics.linkCount(), dynamics.dofCount());
  loads.joint_torque = {0.01, -0.02, 0.015, 0.005};
  double work = 0.0;
  for (int k = 0; k < 400; ++k) {
    const TreeState before = state;
    dynamics.step(state, loads, 0.0002);
    for (std::size_t j = 0; j < 4; ++j) {
      work += loads.joint_torque[j] * (state.q[j] - before.q[j]);
    }
  }
  CHECK_NEAR(dynamics.kineticEnergy(state), work, 0.02 * work + 1e-9);
}

TEST_CASE(multibody, fixed_link_moves_rigidly_with_its_parent) {
  const TreeDynamics dynamics(deepTree());
  TreeState state = dynamics.restState();
  state.angular_velocity = Vec3{0.0, 0.0, 1.0};
  state.linear_velocity = Vec3{2.0, 0.0, 0.0};
  const std::vector<LinkState> links = dynamics.linkStates(state);
  const LinkState& tail = links.back();
  // Its origin sits 0.25 m behind the base and moves with v + omega x r.
  const Vec3 arm = tail.position - links[0].position;
  const Vec3 expected = links[0].linear_velocity + cross(links[0].angular_velocity, arm);
  CHECK_NEAR(tail.linear_velocity.x, expected.x, 1e-12);
  CHECK_NEAR(tail.linear_velocity.y, expected.y, 1e-12);
  CHECK_NEAR(tail.angular_velocity.z, 1.0, 1e-12);
}

TEST_CASE(multibody, pendulum_on_a_fixed_base_swings_at_its_natural_frequency) {
  TreeModel model;
  TreeLink base;
  base.body.mass = 1.0;
  base.body.inertia = Mat3::diagonal(1.0, 1.0, 1.0);
  model.links.push_back(base);
  TreeLink bob;
  bob.parent = 0;
  bob.revolute = true;
  bob.axis = Vec3{0.0, 1.0, 0.0};
  bob.body.mass = 0.1;
  bob.body.com = Vec3{0.0, 0.0, -0.5};
  bob.body.inertia = Mat3::diagonal(1e-9, 1e-9, 1e-9);
  model.links.push_back(bob);
  const TreeDynamics dynamics(model);
  TreeState state = dynamics.restState();
  state.q[0] = 0.05;
  TreeLoads loads(2, 1);
  // Time of the first zero crossing = a quarter period, 2 pi sqrt(L/g) / 4.
  double time = 0.0;
  const double dt = 1e-4;
  while (state.q[0] > 0.0 && time < 2.0) {
    dynamics.step(state, loads, dt, true);
    time += dt;
  }
  CHECK_NEAR(time, 0.25 * kTwoPi * std::sqrt(0.5 / kGravity), 2e-3);
}
