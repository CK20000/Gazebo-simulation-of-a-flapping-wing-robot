#include "mini_test.hpp"

#include <cmath>
#include <vector>

#include "ornithopter/multibody.hpp"

using namespace ornithopter;

namespace {

// A small asymmetric test tree: base + two revolute children about different axes.
TreeModel testTree() {
  TreeModel tree;
  tree.base.mass = 0.36;
  tree.base.com = Vec3{0.02, 0.01, -0.01};
  tree.base.inertia = Mat3::inertia(6e-5, 9e-4, 9e-4, 3e-5, 2e-5, -8e-6);

  TreeJoint wing;
  wing.rest_pose = Pose{Vec3{0.0, 0.03, 0.04}, Quat::fromRpy(1.5708, 0.0, 0.0)};
  wing.axis = Vec3{-1.0, 0.0, 0.0};
  wing.body.mass = 0.02;
  wing.body.com = Vec3{0.03, 0.02, -0.22};
  wing.body.inertia = Mat3::inertia(3.9e-4, 4.3e-4, 5e-5, -4e-6, 3.8e-5, 3.9e-5);
  tree.joints.push_back(wing);

  TreeJoint tail;
  tail.rest_pose = Pose{Vec3{-0.15, 0.02, 0.03}, Quat::fromRpy(1.5708, 0.0, 0.0)};
  tail.axis = Vec3{0.0, 0.0, 1.0};
  tail.body.mass = 0.005;
  tail.body.com = Vec3{-0.15, 0.0, -0.04};
  tail.body.inertia = Mat3::inertia(2.8e-6, 1.9e-5, 1.6e-5, 0.0, -1.4e-6, 0.0);
  tree.joints.push_back(tail);
  return tree;
}

TreeState movingState(const TreeDynamics& dynamics) {
  TreeState state = dynamics.restState();
  state.orientation = Quat::fromRpy(0.3, -0.2, 0.5);
  state.linear_velocity = Vec3{1.0, -0.5, 0.3};
  state.angular_velocity = Vec3{0.8, -1.1, 0.6};
  state.q = {0.2, -0.3};
  state.qd = {3.0, -2.0};
  return state;
}

}  // namespace

TEST_CASE(multibody, linear_solver) {
  std::vector<double> a = {2.0, 1.0, -1.0, -3.0, -1.0, 2.0, -2.0, 1.0, 2.0};
  std::vector<double> b = {8.0, -11.0, -3.0};
  REQUIRE(solveLinearSystem(a, b, 3));
  CHECK_NEAR(b[0], 2.0, 1e-12);
  CHECK_NEAR(b[1], 3.0, 1e-12);
  CHECK_NEAR(b[2], -1.0, 1e-12);
  std::vector<double> singular = {1.0, 2.0, 2.0, 4.0};
  std::vector<double> rhs = {1.0, 2.0};
  CHECK(!solveLinearSystem(singular, rhs, 2));
}

TEST_CASE(multibody, free_fall_is_uniform) {
  const TreeDynamics dynamics(testTree());
  TreeState state = dynamics.restState();
  state.orientation = Quat::fromRpy(0.3, -0.2, 0.5);
  const TreeAccelerations acceleration = dynamics.accelerations(state, TreeLoads(dynamics.jointCount()));
  // Gravity alone accelerates every part equally: no rotation, no joint motion.
  CHECK_NEAR(acceleration.linear.z, -kGravity, 1e-9);
  CHECK_NEAR(acceleration.linear.x, 0.0, 1e-9);
  CHECK_NEAR(acceleration.angular.norm(), 0.0, 1e-8);
  CHECK_NEAR(acceleration.qdd[0], 0.0, 1e-7);
  CHECK_NEAR(acceleration.qdd[1], 0.0, 1e-7);
}

TEST_CASE(multibody, newtons_second_law_for_the_centre_of_mass) {
  const TreeDynamics dynamics(testTree());
  TreeState state = movingState(dynamics);
  TreeLoads loads(dynamics.jointCount());
  loads.base.force = Vec3{0.3, -0.1, 0.2};
  loads.base.torque = Vec3{0.01, 0.02, -0.005};
  loads.links[0].force = Vec3{-0.2, 0.4, 1.0};
  loads.links[0].torque = Vec3{0.05, -0.02, 0.01};
  loads.links[1].force = Vec3{0.1, 0.0, -0.3};
  loads.joint_torque = {0.3, -0.05};

  // Centre-of-mass acceleration from two momentum evaluations a small step apart.
  const double dt = 1e-6;
  const Vec3 before = dynamics.linearMomentum(state);
  const Vec3 angular_before = dynamics.angularMomentum(state, Vec3{});
  TreeState advanced = state;
  dynamics.step(advanced, loads, dt);
  const Vec3 after = dynamics.linearMomentum(advanced);
  const Vec3 angular_after = dynamics.angularMomentum(advanced, Vec3{});
  const Vec3 total_force =
      loads.base.force + loads.links[0].force + loads.links[1].force + dynamics.model().gravity * dynamics.totalMass();
  const Vec3 rate = (after - before) / dt;
  CHECK_NEAR(rate.x, total_force.x, 1e-4);
  CHECK_NEAR(rate.y, total_force.y, 1e-4);
  CHECK_NEAR(rate.z, total_force.z, 1e-4);

  // Euler's law: the angular momentum about a fixed point changes by the moment of the external
  // loads about that point (joint torques are internal and must not appear).
  Vec3 total_moment = loads.base.torque + cross(state.position, loads.base.force) +
                      cross(dynamics.centreOfMass(state), dynamics.model().gravity * dynamics.totalMass());
  for (std::size_t joint = 0; joint < dynamics.jointCount(); ++joint) {
    const LinkKinematics link = dynamics.linkKinematics(state, joint);
    total_moment += loads.links[joint].torque + cross(link.position, loads.links[joint].force);
  }
  const Vec3 angular_rate = (angular_after - angular_before) / dt;
  CHECK_NEAR(angular_rate.x, total_moment.x, 1e-4);
  CHECK_NEAR(angular_rate.y, total_moment.y, 1e-4);
  CHECK_NEAR(angular_rate.z, total_moment.z, 1e-4);
}

TEST_CASE(multibody, internal_torques_conserve_momentum) {
  TreeModel tree = testTree();
  tree.gravity = Vec3{};
  const TreeDynamics dynamics(tree);
  TreeState state = dynamics.restState();
  const Vec3 start_com = dynamics.centreOfMass(state);
  const double dt = 2e-5;
  double exchanged_linear = 0.0;   // largest momentum of the wing alone
  double exchanged_angular = 0.0;  // largest spin of the wing about its hinge
  for (int step = 0; step < 25000; ++step) {
    TreeLoads loads(dynamics.jointCount());
    const double time = step * dt;
    loads.joint_torque = {0.05 * std::sin(25.0 * time), 0.004 * std::cos(15.0 * time)};
    dynamics.step(state, loads, dt);
    exchanged_linear = std::max(exchanged_linear, 0.02 * 0.22 * std::fabs(state.qd[0]));
    exchanged_angular = std::max(exchanged_angular, 1.4e-3 * std::fabs(state.qd[0]));
  }
  // The wing was really driven (momentum was exchanged between wing and body) ...
  CHECK_VALUE(exchanged_linear > 1e-3, exchanged_linear);
  // ... while the totals stayed zero to within the accuracy of the first-order integrator
  // (well under 1 % of what was exchanged), and the centre of mass stayed where it was.
  CHECK_VALUE(dynamics.linearMomentum(state).norm() < 0.01 * exchanged_linear, dynamics.linearMomentum(state).norm());
  CHECK_VALUE(dynamics.angularMomentum(state, start_com).norm() < 0.01 * exchanged_angular,
              dynamics.angularMomentum(state, start_com).norm());
  CHECK_VALUE((dynamics.centreOfMass(state) - start_com).norm() < 1e-5, (dynamics.centreOfMass(state) - start_com).norm());
}

TEST_CASE(multibody, energy_is_conserved_without_loads) {
  const TreeDynamics dynamics(testTree());
  TreeState state = movingState(dynamics);
  const double start_energy = dynamics.kineticEnergy(state) + dynamics.potentialEnergy(state);
  const Vec3 start_momentum = dynamics.linearMomentum(state);
  const double dt = 2e-5;
  const int steps = 25000;  // 0.5 s of tumbling with moving joints
  for (int step = 0; step < steps; ++step) {
    dynamics.step(state, TreeLoads(dynamics.jointCount()), dt);
  }
  const double end_energy = dynamics.kineticEnergy(state) + dynamics.potentialEnergy(state);
  const double scale = dynamics.kineticEnergy(state) + 1.0;
  CHECK_VALUE(std::fabs(end_energy - start_energy) < 0.01 * scale, end_energy - start_energy);
  // Horizontal momentum is untouched by gravity; vertical momentum changes by weight * time.
  const Vec3 end_momentum = dynamics.linearMomentum(state);
  CHECK_NEAR(end_momentum.x, start_momentum.x, 5e-6);
  CHECK_NEAR(end_momentum.y, start_momentum.y, 5e-6);
  CHECK_NEAR(end_momentum.z, start_momentum.z - dynamics.totalMass() * kGravity * dt * steps, 5e-6);
}

TEST_CASE(multibody, pendulum_period_on_a_fixed_base) {
  TreeModel tree;
  tree.base.mass = 1.0;
  tree.base.inertia = Mat3::diagonal(1e-3, 1e-3, 1e-3);
  TreeJoint pendulum;
  pendulum.axis = Vec3{0.0, 1.0, 0.0};
  pendulum.body.mass = 0.05;
  pendulum.body.com = Vec3{0.0, 0.0, -0.3};
  pendulum.body.inertia = Mat3::diagonal(2e-4, 2e-4, 1e-5);
  tree.joints.push_back(pendulum);
  const TreeDynamics dynamics(tree);

  TreeState state = dynamics.restState();
  state.q[0] = 0.05;
  const double hinge_inertia = 2e-4 + 0.05 * 0.3 * 0.3;
  const double expected_period = kTwoPi * std::sqrt(hinge_inertia / (0.05 * kGravity * 0.3));
  const double dt = 1e-4;
  double time = 0.0;
  double previous = state.q[0];
  std::vector<double> crossings;
  while (time < 4.0 && crossings.size() < 3) {
    dynamics.step(state, TreeLoads(1), dt, true);
    time += dt;
    if (previous < 0.0 && state.q[0] >= 0.0) {
      crossings.push_back(time);
    }
    previous = state.q[0];
  }
  REQUIRE(crossings.size() >= 2);
  CHECK_NEAR(crossings[1] - crossings[0], expected_period, 0.005 * expected_period);
  // The fixed base did not move.
  CHECK_NEAR(state.position.norm(), 0.0, 0.0);
}

TEST_CASE(multibody, joint_torque_and_link_wrench_act_on_the_right_coordinates) {
  TreeModel tree = testTree();
  tree.gravity = Vec3{};
  const TreeDynamics dynamics(tree);
  const TreeState state = dynamics.restState();

  // Fixed base: a joint torque accelerates only its own joint, by torque / (inertia about the hinge).
  TreeLoads loads(dynamics.jointCount());
  loads.joint_torque[0] = 0.1;
  const TreeAccelerations acceleration = dynamics.accelerations(state, loads, true);
  const TreeJoint& wing = tree.joints[0];
  // Inertia about the hinge axis (child x): Ixx about the COM + m * (y^2 + z^2).
  const double hinge_inertia = wing.body.inertia(0, 0) +
                               wing.body.mass * (wing.body.com.y * wing.body.com.y + wing.body.com.z * wing.body.com.z);
  CHECK_NEAR(acceleration.qdd[0], 0.1 / hinge_inertia, 1e-6 * (0.1 / hinge_inertia));
  CHECK_NEAR(acceleration.qdd[1], 0.0, 1e-9);

  // A pure torque on the link about the joint axis is equivalent to the joint torque (fixed base).
  TreeLoads wrench_loads(dynamics.jointCount());
  const LinkKinematics link = dynamics.linkKinematics(state, 0);
  wrench_loads.links[0].torque = link.orientation.rotate(wing.axis) * 0.1;
  CHECK_NEAR(dynamics.accelerations(state, wrench_loads, true).qdd[0], acceleration.qdd[0], 1e-9);

  // A force through the hinge (applied at the link origin) cannot turn the joint.
  TreeLoads force_loads(dynamics.jointCount());
  force_loads.links[0].force = Vec3{0.3, -0.2, 0.5};
  CHECK_NEAR(dynamics.accelerations(state, force_loads, true).qdd[0], 0.0, 1e-9);
}

TEST_CASE(multibody, link_kinematics_follow_the_joint) {
  const TreeDynamics dynamics(testTree());
  TreeState state = dynamics.restState();
  state.q[0] = 0.3;
  state.qd[0] = 2.0;
  const LinkKinematics link = dynamics.linkKinematics(state, 0);
  const TreeJoint& wing = dynamics.model().joints[0];
  CHECK_NEAR(hingeAngle(state.orientation, link.orientation, wing.rest_pose.orientation, wing.axis), 0.3, 1e-12);
  CHECK_NEAR(hingeRate(state.angular_velocity, link, wing.axis), 2.0, 1e-12);
  CHECK_NEAR((link.position - wing.rest_pose.position).norm(), 0.0, 1e-12);
  // The joint axis is the child's -x, i.e. body -x: a positive angle lowers a point on the +y side.
  const Vec3 tip_rest = wing.rest_pose.transformPoint(Vec3{0.0, 0.0, -0.5});
  const Vec3 tip_now = link.position + link.orientation.rotate(Vec3{0.0, 0.0, -0.5});
  CHECK(tip_rest.y > 0.4);
  CHECK(tip_now.z < tip_rest.z);
}

TEST_CASE(multibody, bird2_tree_matches_the_model) {
  const Bird2Model model = makeBird2Model();
  const TreeDynamics dynamics(makeBird2Tree(model));
  CHECK(dynamics.jointCount() == static_cast<std::size_t>(kSurfaceCount));
  CHECK_NEAR(dynamics.totalMass(), kBird2TotalMass, 1e-12);
  const TreeState state = dynamics.restState();
  const Vec3 expected = model.centreOfMass();
  CHECK_NEAR((dynamics.centreOfMass(state) - expected).norm(), 0.0, 1e-12);
}
