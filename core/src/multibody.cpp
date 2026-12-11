#include "ornithopter/multibody.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace ornithopter {

namespace {

Mat3 rotateInertia(const Quat& orientation, const Mat3& inertia_local) {
  const Mat3 rotation = orientation.toMatrix();
  return rotation * inertia_local * rotation.transposed();
}

/// Inertia tensor of a point mass at offset d from the reference point: m (|d|^2 E - d d^T).
Mat3 pointMassInertia(double mass, const Vec3& d) {
  const double squared = d.squaredNorm();
  return Mat3::inertia(mass * (squared - d.x * d.x), mass * (squared - d.y * d.y), mass * (squared - d.z * d.z),
                       -mass * d.x * d.y, -mass * d.x * d.z, -mass * d.y * d.z);
}

void store(std::vector<double>& target, std::size_t offset, const Vec3& value) {
  target[offset] = value.x;
  target[offset + 1] = value.y;
  target[offset + 2] = value.z;
}

}  // namespace

bool solveLinearSystem(std::vector<double>& a, std::vector<double>& b, std::size_t n) {
  for (std::size_t column = 0; column < n; ++column) {
    std::size_t pivot = column;
    double largest = std::fabs(a[column * n + column]);
    for (std::size_t row = column + 1; row < n; ++row) {
      const double candidate = std::fabs(a[row * n + column]);
      if (candidate > largest) {
        largest = candidate;
        pivot = row;
      }
    }
    if (largest < 1e-300) {
      return false;
    }
    if (pivot != column) {
      for (std::size_t k = 0; k < n; ++k) {
        std::swap(a[column * n + k], a[pivot * n + k]);
      }
      std::swap(b[column], b[pivot]);
    }
    const double diagonal = a[column * n + column];
    for (std::size_t row = column + 1; row < n; ++row) {
      const double factor = a[row * n + column] / diagonal;
      if (factor == 0.0) {
        continue;
      }
      for (std::size_t k = column; k < n; ++k) {
        a[row * n + k] -= factor * a[column * n + k];
      }
      b[row] -= factor * b[column];
    }
  }
  for (std::size_t index = n; index-- > 0;) {
    double sum = b[index];
    for (std::size_t k = index + 1; k < n; ++k) {
      sum -= a[index * n + k] * b[k];
    }
    b[index] = sum / a[index * n + index];
  }
  return true;
}

TreeDynamics::TreeDynamics(TreeModel model) : model_(std::move(model)) {
  if (!(model_.base.mass > 0.0)) {
    throw std::invalid_argument("TreeDynamics: the base needs a positive mass");
  }
  for (TreeJoint& joint : model_.joints) {
    if (!(joint.body.mass > 0.0)) {
      throw std::invalid_argument("TreeDynamics: every link needs a positive mass");
    }
    joint.axis = normalized(joint.axis, Vec3{1.0, 0.0, 0.0});
  }
}

TreeState TreeDynamics::restState() const {
  TreeState state;
  state.q.assign(model_.joints.size(), 0.0);
  state.qd.assign(model_.joints.size(), 0.0);
  return state;
}

TreeDynamics::JointFrame TreeDynamics::jointFrame(const TreeState& state, std::size_t joint) const {
  const TreeJoint& definition = model_.joints[joint];
  JointFrame frame;
  const Quat rest_world = state.orientation * definition.rest_pose.orientation;
  frame.arm = state.orientation.rotate(definition.rest_pose.position);
  frame.axis = rest_world.rotate(definition.axis);
  frame.orientation = rest_world * Quat::fromAxisAngle(definition.axis, state.q[joint]);
  frame.com_offset = frame.orientation.rotate(definition.body.com);
  frame.angular_velocity = state.angular_velocity + frame.axis * state.qd[joint];
  frame.inertia = rotateInertia(frame.orientation, definition.body.inertia);
  return frame;
}

LinkKinematics TreeDynamics::baseKinematics(const TreeState& state) const {
  return LinkKinematics{state.position, state.orientation, state.linear_velocity, state.angular_velocity};
}

LinkKinematics TreeDynamics::linkKinematics(const TreeState& state, std::size_t joint) const {
  const JointFrame frame = jointFrame(state, joint);
  LinkKinematics kinematics;
  kinematics.position = state.position + frame.arm;
  kinematics.orientation = frame.orientation;
  kinematics.linear_velocity = state.linear_velocity + cross(state.angular_velocity, frame.arm);
  kinematics.angular_velocity = frame.angular_velocity;
  return kinematics;
}

std::vector<double> TreeDynamics::inertialForces(const TreeState& state, const Vec3& base_linear,
                                                 const Vec3& base_angular, const std::vector<double>& qdd) const {
  const std::size_t joint_count = model_.joints.size();
  std::vector<double> result(6 + joint_count, 0.0);
  const Vec3& omega = state.angular_velocity;

  // Base body.
  const Vec3 base_com = state.orientation.rotate(model_.base.com);
  const Vec3 base_com_acceleration = base_linear + cross(base_angular, base_com) + cross(omega, cross(omega, base_com));
  const Mat3 base_inertia = rotateInertia(state.orientation, model_.base.inertia);
  const Vec3 base_force = base_com_acceleration * model_.base.mass;
  const Vec3 base_moment = base_inertia * base_angular + cross(omega, base_inertia * omega);
  Vec3 force_sum = base_force;
  Vec3 moment_sum = base_moment + cross(base_com, base_force);

  for (std::size_t joint = 0; joint < joint_count; ++joint) {
    const TreeJoint& definition = model_.joints[joint];
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 joint_rate = frame.axis * state.qd[joint];
    // The joint axis turns with the base, hence the omega x (axis * qd) term.
    const Vec3 angular_acceleration = base_angular + frame.axis * qdd[joint] + cross(omega, joint_rate);
    const Vec3 origin_acceleration = base_linear + cross(base_angular, frame.arm) + cross(omega, cross(omega, frame.arm));
    const Vec3 com_acceleration = origin_acceleration + cross(angular_acceleration, frame.com_offset) +
                                  cross(frame.angular_velocity, cross(frame.angular_velocity, frame.com_offset));
    const Vec3 force = com_acceleration * definition.body.mass;
    const Vec3 moment = frame.inertia * angular_acceleration +
                        cross(frame.angular_velocity, frame.inertia * frame.angular_velocity);
    force_sum += force;
    moment_sum += moment + cross(frame.arm + frame.com_offset, force);
    result[6 + joint] = dot(frame.axis, moment + cross(frame.com_offset, force));
  }
  store(result, 0, force_sum);
  store(result, 3, moment_sum);
  return result;
}

std::vector<double> TreeDynamics::appliedForces(const TreeState& state, const TreeLoads& loads) const {
  const std::size_t joint_count = model_.joints.size();
  if (loads.links.size() != joint_count || loads.joint_torque.size() != joint_count) {
    throw std::invalid_argument("TreeDynamics: TreeLoads does not match the number of joints");
  }
  std::vector<double> result(6 + joint_count, 0.0);

  const Vec3 base_com = state.orientation.rotate(model_.base.com);
  const Vec3 base_weight = model_.gravity * model_.base.mass;
  Vec3 force_sum = base_weight + loads.base.force;
  Vec3 moment_sum = cross(base_com, base_weight) + loads.base.torque;

  for (std::size_t joint = 0; joint < joint_count; ++joint) {
    const TreeJoint& definition = model_.joints[joint];
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 weight = model_.gravity * definition.body.mass;
    const Wrench& wrench = loads.links[joint];

    force_sum += weight + wrench.force;
    moment_sum += cross(frame.arm + frame.com_offset, weight) + wrench.torque + cross(frame.arm, wrench.force);

    double torque = loads.joint_torque[joint];
    torque += dot(frame.axis, cross(frame.com_offset, weight) + wrench.torque);
    torque -= definition.damping * state.qd[joint];
    const double angle = state.q[joint];
    if (angle > definition.upper_limit) {
      torque -= definition.limit_stiffness * (angle - definition.upper_limit) + definition.limit_damping * state.qd[joint];
    } else if (angle < definition.lower_limit) {
      torque -= definition.limit_stiffness * (angle - definition.lower_limit) + definition.limit_damping * state.qd[joint];
    }
    result[6 + joint] = torque;
  }
  store(result, 0, force_sum);
  store(result, 3, moment_sum);
  return result;
}

TreeAccelerations TreeDynamics::accelerations(const TreeState& state, const TreeLoads& loads, bool fixed_base) const {
  const std::size_t joint_count = model_.joints.size();
  if (state.q.size() != joint_count || state.qd.size() != joint_count) {
    throw std::invalid_argument("TreeDynamics: the state does not match the number of joints");
  }
  requireSaneState(state);
  const std::size_t full = 6 + joint_count;
  const std::vector<double> zero_qdd(joint_count, 0.0);
  const std::vector<double> bias = inertialForces(state, Vec3{}, Vec3{}, zero_qdd);
  const std::vector<double> applied = appliedForces(state, loads);

  // The equations are linear in the accelerations: column k of the mass matrix is the inertial
  // force of a unit acceleration k in the same configuration at rest.  (Taking it at the actual
  // velocities and subtracting the velocity-dependent part loses the column in rounding when the
  // velocities are large.)
  TreeState at_rest = state;
  at_rest.linear_velocity = Vec3{};
  at_rest.angular_velocity = Vec3{};
  std::fill(at_rest.qd.begin(), at_rest.qd.end(), 0.0);
  const std::size_t first = fixed_base ? 6 : 0;
  const std::size_t n = full - first;
  std::vector<double> matrix(n * n, 0.0);
  std::vector<double> rhs(n, 0.0);
  for (std::size_t column = first; column < full; ++column) {
    Vec3 linear{};
    Vec3 angular{};
    std::vector<double> qdd(joint_count, 0.0);
    if (column == 0) {
      linear.x = 1.0;
    } else if (column == 1) {
      linear.y = 1.0;
    } else if (column == 2) {
      linear.z = 1.0;
    } else if (column == 3) {
      angular.x = 1.0;
    } else if (column == 4) {
      angular.y = 1.0;
    } else if (column == 5) {
      angular.z = 1.0;
    } else {
      qdd[column - 6] = 1.0;
    }
    const std::vector<double> forces = inertialForces(at_rest, linear, angular, qdd);
    for (std::size_t row = first; row < full; ++row) {
      matrix[(row - first) * n + (column - first)] = forces[row];
    }
  }
  for (std::size_t row = first; row < full; ++row) {
    rhs[row - first] = applied[row] - bias[row];
  }
  if (!solveLinearSystem(matrix, rhs, n)) {
    throw std::runtime_error("TreeDynamics: singular mass matrix");
  }

  TreeAccelerations result;
  result.qdd.assign(joint_count, 0.0);
  if (!fixed_base) {
    result.linear = Vec3{rhs[0], rhs[1], rhs[2]};
    result.angular = Vec3{rhs[3], rhs[4], rhs[5]};
  }
  for (std::size_t joint = 0; joint < joint_count; ++joint) {
    result.qdd[joint] = rhs[(6 - first) + joint];
  }
  return result;
}

void TreeDynamics::requireSaneState(const TreeState& state) const {
  bool sane = isFinite(state.position) && isFinite(state.linear_velocity) && isFinite(state.angular_velocity) &&
              std::isfinite(state.orientation.w + state.orientation.x + state.orientation.y + state.orientation.z) &&
              state.linear_velocity.norm() < 1e4 && state.angular_velocity.norm() < 1e5;
  for (std::size_t joint = 0; joint < state.q.size() && joint < state.qd.size(); ++joint) {
    sane = sane && std::isfinite(state.q[joint]) && std::fabs(state.qd[joint]) < 1e5;
  }
  if (!sane) {
    throw std::runtime_error("TreeDynamics: the state is not finite or absurdly fast - the simulation has diverged");
  }
}

Mat3 TreeDynamics::lockedInertia(const TreeState& state, const Vec3& about_world_point) const {
  const Vec3 base_com = state.position + state.orientation.rotate(model_.base.com);
  Mat3 total = rotateInertia(state.orientation, model_.base.inertia) +
               pointMassInertia(model_.base.mass, base_com - about_world_point);
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 com = state.position + frame.arm + frame.com_offset;
    total = total + frame.inertia + pointMassInertia(model_.joints[joint].body.mass, com - about_world_point);
  }
  return total;
}

void TreeDynamics::step(TreeState& state, const TreeLoads& loads, double dt, bool fixed_base) const {
  const TreeAccelerations acceleration = accelerations(state, loads, fixed_base);

  // What the momentum of the whole system has to be after the step: only gravity and the link
  // wrenches are external; joint torques, joint damping and end stops are internal.
  const bool balance = model_.conserve_momentum && !fixed_base;
  const double mass = totalMass();
  Vec3 com_before{};
  Vec3 momentum_target{};
  Vec3 spin_target{};
  if (balance) {
    com_before = centreOfMass(state);
    Vec3 force = model_.gravity * mass + loads.base.force;
    Vec3 moment = loads.base.torque + cross(state.position - com_before, loads.base.force);
    for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
      const JointFrame frame = jointFrame(state, joint);
      const Wrench& wrench = loads.links[joint];
      force += wrench.force;
      moment += wrench.torque + cross(state.position + frame.arm - com_before, wrench.force);
    }
    momentum_target = linearMomentum(state) + force * dt;
    spin_target = angularMomentum(state, com_before) + moment * dt;  // about the centre of mass
  }

  // Semi-implicit Euler: new velocities first, positions with the new velocities.
  if (!fixed_base) {
    state.linear_velocity += acceleration.linear * dt;
    state.angular_velocity += acceleration.angular * dt;
  }
  for (std::size_t joint = 0; joint < state.q.size(); ++joint) {
    state.qd[joint] += acceleration.qdd[joint] * dt;
    state.q[joint] += state.qd[joint] * dt;
  }
  state.position += state.linear_velocity * dt;
  state.orientation = integrateOrientation(state.orientation, state.angular_velocity, dt);

  if (balance) {
    // Angular momentum about the centre of mass: corrected with the base angular velocity
    // (turning everything together changes it by the locked inertia times the change).
    const Vec3 com_after = centreOfMass(state);
    const Vec3 spin_error = spin_target - angularMomentum(state, com_after);
    const Mat3 inertia = lockedInertia(state, com_after);
    std::vector<double> matrix(inertia.m.begin(), inertia.m.end());
    std::vector<double> correction = {spin_error.x, spin_error.y, spin_error.z};
    if (solveLinearSystem(matrix, correction, 3)) {
      state.angular_velocity += Vec3{correction[0], correction[1], correction[2]};
    }
    // Linear momentum: corrected with the base velocity (does not change the spin about the
    // centre of mass).  Then the centre of mass is put where that momentum takes it.
    state.linear_velocity += (momentum_target - linearMomentum(state)) / mass;
    const Vec3 com_target = com_before + momentum_target * (dt / mass);
    state.position += com_target - com_after;
  }
}

double TreeDynamics::totalMass() const {
  double total = model_.base.mass;
  for (const TreeJoint& joint : model_.joints) {
    total += joint.body.mass;
  }
  return total;
}

double TreeDynamics::kineticEnergy(const TreeState& state) const {
  const Vec3& omega = state.angular_velocity;
  const Vec3 base_com = state.orientation.rotate(model_.base.com);
  const Vec3 base_velocity = state.linear_velocity + cross(omega, base_com);
  const Mat3 base_inertia = rotateInertia(state.orientation, model_.base.inertia);
  double energy = 0.5 * model_.base.mass * base_velocity.squaredNorm() + 0.5 * dot(omega, base_inertia * omega);
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 velocity =
        state.linear_velocity + cross(omega, frame.arm) + cross(frame.angular_velocity, frame.com_offset);
    energy += 0.5 * model_.joints[joint].body.mass * velocity.squaredNorm() +
              0.5 * dot(frame.angular_velocity, frame.inertia * frame.angular_velocity);
  }
  return energy;
}

double TreeDynamics::potentialEnergy(const TreeState& state) const {
  const Vec3 base_com = state.position + state.orientation.rotate(model_.base.com);
  double energy = -model_.base.mass * dot(model_.gravity, base_com);
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 com = state.position + frame.arm + frame.com_offset;
    energy -= model_.joints[joint].body.mass * dot(model_.gravity, com);
  }
  return energy;
}

Vec3 TreeDynamics::linearMomentum(const TreeState& state) const {
  const Vec3& omega = state.angular_velocity;
  const Vec3 base_com = state.orientation.rotate(model_.base.com);
  Vec3 momentum = (state.linear_velocity + cross(omega, base_com)) * model_.base.mass;
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 velocity =
        state.linear_velocity + cross(omega, frame.arm) + cross(frame.angular_velocity, frame.com_offset);
    momentum += velocity * model_.joints[joint].body.mass;
  }
  return momentum;
}

Vec3 TreeDynamics::angularMomentum(const TreeState& state, const Vec3& about_world_point) const {
  const Vec3& omega = state.angular_velocity;
  const Vec3 base_com_offset = state.orientation.rotate(model_.base.com);
  const Vec3 base_com = state.position + base_com_offset;
  const Vec3 base_velocity = state.linear_velocity + cross(omega, base_com_offset);
  const Mat3 base_inertia = rotateInertia(state.orientation, model_.base.inertia);
  Vec3 momentum = base_inertia * omega + cross(base_com - about_world_point, base_velocity * model_.base.mass);
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    const Vec3 com = state.position + frame.arm + frame.com_offset;
    const Vec3 velocity =
        state.linear_velocity + cross(omega, frame.arm) + cross(frame.angular_velocity, frame.com_offset);
    momentum += frame.inertia * frame.angular_velocity +
                cross(com - about_world_point, velocity * model_.joints[joint].body.mass);
  }
  return momentum;
}

Vec3 TreeDynamics::centreOfMass(const TreeState& state) const {
  Vec3 weighted = (state.position + state.orientation.rotate(model_.base.com)) * model_.base.mass;
  for (std::size_t joint = 0; joint < model_.joints.size(); ++joint) {
    const JointFrame frame = jointFrame(state, joint);
    weighted += (state.position + frame.arm + frame.com_offset) * model_.joints[joint].body.mass;
  }
  return weighted / totalMass();
}

TreeModel makeBird2Tree(const Bird2Model& model) {
  TreeModel tree;
  tree.base = model.body;
  tree.joints.reserve(kSurfaceCount);
  for (int index = 0; index < kSurfaceCount; ++index) {
    const std::size_t i = static_cast<std::size_t>(index);
    const HingeDefinition& hinge = model.hinges[i];
    TreeJoint joint;
    joint.rest_pose = hinge.rest_pose;
    joint.axis = hinge.joint_axis;
    joint.body = model.surface_bodies[i];
    joint.lower_limit = hinge.lower_limit;
    joint.upper_limit = hinge.upper_limit;
    joint.damping = hinge.damping;
    tree.joints.push_back(joint);
  }
  return tree;
}

}  // namespace ornithopter
