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
  if (model_.links.empty()) {
    throw std::invalid_argument("TreeDynamics: the tree has no links");
  }
  if (model_.links[0].parent != -1) {
    throw std::invalid_argument("TreeDynamics: link 0 must be the base (parent -1)");
  }
  dof_count_ = 0;
  for (std::size_t i = 0; i < model_.links.size(); ++i) {
    TreeLink& link = model_.links[i];
    if (i > 0 && (link.parent < 0 || static_cast<std::size_t>(link.parent) >= i)) {
      throw std::invalid_argument("TreeDynamics: every parent must come before its child");
    }
    if (!(link.body.mass > 0.0)) {
      throw std::invalid_argument("TreeDynamics: every link needs a positive mass");
    }
    if (i == 0) {
      link.revolute = false;
    }
    link.axis = normalized(link.axis, Vec3{1.0, 0.0, 0.0});
    link.dof = link.revolute ? static_cast<int>(dof_count_++) : -1;
  }
}

TreeState TreeDynamics::restState() const {
  TreeState state;
  state.q.assign(dof_count_, 0.0);
  state.qd.assign(dof_count_, 0.0);
  return state;
}

std::vector<TreeDynamics::Frame> TreeDynamics::frames(const TreeState& state) const {
  const std::size_t count = model_.links.size();
  std::vector<Frame> result(count);
  for (std::size_t i = 0; i < count; ++i) {
    const TreeLink& link = model_.links[i];
    Frame& frame = result[i];
    if (i == 0) {
      frame.origin = state.position;
      frame.orientation = state.orientation;
      frame.axis = Vec3{};
      frame.angular_velocity = state.angular_velocity;
      frame.linear_velocity = state.linear_velocity;
    } else {
      const Frame& parent = result[static_cast<std::size_t>(link.parent)];
      const Quat rest = parent.orientation * link.rest_pose.orientation;
      frame.origin = parent.origin + parent.orientation.rotate(link.rest_pose.position);
      frame.linear_velocity = parent.linear_velocity + cross(parent.angular_velocity, frame.origin - parent.origin);
      if (link.revolute) {
        const std::size_t dof = static_cast<std::size_t>(link.dof);
        frame.orientation = rest * Quat::fromAxisAngle(link.axis, state.q[dof]);
        frame.axis = rest.rotate(link.axis);
        frame.angular_velocity = parent.angular_velocity + frame.axis * state.qd[dof];
      } else {
        frame.orientation = rest;
        frame.axis = Vec3{};
        frame.angular_velocity = parent.angular_velocity;
      }
    }
    frame.com = frame.origin + frame.orientation.rotate(link.body.com);
    frame.inertia = rotateInertia(frame.orientation, link.body.inertia);
  }
  return result;
}

std::vector<LinkState> TreeDynamics::linkStates(const TreeState& state) const {
  const std::vector<Frame> all = frames(state);
  std::vector<LinkState> result(all.size());
  for (std::size_t i = 0; i < all.size(); ++i) {
    result[i] = LinkState{all[i].origin, all[i].orientation, all[i].linear_velocity, all[i].angular_velocity};
  }
  return result;
}

LinkState TreeDynamics::linkState(const TreeState& state, std::size_t link) const {
  return linkStates(state).at(link);
}

std::vector<double> TreeDynamics::inertialForces(const TreeState& state, const std::vector<Frame>& frames,
                                                 const Vec3& base_linear, const Vec3& base_angular,
                                                 const std::vector<double>& qdd, bool with_velocity) const {
  const std::size_t count = model_.links.size();
  std::vector<Vec3> angular_acceleration(count);
  std::vector<Vec3> origin_acceleration(count);
  std::vector<Vec3> force(count);
  std::vector<Vec3> moment(count);  // about the link origin
  for (std::size_t i = 0; i < count; ++i) {
    const TreeLink& link = model_.links[i];
    const Frame& frame = frames[i];
    if (i == 0) {
      angular_acceleration[i] = base_angular;
      origin_acceleration[i] = base_linear;
    } else {
      const std::size_t p = static_cast<std::size_t>(link.parent);
      const Frame& parent = frames[p];
      const Vec3 arm = frame.origin - parent.origin;
      Vec3 alpha = angular_acceleration[p];
      Vec3 acceleration = origin_acceleration[p] + cross(angular_acceleration[p], arm);
      if (with_velocity) {
        acceleration += cross(parent.angular_velocity, cross(parent.angular_velocity, arm));
      }
      if (link.revolute) {
        const std::size_t dof = static_cast<std::size_t>(link.dof);
        alpha += frame.axis * qdd[dof];
        if (with_velocity) {
          // The joint axis turns with the parent.
          alpha += cross(parent.angular_velocity, frame.axis * state.qd[dof]);
        }
      }
      angular_acceleration[i] = alpha;
      origin_acceleration[i] = acceleration;
    }
    const Vec3 offset = frame.com - frame.origin;
    Vec3 com_acceleration = origin_acceleration[i] + cross(angular_acceleration[i], offset);
    Vec3 inertial_moment = frame.inertia * angular_acceleration[i];
    if (with_velocity) {
      com_acceleration += cross(frame.angular_velocity, cross(frame.angular_velocity, offset));
      inertial_moment += cross(frame.angular_velocity, frame.inertia * frame.angular_velocity);
    }
    force[i] = com_acceleration * link.body.mass;
    moment[i] = inertial_moment + cross(offset, force[i]);
  }
  // Backward pass: each link carries its whole subtree.
  for (std::size_t i = count; i-- > 1;) {
    const std::size_t p = static_cast<std::size_t>(model_.links[i].parent);
    force[p] += force[i];
    moment[p] += moment[i] + cross(frames[i].origin - frames[p].origin, force[i]);
  }
  std::vector<double> result(6 + dof_count_, 0.0);
  store(result, 0, force[0]);
  store(result, 3, moment[0]);
  for (std::size_t i = 1; i < count; ++i) {
    const TreeLink& link = model_.links[i];
    if (link.revolute) {
      result[6 + static_cast<std::size_t>(link.dof)] = dot(frames[i].axis, moment[i]);
    }
  }
  return result;
}

std::vector<double> TreeDynamics::appliedForces(const TreeState& state, const std::vector<Frame>& frames,
                                                const TreeLoads& loads) const {
  const std::size_t count = model_.links.size();
  if (loads.links.size() != count || loads.joint_torque.size() != dof_count_) {
    throw std::invalid_argument("TreeDynamics: TreeLoads does not match the tree");
  }
  std::vector<Vec3> force(count);
  std::vector<Vec3> moment(count);  // about the link origin
  for (std::size_t i = 0; i < count; ++i) {
    const TreeLink& link = model_.links[i];
    const Frame& frame = frames[i];
    const Vec3 weight = model_.gravity * link.body.mass;
    force[i] = weight + loads.links[i].force;
    moment[i] = cross(frame.com - frame.origin, weight) + loads.links[i].torque;
  }
  for (std::size_t i = count; i-- > 1;) {
    const std::size_t p = static_cast<std::size_t>(model_.links[i].parent);
    force[p] += force[i];
    moment[p] += moment[i] + cross(frames[i].origin - frames[p].origin, force[i]);
  }
  std::vector<double> result(6 + dof_count_, 0.0);
  store(result, 0, force[0]);
  store(result, 3, moment[0]);
  for (std::size_t i = 1; i < count; ++i) {
    const TreeLink& link = model_.links[i];
    if (!link.revolute) {
      continue;
    }
    const std::size_t dof = static_cast<std::size_t>(link.dof);
    double torque = loads.joint_torque[dof] + dot(frames[i].axis, moment[i]);
    torque -= link.damping * state.qd[dof];
    const double angle = state.q[dof];
    if (angle > link.upper_limit) {
      torque -= link.limit_stiffness * (angle - link.upper_limit) + link.limit_damping * state.qd[dof];
    } else if (angle < link.lower_limit) {
      torque -= link.limit_stiffness * (angle - link.lower_limit) + link.limit_damping * state.qd[dof];
    }
    result[6 + dof] = torque;
  }
  return result;
}

TreeAccelerations TreeDynamics::accelerations(const TreeState& state, const TreeLoads& loads, bool fixed_base) const {
  if (state.q.size() != dof_count_ || state.qd.size() != dof_count_) {
    throw std::invalid_argument("TreeDynamics: the state does not match the number of joints");
  }
  requireSaneState(state);
  const std::vector<Frame> all = frames(state);
  const std::size_t full = 6 + dof_count_;
  const std::vector<double> zero_qdd(dof_count_, 0.0);
  const std::vector<double> bias = inertialForces(state, all, Vec3{}, Vec3{}, zero_qdd, true);
  const std::vector<double> applied = appliedForces(state, all, loads);

  const std::size_t first = fixed_base ? 6 : 0;
  const std::size_t n = full - first;
  std::vector<double> matrix(n * n, 0.0);
  std::vector<double> rhs(n, 0.0);
  for (std::size_t column = first; column < full; ++column) {
    Vec3 linear{};
    Vec3 angular{};
    std::vector<double> qdd(dof_count_, 0.0);
    if (column < 3) {
      (column == 0 ? linear.x : column == 1 ? linear.y : linear.z) = 1.0;
    } else if (column < 6) {
      (column == 3 ? angular.x : column == 4 ? angular.y : angular.z) = 1.0;
    } else {
      qdd[column - 6] = 1.0;
    }
    const std::vector<double> forces = inertialForces(state, all, linear, angular, qdd, false);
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
  result.qdd.assign(dof_count_, 0.0);
  if (!fixed_base) {
    result.linear = Vec3{rhs[0], rhs[1], rhs[2]};
    result.angular = Vec3{rhs[3], rhs[4], rhs[5]};
  }
  for (std::size_t dof = 0; dof < dof_count_; ++dof) {
    result.qdd[dof] = rhs[(6 - first) + dof];
  }
  return result;
}

void TreeDynamics::requireSaneState(const TreeState& state) const {
  bool sane = isFinite(state.position) && isFinite(state.linear_velocity) && isFinite(state.angular_velocity) &&
              std::isfinite(state.orientation.w + state.orientation.x + state.orientation.y + state.orientation.z) &&
              state.linear_velocity.norm() < 1e4 && state.angular_velocity.norm() < 1e5;
  for (std::size_t dof = 0; dof < state.q.size() && dof < state.qd.size(); ++dof) {
    sane = sane && std::isfinite(state.q[dof]) && std::fabs(state.qd[dof]) < 1e5;
  }
  if (!sane) {
    throw std::runtime_error("TreeDynamics: the state is not finite or absurdly fast - the simulation has diverged");
  }
}

Mat3 TreeDynamics::lockedInertia(const std::vector<Frame>& frames, const Vec3& about_world_point) const {
  Mat3 total;
  for (std::size_t i = 0; i < frames.size(); ++i) {
    total = total + frames[i].inertia + pointMassInertia(model_.links[i].body.mass, frames[i].com - about_world_point);
  }
  return total;
}

void TreeDynamics::step(TreeState& state, const TreeLoads& loads, double dt, bool fixed_base) const {
  const TreeAccelerations acceleration = accelerations(state, loads, fixed_base);

  // What the momentum of the whole tree has to be after the step: only gravity and the link wrenches
  // are external; joint torques, joint damping and end stops are internal.
  const bool balance = model_.conserve_momentum && !fixed_base;
  const double mass = totalMass();
  Vec3 com_before{};
  Vec3 momentum_target{};
  Vec3 spin_target{};
  if (balance) {
    const std::vector<Frame> before = frames(state);
    com_before = centreOfMass(state);
    Vec3 force = model_.gravity * mass;
    Vec3 moment{};
    for (std::size_t i = 0; i < before.size(); ++i) {
      const Wrench& wrench = loads.links[i];
      force += wrench.force;
      moment += wrench.torque + cross(before[i].origin - com_before, wrench.force);
    }
    momentum_target = linearMomentum(state) + force * dt;
    spin_target = angularMomentum(state, com_before) + moment * dt;  // about the centre of mass
  }

  // Semi-implicit Euler: new velocities first, positions with the new velocities.
  if (!fixed_base) {
    state.linear_velocity += acceleration.linear * dt;
    state.angular_velocity += acceleration.angular * dt;
  }
  for (std::size_t dof = 0; dof < state.q.size(); ++dof) {
    state.qd[dof] += acceleration.qdd[dof] * dt;
    state.q[dof] += state.qd[dof] * dt;
  }
  state.position += state.linear_velocity * dt;
  state.orientation = integrateOrientation(state.orientation, state.angular_velocity, dt);

  if (balance) {
    // Angular momentum about the centre of mass: corrected with the base angular velocity (turning
    // everything together changes it by the locked inertia times the change).
    const Vec3 com_after = centreOfMass(state);
    const Vec3 spin_error = spin_target - angularMomentum(state, com_after);
    const Mat3 inertia = lockedInertia(frames(state), com_after);
    std::vector<double> matrix(inertia.m.begin(), inertia.m.end());
    std::vector<double> correction = {spin_error.x, spin_error.y, spin_error.z};
    if (solveLinearSystem(matrix, correction, 3)) {
      state.angular_velocity += Vec3{correction[0], correction[1], correction[2]};
    }
    // Linear momentum: corrected with the base velocity (does not change the spin about the centre of
    // mass).  Then the centre of mass is put where that momentum takes it.
    state.linear_velocity += (momentum_target - linearMomentum(state)) / mass;
    const Vec3 com_target = com_before + momentum_target * (dt / mass);
    state.position += com_target - com_after;
  }
}

double TreeDynamics::totalMass() const {
  double total = 0.0;
  for (const TreeLink& link : model_.links) {
    total += link.body.mass;
  }
  return total;
}

double TreeDynamics::kineticEnergy(const TreeState& state) const {
  const std::vector<Frame> all = frames(state);
  double energy = 0.0;
  for (std::size_t i = 0; i < all.size(); ++i) {
    const Frame& frame = all[i];
    const Vec3 velocity = frame.linear_velocity + cross(frame.angular_velocity, frame.com - frame.origin);
    energy += 0.5 * model_.links[i].body.mass * velocity.squaredNorm() +
              0.5 * dot(frame.angular_velocity, frame.inertia * frame.angular_velocity);
  }
  return energy;
}

double TreeDynamics::potentialEnergy(const TreeState& state) const {
  const std::vector<Frame> all = frames(state);
  double energy = 0.0;
  for (std::size_t i = 0; i < all.size(); ++i) {
    energy -= model_.links[i].body.mass * dot(model_.gravity, all[i].com);
  }
  return energy;
}

Vec3 TreeDynamics::linearMomentum(const TreeState& state) const {
  const std::vector<Frame> all = frames(state);
  Vec3 momentum{};
  for (std::size_t i = 0; i < all.size(); ++i) {
    const Frame& frame = all[i];
    const Vec3 velocity = frame.linear_velocity + cross(frame.angular_velocity, frame.com - frame.origin);
    momentum += velocity * model_.links[i].body.mass;
  }
  return momentum;
}

Vec3 TreeDynamics::angularMomentum(const TreeState& state, const Vec3& about_world_point) const {
  const std::vector<Frame> all = frames(state);
  Vec3 momentum{};
  for (std::size_t i = 0; i < all.size(); ++i) {
    const Frame& frame = all[i];
    const Vec3 velocity = frame.linear_velocity + cross(frame.angular_velocity, frame.com - frame.origin);
    momentum += frame.inertia * frame.angular_velocity +
                cross(frame.com - about_world_point, velocity * model_.links[i].body.mass);
  }
  return momentum;
}

Vec3 TreeDynamics::centreOfMass(const TreeState& state) const {
  const std::vector<Frame> all = frames(state);
  Vec3 weighted{};
  for (std::size_t i = 0; i < all.size(); ++i) {
    weighted += all[i].com * model_.links[i].body.mass;
  }
  return weighted / totalMass();
}

}  // namespace ornithopter
