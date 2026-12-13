#include "ornithopter/flight_sim.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace ornithopter {

TreeModel makeTreeModel(const Airframe& airframe) {
  TreeModel model;
  for (const AirframeLink& link : airframe.links) {
    TreeLink tree_link;
    tree_link.parent = link.parent;
    tree_link.revolute = link.parent >= 0 && link.joint_type == JointType::kRevolute;
    tree_link.rest_pose = link.joint_pose;
    tree_link.axis = link.axis;
    tree_link.body = link.inertial;
    tree_link.lower_limit = link.lower_limit;
    tree_link.upper_limit = link.upper_limit;
    tree_link.damping = link.damping;
    model.links.push_back(tree_link);
  }
  return model;
}

namespace {

Airframe withoutLogs(const Airframe& airframe) {
  Airframe quiet = airframe;
  quiet.logs = LogSettings{};
  return quiet;
}

/// Body link orientation for a flight-frame attitude.
Quat bodyOrientation(const Airframe& airframe, double pitch_up, double heading) {
  return Quat::fromRpy(0.0, -pitch_up, heading) * airframe.flight_frame.conjugate();
}

/// Joint coordinates of the control joints for given mixer commands.
void holdControls(const Airframe& airframe, double elevator, double roll, double rudder, TreeState& state) {
  for (const ControlSurfaceSpec& control : airframe.controls) {
    const int dof = airframe.links[static_cast<std::size_t>(control.link)].dof;
    if (dof < 0) {
      continue;
    }
    const double deflection =
        clampValue(control.trim + control.pitch_gain * elevator + control.roll_gain * roll + control.yaw_gain * rudder,
                   -std::fabs(control.limit), std::fabs(control.limit));
    state.q[static_cast<std::size_t>(dof)] = control.up_sign * deflection;
  }
}

/// True when link `descendant` is `ancestor` or lies below it in the tree.
bool inSubtree(const Airframe& airframe, int descendant, int ancestor) {
  int link = descendant;
  while (link >= 0) {
    if (link == ancestor) {
      return true;
    }
    link = airframe.links[static_cast<std::size_t>(link)].parent;
  }
  return false;
}

}  // namespace

// ------------------------------------------------------------------------------------------ FlightSim

FlightSim::FlightSim(const Airframe& airframe, const FlightSimConfig& config)
    : airframe_(airframe),
      config_(config),
      aero_(airframe),
      drive_(airframe),
      control_(airframe),
      dynamics_(makeTreeModel(airframe)),
      state_(dynamics_.restState()) {}

void FlightSim::setBodyState(const Vec3& position, const Quat& orientation, const Vec3& velocity) {
  state_ = dynamics_.restState();
  state_.position = position;
  state_.orientation = orientation.normalizedQuat();
  state_.linear_velocity = velocity;
}

void FlightSim::start() {
  const Pose pose = aero_.startPose();
  setBodyState(pose.position, pose.orientation, Vec3{});
  drive_.reset();
  control_.reset();
  start_pending_ = true;
}

const FlightSample& FlightSim::step(const PilotCommand& command) {
  const double dt = config_.dt;
  const std::vector<LinkState> links = dynamics_.linkStates(state_);

  FlightSample sample;
  sample.time = time_;
  sample.body = links[0];

  // ---- drive and height controller -------------------------------------------------------------------------
  DriveInput drive_input;
  drive_input.time = time_;
  drive_input.dt = dt;
  drive_input.height = sample.body.position.z;
  drive_input.vertical_speed = sample.body.linear_velocity.z;
  drive_input.joint_angle = state_.q;
  drive_input.joint_rate = state_.qd;
  drive_input.frequency_command = command.frequency;
  drive_input.height_hold = command.height_hold;
  drive_input.height_setpoint = command.height_setpoint;
  drive_input.climb_stick = command.climb_stick;
  sample.drive = drive_.update(drive_input);

  // ---- attitude control ---------------------------------------------------------------------------------------
  ControlInput control_input;
  control_input.time = time_;
  control_input.dt = dt;
  control_input.body_orientation = sample.body.orientation;
  control_input.body_angular_velocity = sample.body.angular_velocity;
  control_input.body_linear_velocity = sample.body.linear_velocity;
  control_input.air_velocity = sample_.aero.air_velocity;  // of the previous step (as a sensor would)
  control_input.joint_angle = state_.q;
  control_input.joint_rate = state_.qd;
  control_input.pitch_stick = command.pitch_stick;
  control_input.roll_stick = command.roll_stick;
  control_input.yaw_stick = command.yaw_stick;
  control_input.use_pitch_setpoint = command.use_pitch_setpoint;
  control_input.pitch_setpoint = command.pitch_setpoint;
  control_input.use_roll_setpoint = command.use_roll_setpoint;
  control_input.roll_setpoint = command.roll_setpoint;
  control_input.direct = command.direct;
  control_input.elevator = command.elevator;
  control_input.roll = command.roll;
  control_input.rudder = command.rudder;
  sample.control = control_.update(control_input);

  // ---- aerodynamics -------------------------------------------------------------------------------------------
  AeroInput aero_input;
  aero_input.time = time_;
  aero_input.dt = dt;
  aero_input.links = links;
  aero_input.start_requested = start_pending_;
  aero_input.head_stick = command.head_stick;
  aero_input.roll_stick = command.roll_stick;
  start_pending_ = false;
  sample.aero = aero_.update(aero_input);

  // ---- what a Gazebo system applies ---------------------------------------------------------------------------
  TreeLoads loads(links.size(), dynamics_.dofCount());
  for (std::size_t k = 0; k < links.size() && k < sample.aero.links.size(); ++k) {
    loads.links[k] = sample.aero.links[k];
  }
  if (sample.aero.launch_active) {
    for (std::size_t k = 0; k < links.size(); ++k) {
      const RigidBodyProperties& body = airframe_.links[k].inertial;
      const Vec3 force = sample.aero.launch_acceleration * body.mass;
      loads.links[k].force += force;
      loads.links[k].torque += cross(links[k].orientation.rotate(body.com), force);
    }
  }
  const std::vector<double> springs = passiveJointTorques(airframe_, state_.q);
  for (std::size_t dof = 0; dof < springs.size(); ++dof) {
    loads.joint_torque[dof] += springs[dof];
  }
  for (std::size_t i = 0; i < airframe_.drive.joints.size() && i < sample.drive.joint_torque.size(); ++i) {
    const int dof = airframe_.links[static_cast<std::size_t>(airframe_.drive.joints[i].link)].dof;
    loads.joint_torque[static_cast<std::size_t>(dof)] += sample.drive.joint_torque[i];
  }
  for (std::size_t k = 0; k < airframe_.controls.size() && k < sample.control.joint_torque.size(); ++k) {
    const int dof = airframe_.links[static_cast<std::size_t>(airframe_.controls[k].link)].dof;
    loads.joint_torque[static_cast<std::size_t>(dof)] += sample.control.joint_torque[k];
  }
  if (sample.drive.wingbeat_completed) {
    wingbeats_.push_back(aero_.recordDriveWingbeat(sample.drive.wingbeat));
  }

  dynamics_.step(state_, loads, dt, config_.fixed_base);
  time_ += dt;
  sample_ = sample;
  return sample_;
}

const FlightSample& FlightSim::run(const PilotCommand& command, double duration) {
  const long steps = static_cast<long>(std::llround(duration / config_.dt));
  for (long k = 0; k < steps; ++k) {
    step(command);
  }
  return sample_;
}

// ------------------------------------------------------------------------------------------ analysis

FlapAverages averagePrescribedFlapping(const Airframe& airframe_in, const PrescribedCondition& condition) {
  const Airframe airframe = withoutLogs(airframe_in);
  AeroLogic aero(airframe);
  const TreeDynamics dynamics(makeTreeModel(airframe));
  const bool have_drive = airframe.drive.present && !airframe.drive.joints.empty();
  const FlapMechanism mechanism = makeFlapMechanism(airframe.drive.params);

  TreeState state = dynamics.restState();
  state.position = Vec3{0.0, 0.0, 10.0};
  state.orientation = bodyOrientation(airframe, condition.pitch_up, 0.0);
  const double horizontal_speed = condition.speed * std::cos(condition.flight_path_angle);
  state.linear_velocity = Vec3{horizontal_speed * std::cos(condition.sideslip),
                               horizontal_speed * std::sin(condition.sideslip),
                               condition.speed * std::sin(condition.flight_path_angle)};
  holdControls(airframe, condition.elevator, condition.roll, condition.rudder, state);

  const bool flapping = condition.frequency > 0.0 && have_drive;
  const double period = flapping ? 1.0 / condition.frequency : 0.5;
  const int steps_per_cycle = std::max(condition.steps_per_cycle, 20);
  const double dt = period / steps_per_cycle;
  const double omega = flapping ? kTwoPi * condition.frequency : 0.0;
  const long settle_steps = static_cast<long>(std::max(condition.settle_cycles, 0)) * steps_per_cycle;
  const long average_steps = static_cast<long>(std::max(condition.average_cycles, 1)) * steps_per_cycle;
  // Start the mechanism at mid stroke, like the sinusoid.
  const double crank_start = condition.use_mechanism ? mechanism.crankAngleNear(mechanism.linkage().midStroke()) : 0.0;

  FlapAverages result;
  result.lift_min = 1e300;
  result.lift_max = -1e300;
  std::vector<double> up_rate(airframe.drive.joints.size(), 0.0);
  for (long k = 0; k < settle_steps + average_steps; ++k) {
    const double time = static_cast<double>(k) * dt;
    for (std::size_t i = 0; i < airframe.drive.joints.size(); ++i) {
      const DrivenJointSpec& joint = airframe.drive.joints[i];
      double angle = condition.glide_wing_angle;
      double rate = 0.0;
      if (flapping) {
        if (condition.use_mechanism) {
          const double psi = crank_start + omega * time;
          angle = joint.gain * mechanism.wingAngle(joint.side, psi);
          rate = joint.gain * mechanism.ratio(joint.side, psi) * omega;
        } else {
          angle = condition.mid_stroke + condition.amplitude * std::sin(omega * time);
          rate = condition.amplitude * omega * std::cos(omega * time);
        }
      }
      const std::size_t dof = static_cast<std::size_t>(airframe.links[static_cast<std::size_t>(joint.link)].dof);
      state.q[dof] = joint.up_sign * angle;
      state.qd[dof] = joint.up_sign * rate;
      up_rate[i] = rate;
    }

    AeroInput input;
    input.time = time;
    input.dt = dt;
    input.links = dynamics.linkStates(state);
    const AeroOutput output = aero.update(input);
    if (k < settle_steps) {
      continue;
    }
    result.lift += output.forces.lift;
    result.thrust += output.forces.thrust;
    result.wing_lift += output.forces.wing_lift;
    result.wing_thrust += output.forces.wing_thrust;
    result.pitch_moment_nose_up += -output.total_moment_body.y;
    result.roll_moment_right += output.total_moment_body.x;
    result.yaw_moment_left += output.total_moment_body.z;
    const Quat flight = input.links[0].orientation * airframe.flight_frame;
    result.side_force_left += flight.inverseRotate(output.total_force).y;
    result.lift_min = std::min(result.lift_min, output.forces.lift);
    result.lift_max = std::max(result.lift_max, output.forces.lift);
    for (std::size_t i = 0; i < airframe.drive.joints.size(); ++i) {
      const DrivenJointSpec& joint = airframe.drive.joints[i];
      const LinkState& hinge_link = input.links[static_cast<std::size_t>(joint.link)];
      const Vec3 up_axis =
          hinge_link.orientation.rotate(airframe.links[static_cast<std::size_t>(joint.link)].axis * joint.up_sign);
      // Aerodynamic moment of the whole subtree about the hinge.
      Vec3 moment{};
      for (std::size_t m = 0; m < input.links.size(); ++m) {
        if (inSubtree(airframe, static_cast<int>(m), joint.link)) {
          moment += output.links[m].torque + cross(input.links[m].position - hinge_link.position, output.links[m].force);
        }
      }
      const double hinge_moment = dot(moment, up_axis);
      result.aero_power += -hinge_moment * up_rate[i];
      result.hinge_moment_peak = std::max(result.hinge_moment_peak, std::fabs(hinge_moment));
    }
  }
  const double count = static_cast<double>(average_steps);
  result.lift /= count;
  result.thrust /= count;
  result.wing_lift /= count;
  result.wing_thrust /= count;
  result.pitch_moment_nose_up /= count;
  result.roll_moment_right /= count;
  result.yaw_moment_left /= count;
  result.side_force_left /= count;
  result.aero_power /= count;
  return result;
}

double selfPropelledSpeed(const Airframe& airframe, PrescribedCondition condition, double speed_min,
                          double speed_max) {
  const auto net_thrust = [&](double speed) {
    condition.speed = speed;
    return averagePrescribedFlapping(airframe, condition).thrust;
  };
  const int intervals = 24;
  double low = -1.0;
  double high = -1.0;
  double previous_speed = speed_min;
  double previous_value = net_thrust(speed_min);
  for (int k = 1; k <= intervals; ++k) {
    const double speed = speed_min + (speed_max - speed_min) * k / intervals;
    const double value = net_thrust(speed);
    if (previous_value > 0.0 && value <= 0.0) {
      low = previous_speed;
      high = speed;
    }
    previous_speed = speed;
    previous_value = value;
  }
  if (low < 0.0) {
    return -1.0;
  }
  for (int iteration = 0; iteration < 24; ++iteration) {
    const double middle = 0.5 * (low + high);
    if (net_thrust(middle) > 0.0) {
      low = middle;
    } else {
      high = middle;
    }
  }
  return 0.5 * (low + high);
}

LevelTrim levelFlightTrim(const Airframe& airframe, double speed, const LevelTrimOptions& options) {
  const double weight = airframe.totalMass() * kGravity;

  PrescribedCondition condition;
  condition.speed = speed;
  condition.use_mechanism = options.use_mechanism;
  condition.amplitude = options.amplitude;
  condition.mid_stroke = options.mid_stroke;
  condition.steps_per_cycle = options.steps_per_cycle;
  condition.settle_cycles = options.settle_cycles;
  condition.average_cycles = options.average_cycles;

  LevelTrim result;
  result.speed = speed;

  std::array<double, 3> x = {clampValue(options.pitch_guess, options.pitch_min, options.pitch_max),
                             clampValue(options.frequency_guess, options.frequency_min, options.frequency_max),
                             clampValue(options.elevator_guess, -options.elevator_limit, options.elevator_limit)};
  const std::array<double, 3> lower = {options.pitch_min, options.frequency_min, -options.elevator_limit};
  const std::array<double, 3> upper = {options.pitch_max, options.frequency_max, options.elevator_limit};
  const std::array<double, 3> probe = {degToRad(0.5), 0.1, degToRad(1.0)};
  const std::array<double, 3> max_step = {degToRad(3.0), 1.0, degToRad(6.0)};
  const double force_tolerance = 0.003 * weight;
  const double moment_tolerance = 0.003 * weight * 0.05;

  FlapAverages averages;
  const auto residuals = [&](const std::array<double, 3>& point) {
    condition.pitch_up = point[0];
    condition.frequency = point[1];
    condition.elevator = point[2];
    averages = averagePrescribedFlapping(airframe, condition);
    ++result.evaluations;
    return std::array<double, 3>{averages.lift - weight, averages.thrust, averages.pitch_moment_nose_up};
  };
  const auto residual_norm = [&](const std::array<double, 3>& values) {
    const double lift = values[0] / weight;
    const double thrust = values[1] / weight;
    const double moment = values[2] / (weight * 0.05);
    return std::sqrt(lift * lift + thrust * thrust + moment * moment);
  };

  std::array<double, 3> r = residuals(x);
  FlapAverages averages_at_x = averages;
  for (int iteration = 0; iteration < options.max_iterations; ++iteration) {
    if (std::fabs(r[0]) < force_tolerance && std::fabs(r[1]) < force_tolerance && std::fabs(r[2]) < moment_tolerance) {
      result.found = true;
      break;
    }
    std::array<std::array<double, 4>, 3> system{};
    for (std::size_t column = 0; column < 3; ++column) {
      std::array<double, 3> shifted = x;
      const double step = x[column] + probe[column] > upper[column] ? -probe[column] : probe[column];
      shifted[column] += step;
      const std::array<double, 3> shifted_r = residuals(shifted);
      for (std::size_t row = 0; row < 3; ++row) {
        system[row][column] = (shifted_r[row] - r[row]) / step;
      }
    }
    for (std::size_t row = 0; row < 3; ++row) {
      system[row][3] = -r[row];
    }
    bool singular = false;
    for (std::size_t pivot = 0; pivot < 3; ++pivot) {
      std::size_t best = pivot;
      for (std::size_t row = pivot + 1; row < 3; ++row) {
        if (std::fabs(system[row][pivot]) > std::fabs(system[best][pivot])) {
          best = row;
        }
      }
      std::swap(system[pivot], system[best]);
      if (std::fabs(system[pivot][pivot]) < 1e-12) {
        singular = true;
        break;
      }
      for (std::size_t row = pivot + 1; row < 3; ++row) {
        const double factor = system[row][pivot] / system[pivot][pivot];
        for (std::size_t column = pivot; column < 4; ++column) {
          system[row][column] -= factor * system[pivot][column];
        }
      }
    }
    if (singular) {
      break;
    }
    std::array<double, 3> step{};
    for (int row = 2; row >= 0; --row) {
      const std::size_t i = static_cast<std::size_t>(row);
      double sum = system[i][3];
      for (std::size_t column = i + 1; column < 3; ++column) {
        sum -= system[i][column] * step[column];
      }
      step[i] = sum / system[i][i];
    }
    double factor = 1.0;
    for (std::size_t i = 0; i < 3; ++i) {
      if (std::fabs(step[i]) > max_step[i]) {
        factor = std::min(factor, max_step[i] / std::fabs(step[i]));
      }
    }
    const double norm_before = residual_norm(r);
    std::array<double, 3> candidate = x;
    std::array<double, 3> candidate_r = r;
    for (int halving = 0; halving < 4; ++halving) {
      for (std::size_t i = 0; i < 3; ++i) {
        candidate[i] = clampValue(x[i] + factor * step[i], lower[i], upper[i]);
      }
      candidate_r = residuals(candidate);
      if (residual_norm(candidate_r) < norm_before) {
        break;
      }
      factor *= 0.5;
    }
    x = candidate;
    r = candidate_r;
    averages_at_x = averages;
  }
  if (!result.found) {
    result.found = std::fabs(r[0]) < force_tolerance && std::fabs(r[1]) < force_tolerance &&
                   std::fabs(r[2]) < moment_tolerance;
  }
  result.pitch_up = x[0];
  result.frequency = x[1];
  result.elevator = x[2];
  result.averages = averages_at_x;
  result.lift_error = r[0];
  result.thrust_error = r[1];
  result.moment_error = r[2];
  result.pitch_limited = x[0] >= upper[0] - 1e-9;
  result.frequency_limited = x[1] >= upper[1] - 1e-9;
  result.elevator_limited = std::fabs(x[2]) >= upper[2] - 1e-9;
  return result;
}

namespace {

double meanAerodynamicChord(const Airframe& airframe) {
  double numerator = 0.0;
  double denominator = 0.0;
  for (const AirframeSurface& surface : airframe.surfaces) {
    if (surface.role != SurfaceRole::kWing) {
      continue;
    }
    for (const StripGeometry& strip : surface.model.geometry.strips) {
      numerator += strip.chord * strip.chord * strip.width;
      denominator += strip.chord * strip.width;
    }
  }
  return denominator > 0.0 ? numerator / denominator : 0.0;
}

AeroOutput settledGlide(const Airframe& airframe_in, double speed, double pitch_up, double sideslip, double head_stick) {
  const Airframe airframe = withoutLogs(airframe_in);
  AeroLogic aero(airframe);
  const TreeDynamics dynamics(makeTreeModel(airframe));
  TreeState state = dynamics.restState();
  state.position = Vec3{0.0, 0.0, 10.0};
  state.orientation = bodyOrientation(airframe, pitch_up, 0.0);
  state.linear_velocity = Vec3{speed * std::cos(sideslip), speed * std::sin(sideslip), 0.0};
  AeroOutput output;
  const double dt = 0.002;
  for (int k = 0; k < 400; ++k) {
    AeroInput input;
    input.time = k * dt;
    input.dt = dt;
    input.links = dynamics.linkStates(state);
    input.head_stick = head_stick;
    output = aero.update(input);
  }
  return output;
}

}  // namespace

StaticStability staticStability(const Airframe& airframe, double speed, double pitch_up) {
  const double delta = degToRad(1.0);
  PrescribedCondition condition;
  condition.frequency = 0.0;
  condition.speed = speed;
  condition.settle_cycles = 2;
  condition.average_cycles = 1;
  condition.steps_per_cycle = 200;
  condition.pitch_up = pitch_up + delta;
  const FlapAverages high = averagePrescribedFlapping(airframe, condition);
  condition.pitch_up = pitch_up - delta;
  const FlapAverages low = averagePrescribedFlapping(airframe, condition);

  StaticStability result;
  result.lift_slope = (high.lift - low.lift) / (2.0 * delta);
  result.moment_slope_nose_up = (high.pitch_moment_nose_up - low.pitch_moment_nose_up) / (2.0 * delta);
  result.centre_of_mass_x = airframe.flight_frame.inverseRotate(airframe.centreOfMass()).x;
  const double offset = std::fabs(result.lift_slope) > 1e-9 ? result.moment_slope_nose_up / result.lift_slope : 0.0;
  result.neutral_point_x = result.centre_of_mass_x + offset;
  const double chord = meanAerodynamicChord(airframe);
  result.static_margin = chord > 0.0 ? (result.centre_of_mass_x - result.neutral_point_x) / chord : 0.0;
  return result;
}

LateralStability lateralStability(const Airframe& airframe, double speed, double pitch_up) {
  const double delta = degToRad(2.0);
  const Quat flight = Quat::fromRpy(0.0, -pitch_up, 0.0);
  const AeroOutput left = settledGlide(airframe, speed, pitch_up, delta, 0.0);
  const AeroOutput right = settledGlide(airframe, speed, pitch_up, -delta, 0.0);
  LateralStability result;
  const Vec3 force_left = flight.inverseRotate(left.total_force);
  const Vec3 force_right = flight.inverseRotate(right.total_force);
  result.side_force_slope = (force_left.y - force_right.y) / (2.0 * delta);
  result.yaw_moment_slope = (left.total_moment_body.z - right.total_moment_body.z) / (2.0 * delta);
  result.roll_moment_slope = (left.total_moment_body.x - right.total_moment_body.x) / (2.0 * delta);
  if (!airframe.body.keel.stations.empty()) {
    Airframe steerable = airframe;
    steerable.body.keel.head_max_deflection = 0.2;
    const AeroOutput turned = settledGlide(steerable, speed, pitch_up, 0.0, -1.0);
    const AeroOutput centred = settledGlide(steerable, speed, pitch_up, 0.0, 0.0);
    result.yaw_moment_per_head = (turned.total_moment_body.z - centred.total_moment_body.z) / 0.2;
  }
  result.side_area = airframe.body.keel.sideArea();
  result.side_area_centre_x = airframe.body.keel.sideAreaCentreX();
  result.centre_of_mass_x = airframe.flight_frame.inverseRotate(airframe.centreOfMass()).x;
  return result;
}

LateralStability lateralStabilityFlapping(const Airframe& airframe, PrescribedCondition condition) {
  const double delta = degToRad(2.0);
  condition.sideslip = delta;
  const FlapAverages left = averagePrescribedFlapping(airframe, condition);
  condition.sideslip = -delta;
  const FlapAverages right = averagePrescribedFlapping(airframe, condition);
  LateralStability result;
  result.side_force_slope = (left.side_force_left - right.side_force_left) / (2.0 * delta);
  result.yaw_moment_slope = (left.yaw_moment_left - right.yaw_moment_left) / (2.0 * delta);
  result.roll_moment_slope = (left.roll_moment_right - right.roll_moment_right) / (2.0 * delta);
  return result;
}

}  // namespace ornithopter
