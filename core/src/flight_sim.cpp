#include "ornithopter/flight_sim.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace ornithopter {

FlightSim::FlightSim(const FlightSimConfig& config)
    : config_(config),
      aero_(config.aero),
      flapping_(config.flapping),
      pitch_(TailAxis::kPitch, config.pitch),
      roll_(TailAxis::kRoll, config.roll),
      dynamics_(makeBird2Tree(aero_.model())),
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
  flapping_.reset();
  pitch_.reset();
  roll_.reset();
  start_pending_ = true;
}

const FlightSample& FlightSim::step(const PilotCommand& command) {
  const double dt = config_.dt;
  const Bird2Model& model = aero_.model();

  // ---- what a plugin reads from the simulator ----------------------------------------------------------------
  FlightSample sample;
  sample.time = time_;
  sample.body = dynamics_.baseKinematics(state_);
  std::array<LinkState, kSurfaceCount> surfaces{};
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    surfaces[i] = dynamics_.linkKinematics(state_, i);
    sample.up_angle[i] = model.hinges[i].up_sign * state_.q[i];
    sample.up_rate[i] = model.hinges[i].up_sign * state_.qd[i];
  }

  // ---- flapping_controller --------------------------------------------------------------------------------------
  FlappingInput flapping_input;
  flapping_input.time = time_;
  flapping_input.dt = dt;
  flapping_input.height = sample.body.position.z;
  flapping_input.vertical_speed = sample.body.linear_velocity.z;
  flapping_input.left = WingState{sample.up_angle[kLeftWing], sample.up_rate[kLeftWing]};
  flapping_input.right = WingState{sample.up_angle[kRightWing], sample.up_rate[kRightWing]};
  flapping_input.frequency_command = command.frequency;
  flapping_input.height_hold = command.height_hold;
  flapping_input.height_setpoint = command.height_setpoint;
  flapping_input.climb_stick = command.climb_stick;
  sample.flapping = flapping_.update(flapping_input);

  // ---- pitching_controller and rolling_controller ------------------------------------------------------------------
  TailAxisInput tail_input;
  tail_input.time = time_;
  tail_input.dt = dt;
  tail_input.body_orientation = sample.body.orientation;
  tail_input.body_angular_velocity = sample.body.angular_velocity;
  tail_input.body_linear_velocity = sample.body.linear_velocity;
  tail_input.left_up_angle = sample.up_angle[kLeftTail];
  tail_input.left_up_rate = sample.up_rate[kLeftTail];
  tail_input.right_up_angle = sample.up_angle[kRightTail];
  tail_input.right_up_rate = sample.up_rate[kRightTail];
  tail_input.direct = command.tail_direct;

  TailAxisInput pitch_input = tail_input;
  pitch_input.stick = command.pitch_stick;
  pitch_input.use_setpoint = command.use_pitch_setpoint;
  pitch_input.setpoint = command.pitch_setpoint;
  pitch_input.direct_deflection = command.elevator;
  sample.pitch = pitch_.update(pitch_input);

  TailAxisInput roll_input = tail_input;
  roll_input.stick = command.roll_stick;
  roll_input.use_setpoint = command.use_roll_setpoint;
  roll_input.setpoint = command.roll_setpoint;
  roll_input.direct_deflection = command.differential;
  sample.roll = roll_.update(roll_input);

  // ---- lift_drag_plugin ------------------------------------------------------------------------------------------------
  AeroInput aero_input;
  aero_input.time = time_;
  aero_input.dt = dt;
  aero_input.body = sample.body;
  aero_input.surfaces = surfaces;
  aero_input.start_requested = start_pending_;
  aero_input.head_stick = command.head_stick;
  aero_input.roll_stick = command.roll_stick;
  start_pending_ = false;
  sample.aero = aero_.update(aero_input);

  // ---- what the plugins apply to the simulator ----------------------------------------------------------------------------
  TreeLoads loads(kSurfaceCount);
  loads.base = sample.aero.body;
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    loads.links[i] = sample.aero.surfaces[i];
  }
  if (sample.aero.launch_active) {
    // mass * acceleration at every centre of mass, expressed as force at the link origin + torque.
    const Vec3 base_force = sample.aero.launch_acceleration * model.body.mass;
    loads.base.force += base_force;
    loads.base.torque += cross(sample.body.orientation.rotate(model.body.com), base_force);
    for (std::size_t i = 0; i < kSurfaceCount; ++i) {
      const Vec3 force = sample.aero.launch_acceleration * model.surface_bodies[i].mass;
      loads.links[i].force += force;
      loads.links[i].torque += cross(surfaces[i].orientation.rotate(model.surface_bodies[i].com), force);
    }
  }
  loads.joint_torque[kLeftWing] = model.hinges[kLeftWing].up_sign * sample.flapping.left_up_torque;
  loads.joint_torque[kRightWing] = model.hinges[kRightWing].up_sign * sample.flapping.right_up_torque;
  loads.joint_torque[kLeftTail] =
      model.hinges[kLeftTail].up_sign * (sample.pitch.left_up_torque + sample.roll.left_up_torque);
  loads.joint_torque[kRightTail] =
      model.hinges[kRightTail].up_sign * (sample.pitch.right_up_torque + sample.roll.right_up_torque);

  if (sample.flapping.wingbeat_completed) {
    wingbeats_.push_back(aero_.recordDriveWingbeat(sample.flapping.wingbeat));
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

FlapAverages averagePrescribedFlapping(const AeroConfig& config, const PrescribedCondition& condition) {
  AeroConfig aero_config = config;
  aero_config.wingbeat_csv.clear();  // analysis runs never write files
  AeroLogic aero(aero_config);
  const Bird2Model& model = aero.model();
  const TreeDynamics dynamics(makeBird2Tree(model));

  TreeState state = dynamics.restState();
  state.position = Vec3{0.0, 0.0, 10.0};
  state.orientation = Quat::fromRpy(0.0, -condition.pitch_up, 0.0);
  const double horizontal_speed = condition.speed * std::cos(condition.flight_path_angle);
  state.linear_velocity = Vec3{horizontal_speed * std::cos(condition.sideslip),
                               horizontal_speed * std::sin(condition.sideslip),
                               condition.speed * std::sin(condition.flight_path_angle)};
  state.q[kLeftTail] = model.hinges[kLeftTail].up_sign * condition.elevator;
  state.q[kRightTail] = model.hinges[kRightTail].up_sign * condition.elevator;

  const bool flapping = condition.frequency > 0.0;
  const double period = flapping ? 1.0 / condition.frequency : 0.5;
  const int steps_per_cycle = std::max(condition.steps_per_cycle, 20);
  const double dt = period / steps_per_cycle;
  const double omega = flapping ? kTwoPi * condition.frequency : 0.0;
  const long settle_steps = static_cast<long>(std::max(condition.settle_cycles, 0)) * steps_per_cycle;
  const long average_steps = static_cast<long>(std::max(condition.average_cycles, 1)) * steps_per_cycle;

  FlapAverages result;
  result.lift_min = 1e300;
  result.lift_max = -1e300;
  for (long k = 0; k < settle_steps + average_steps; ++k) {
    const double time = static_cast<double>(k) * dt;
    const double flap = flapping ? condition.amplitude * std::sin(omega * time) : 0.0;
    const double flap_rate = flapping ? condition.amplitude * omega * std::cos(omega * time) : 0.0;
    for (std::size_t wing : {static_cast<std::size_t>(kLeftWing), static_cast<std::size_t>(kRightWing)}) {
      state.q[wing] = model.hinges[wing].up_sign * flap;
      state.qd[wing] = model.hinges[wing].up_sign * flap_rate;
    }

    AeroInput input;
    input.time = time;
    input.dt = dt;
    input.body = dynamics.baseKinematics(state);
    for (std::size_t i = 0; i < kSurfaceCount; ++i) {
      input.surfaces[i] = dynamics.linkKinematics(state, i);
    }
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
    result.side_force_left += input.body.orientation.inverseRotate(output.total_force).y;
    result.lift_min = std::min(result.lift_min, output.forces.lift);
    result.lift_max = std::max(result.lift_max, output.forces.lift);
    for (std::size_t wing : {static_cast<std::size_t>(kLeftWing), static_cast<std::size_t>(kRightWing)}) {
      // The hinge axis passes through the wing link origin, so the hinge moment is the axis
      // component of the torque about that origin.
      const Vec3 up_axis = input.surfaces[wing].orientation.rotate(model.hinges[wing].upAxis());
      const double hinge_moment = dot(output.surfaces[wing].torque, up_axis);
      result.aero_power += -hinge_moment * flap_rate;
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

double selfPropelledSpeed(const AeroConfig& config, PrescribedCondition condition, double speed_min,
                          double speed_max) {
  const auto net_thrust = [&](double speed) {
    condition.speed = speed;
    return averagePrescribedFlapping(config, condition).thrust;
  };

  // Coarse scan for the highest speed at which thrust turns into net drag, then bisection.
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

LevelTrim levelFlightTrim(const AeroConfig& config, double speed, const LevelTrimOptions& options) {
  const double weight = makeBird2Model(config.aero).totalMass() * kGravity;

  PrescribedCondition condition;
  condition.speed = speed;
  condition.amplitude = options.amplitude;
  condition.steps_per_cycle = options.steps_per_cycle;
  condition.settle_cycles = options.settle_cycles;
  condition.average_cycles = options.average_cycles;

  LevelTrim result;
  result.speed = speed;

  // Unknowns: pitch, frequency, elevator.  Residuals: lift - weight, net thrust, pitching moment.
  std::array<double, 3> x = {clampValue(options.pitch_guess, options.pitch_min, options.pitch_max),
                             clampValue(options.frequency_guess, options.frequency_min, options.frequency_max),
                             clampValue(options.elevator_guess, -options.elevator_limit, options.elevator_limit)};
  const std::array<double, 3> lower = {options.pitch_min, options.frequency_min, -options.elevator_limit};
  const std::array<double, 3> upper = {options.pitch_max, options.frequency_max, options.elevator_limit};
  const std::array<double, 3> probe = {degToRad(0.5), 0.1, degToRad(1.0)};      // finite-difference steps
  const std::array<double, 3> max_step = {degToRad(3.0), 1.0, degToRad(6.0)};   // per iteration
  const double force_tolerance = 0.003 * weight;
  const double moment_tolerance = 0.003 * weight * 0.05;

  FlapAverages averages;
  const auto residuals = [&](const std::array<double, 3>& point) {
    condition.pitch_up = point[0];
    condition.frequency = point[1];
    condition.elevator = point[2];
    averages = averagePrescribedFlapping(config, condition);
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
    // Jacobian by one-sided differences (stepping inwards at an upper bound).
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
    // Gauss elimination with partial pivoting.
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
    // One common factor keeps the direction of the Newton step when a limit is reached.
    double factor = 1.0;
    for (std::size_t i = 0; i < 3; ++i) {
      if (std::fabs(step[i]) > max_step[i]) {
        factor = std::min(factor, max_step[i] / std::fabs(step[i]));
      }
    }
    // Backtracking: a step is taken only as far as it brings the three residuals down together
    // (near the stall the forces are not linear in the unknowns and a full step can overshoot).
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

StaticStability staticStability(const AeroConfig& config, double speed, double pitch_up) {
  const double delta = degToRad(1.0);
  PrescribedCondition condition;
  condition.frequency = 0.0;
  condition.speed = speed;
  condition.settle_cycles = 2;
  condition.average_cycles = 1;
  condition.steps_per_cycle = 200;

  condition.pitch_up = pitch_up + delta;
  const FlapAverages high = averagePrescribedFlapping(config, condition);
  condition.pitch_up = pitch_up - delta;
  const FlapAverages low = averagePrescribedFlapping(config, condition);

  const Bird2Model model = makeBird2Model(config.aero);
  StaticStability result;
  result.lift_slope = (high.lift - low.lift) / (2.0 * delta);
  result.moment_slope_nose_up = (high.pitch_moment_nose_up - low.pitch_moment_nose_up) / (2.0 * delta);
  result.centre_of_mass_x = model.centreOfMass().x;
  // A lift increment acting (x_np - x_cm) ahead of the centre of mass gives a nose-up moment.
  const double offset = std::fabs(result.lift_slope) > 1e-9 ? result.moment_slope_nose_up / result.lift_slope : 0.0;
  result.neutral_point_x = result.centre_of_mass_x + offset;
  const double chord = model.meanAerodynamicChord();
  result.static_margin = chord > 0.0 ? (result.centre_of_mass_x - result.neutral_point_x) / chord : 0.0;
  return result;
}

namespace {

// Aerodynamic loads in a steady glide with sideslip (wings and tail at rest), after the lags settled.
AeroOutput settledGlide(const AeroConfig& config, double speed, double pitch_up, double sideslip, double head_stick) {
  AeroConfig quiet = config;
  quiet.wingbeat_csv.clear();
  AeroLogic aero(quiet);
  const TreeDynamics dynamics(makeBird2Tree(aero.model()));
  TreeState state = dynamics.restState();
  state.position = Vec3{0.0, 0.0, 10.0};
  state.orientation = Quat::fromRpy(0.0, -pitch_up, 0.0);
  state.linear_velocity = Vec3{speed * std::cos(sideslip), speed * std::sin(sideslip), 0.0};

  AeroOutput output;
  const double dt = 0.002;
  for (int k = 0; k < 400; ++k) {
    AeroInput input;
    input.time = k * dt;
    input.dt = dt;
    input.body = dynamics.baseKinematics(state);
    for (std::size_t i = 0; i < kSurfaceCount; ++i) {
      input.surfaces[i] = dynamics.linkKinematics(state, i);
    }
    input.head_stick = head_stick;
    output = aero.update(input);
  }
  return output;
}

}  // namespace

LateralStability lateralStability(const AeroConfig& config, double speed, double pitch_up) {
  const double delta = degToRad(2.0);
  const Quat orientation = Quat::fromRpy(0.0, -pitch_up, 0.0);
  const AeroOutput left = settledGlide(config, speed, pitch_up, delta, 0.0);
  const AeroOutput right = settledGlide(config, speed, pitch_up, -delta, 0.0);

  LateralStability result;
  const Vec3 force_left = orientation.inverseRotate(left.total_force);
  const Vec3 force_right = orientation.inverseRotate(right.total_force);
  result.side_force_slope = (force_left.y - force_right.y) / (2.0 * delta);
  result.yaw_moment_slope = (left.total_moment_body.z - right.total_moment_body.z) / (2.0 * delta);
  result.roll_moment_slope = (left.total_moment_body.x - right.total_moment_body.x) / (2.0 * delta);

  // Head: the same glide without sideslip, head turned 0.2 rad to the left (stick -1) and centred.
  AeroConfig steerable = config;
  steerable.aero.keel.head_max_deflection = 0.2;
  const AeroOutput turned = settledGlide(steerable, speed, pitch_up, 0.0, -1.0);
  const AeroOutput centred = settledGlide(steerable, speed, pitch_up, 0.0, 0.0);
  result.yaw_moment_per_head = (turned.total_moment_body.z - centred.total_moment_body.z) / 0.2;

  const Bird2Model model = makeBird2Model(config.aero);
  result.side_area = model.keel.sideArea();
  result.head_area = model.keel.headArea();
  result.side_area_centre_x = model.keel.sideAreaCentreX();
  result.centre_of_mass_x = model.centreOfMass().x;
  return result;
}

LateralStability lateralStabilityFlapping(const AeroConfig& config, PrescribedCondition condition) {
  const double delta = degToRad(2.0);
  condition.sideslip = delta;
  const FlapAverages left = averagePrescribedFlapping(config, condition);
  condition.sideslip = -delta;
  const FlapAverages right = averagePrescribedFlapping(config, condition);

  LateralStability result;
  result.side_force_slope = (left.side_force_left - right.side_force_left) / (2.0 * delta);
  result.yaw_moment_slope = (left.yaw_moment_left - right.yaw_moment_left) / (2.0 * delta);
  result.roll_moment_slope = (left.roll_moment_right - right.roll_moment_right) / (2.0 * delta);
  return result;
}

}  // namespace ornithopter
