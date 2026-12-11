#include "ornithopter/plugin_logic.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>

namespace ornithopter {

// ====================================================================================== aerodynamics

void describeAeroParams(AeroConfig& config, ParamBinder& binder) {
  Bird2AeroOptions& aero = config.aero;
  binder.add("air_density", config.air_density, "kg/m^3", "air density");
  binder.add("wind", config.wind, "m/s", "steady wind in world axes (x y z)");
  binder.add("acceleration_filter_time", config.acceleration_filter_time, "s",
             "low-pass on link accelerations used by the added-mass force");

  binder.add("wing_strips", aero.wing_strips, "-", "blade elements per wing");
  binder.add("tail_strips", aero.tail_strips, "-", "blade elements per tail half");

  binder.add("wing_lift_slope", aero.wing_airfoil.lift_slope, "1/rad", "attached-flow lift slope of the wing");
  binder.add("wing_alpha_zero_lift", aero.wing_airfoil.alpha_zero_lift, "rad", "zero-lift angle of the wing section");
  binder.add("wing_alpha_stall", aero.wing_airfoil.alpha_stall, "rad", "stall angle of the wing section");
  binder.add("wing_stall_blend", aero.wing_airfoil.stall_blend, "rad", "width of the stall transition");
  binder.add("wing_cd0", aero.wing_airfoil.cd0, "-", "zero-lift drag coefficient of the wing");
  binder.add("wing_induced_drag_factor", aero.wing_airfoil.induced_drag_factor, "-", "k in CD = cd0 + k CL^2");
  binder.add("wing_cn_separated", aero.wing_airfoil.cn_separated, "-", "normal-force coefficient at 90 deg");
  binder.add("wing_suction_efficiency", aero.wing_airfoil.suction_efficiency, "-",
             "leading-edge suction kept in attached flow: 1 lift normal to the wind, 0 force normal to the chord");

  binder.add("tail_lift_slope", aero.tail_airfoil.lift_slope, "1/rad", "attached-flow lift slope of the tail");
  binder.add("tail_alpha_stall", aero.tail_airfoil.alpha_stall, "rad", "stall angle of the tail");
  binder.add("tail_stall_blend", aero.tail_airfoil.stall_blend, "rad", "width of the stall transition");
  binder.add("tail_cd0", aero.tail_airfoil.cd0, "-", "zero-lift drag coefficient of the tail");
  binder.add("tail_induced_drag_factor", aero.tail_airfoil.induced_drag_factor, "-", "k in CD = cd0 + k CL^2");
  binder.add("tail_cn_separated", aero.tail_airfoil.cn_separated, "-", "normal-force coefficient at 90 deg");
  binder.add("tail_suction_efficiency", aero.tail_airfoil.suction_efficiency, "-",
             "leading-edge suction of the tail plate");

  binder.add("wing_incidence", aero.wing_twist.incidence, "rad", "built-in incidence of the wings on the body");
  binder.add("wing_washout", aero.wing_twist.washout, "rad", "built-in twist at the wing tip");
  binder.add("wing_twist_rate_gain", aero.wing_twist.rate_gain, "s", "passive tip twist per unit flap rate");
  binder.add("wing_twist_span_exponent", aero.wing_twist.span_exponent, "-", "span-wise growth of the passive twist");
  binder.add("wing_max_dynamic_twist", aero.wing_twist.max_dynamic_twist, "rad", "bound of the passive twist");
  binder.add("wing_added_mass_factor", aero.wing_added_mass_factor, "-", "scale of the wing added mass");
  binder.add("tail_added_mass_factor", aero.tail_added_mass_factor, "-", "scale of the tail added mass");

  MembraneParams& membrane = aero.wing_membrane;
  binder.add("membrane_enabled", membrane.enabled, "-",
             "true: compliant wing skin (camber and twist follow the load) instead of a rigid plate with a twist law");
  binder.add("membrane_stiffness", membrane.stiffness, "N/m", "tension stiffness E*h of the wing skin");
  binder.add("membrane_pretension", membrane.pretension, "N/m", "chordwise tension of the unloaded skin");
  binder.add("membrane_slack", membrane.slack, "-", "excess length of the unloaded skin");
  binder.add("membrane_free_chord_fraction", membrane.free_chord_fraction, "-",
             "part of the chord the skin spans unsupported between spar and battens");
  binder.add("membrane_camber_time_constant", membrane.camber_time_constant, "s", "lag of the camber behind the load");
  binder.add("membrane_max_camber", membrane.max_camber, "-", "bound of the camber as a fraction of the chord");
  binder.add("membrane_stall_gain", membrane.stall_gain, "rad", "stall angle gained per unit camber ratio");
  binder.add("membrane_twist_compliance", membrane.twist_compliance, "rad/(N m)",
             "tip twist per unit moment about the spar; > 0 replaces the twist law while the membrane is enabled");
  binder.add("membrane_twist_time_constant", membrane.twist_time_constant, "s", "lag of the aeroelastic twist");
  binder.add("membrane_areal_mass", membrane.areal_mass, "kg/m^2", "skin and battens per unit wing area");

  UnsteadyParams& unsteady = aero.wing_unsteady;
  binder.add("unsteady_lift_enabled", unsteady.enabled, "-",
             "true: the wing lift lags behind the angle of attack (Wagner / Theodorsen, finite-wing form)");
  binder.add("unsteady_lag_amplitude", unsteady.amplitude_1, "-", "A1 of the lift deficiency, 0.5 AR / (2.32 + AR)");
  binder.add("unsteady_lag_rate", unsteady.rate_1, "-", "b1, decay per semi-chord travelled, 0.181 + 0.772 / AR");
  binder.add("unsteady_lag_amplitude_2", unsteady.amplitude_2, "-", "A2 of an optional second lag term");
  binder.add("unsteady_lag_rate_2", unsteady.rate_2, "-", "b2 of the second lag term");

  KeelModel& keel = aero.keel;
  binder.add("keel_potential_factor", keel.potential_factor, "-", "side force of the fuselage plate, part ~ u*v");
  binder.add("keel_vortex_factor", keel.vortex_factor, "-", "side force of the fuselage plate, part ~ v*|v|");
  binder.add("head_hinge_x", keel.head_hinge_x, "m", "body x of the head hinge (the plate ahead of it is the head)");
  binder.add("head_max_deflection", keel.head_max_deflection, "rad",
             "largest head yaw; 0 = the head is fixed, as in the 3-D model");
  binder.add("head_time_constant", keel.head_time_constant, "s", "lag of the head servo");
  binder.add("head_roll_mix", config.head_roll_mix, "-", "part of the roll stick that also turns the head");

  FinModel& fin = aero.fin;
  binder.add("fin_area", fin.area, "m^2", "vertical fin on the rear fuselage; 0 = none, as in the 3-D model");
  binder.add("fin_height", fin.height, "m", "span of the fin (with the area: its aspect ratio and side-force slope)");
  binder.add("fin_position", fin.position, "m", "centre of the fin in the body frame (x y z)");
  binder.add("fin_cross_flow_drag", fin.cross_flow_drag, "-", "drag coefficient of the fin for flow normal to it");

  binder.add("body_drag_area", aero.body_drag.drag_area, "m^2", "Cd*A of the fuselage along body x y z");
  binder.add("body_drag_point", aero.body_drag.reference_point, "m", "where the fuselage drag acts (body frame)");
  binder.add("downwash_factor", aero.downwash.factor, "rad", "wing downwash angle at the tail per unit wing CL");
  binder.add("downwash_time_constant", aero.downwash.time_constant, "s", "lag of the downwash");

  binder.add("start_position", config.start_position, "m", "position set by the start command (x y z)");
  binder.add("start_pitch_up", config.start_pitch_up, "rad", "nose-up attitude set by the start command");
  binder.add("start_heading", config.start_heading, "rad", "heading set by the start command");
  binder.add("launch_speed", config.launch_speed, "m/s", "speed reached by the launch assist");
  binder.add("launch_duration", config.launch_duration, "s", "duration of the launch assist");
  binder.add("launch_gain", config.launch_gain, "1/s", "velocity-error gain of the launch assist");
  binder.add("launch_max_acceleration", config.launch_max_acceleration, "m/s^2", "limit of the launch assist");

  binder.add("flap_zero_hysteresis", config.flap_zero_hysteresis, "rad", "wingbeat detection threshold");
  binder.add("idle_cycle_time", config.idle_cycle_time, "s", "averaging period while the wings do not flap");
  binder.add("wingbeat_csv", config.wingbeat_csv, "path", "per-wingbeat CSV: lift, thrust, motor torque");
}

AeroLogic::AeroLogic(const AeroConfig& config)
    : config_(config), model_(makeBird2Model(config.aero)), wing_lift_coefficient_(config.aero.downwash.time_constant) {
  centre_of_mass_body_ = model_.centreOfMass();
  head_servo_.setTimeConstant(model_.keel.head_time_constant);
  if (!config_.wingbeat_csv.empty()) {
    csv_.open(config_.wingbeat_csv);
  }
}

bool AeroLogic::openWingbeatCsv(const std::string& path) { return csv_.open(path); }

Pose AeroLogic::startPose() const {
  // Nose-up attitude is a negative rotation about +y (y points left).
  return Pose{config_.start_position, Quat::fromRpy(0.0, -config_.start_pitch_up, config_.start_heading)};
}

void AeroLogic::reset() {
  body_filter_ = MotionFilter{};
  for (MotionFilter& filter : surface_filters_) {
    filter = MotionFilter{};
  }
  for (SurfaceState& state : surface_states_) {
    state.reset();
  }
  head_servo_.reset();
  wing_lift_coefficient_.reset();
  flap_activity_.reset();
  launch_time_left_ = 0.0;
  flap_armed_ = false;
  cycle_average_.reset();
  window_.clear();
  last_drive_summary_time_ = -1e9;
}

void AeroLogic::differentiate(const LinkState& link, double dt, MotionFilter& filter) const {
  if (!filter.initialised) {
    filter.previous_linear = link.linear_velocity;
    filter.previous_angular = link.angular_velocity;
    filter.linear_acceleration = Vec3{};
    filter.angular_acceleration = Vec3{};
    filter.initialised = true;
    return;
  }
  const double blend = dt / (std::max(config_.acceleration_filter_time, 0.0) + dt);
  const Vec3 raw_linear = (link.linear_velocity - filter.previous_linear) / dt;
  const Vec3 raw_angular = (link.angular_velocity - filter.previous_angular) / dt;
  filter.linear_acceleration += (raw_linear - filter.linear_acceleration) * blend;
  filter.angular_acceleration += (raw_angular - filter.angular_acceleration) * blend;
  filter.previous_linear = link.linear_velocity;
  filter.previous_angular = link.angular_velocity;
}

AeroOutput AeroLogic::update(const AeroInput& input) {
  AeroOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;
  const double density = config_.air_density;

  if (input.start_requested) {
    launch_time_left_ = config_.launch_duration;
    body_filter_ = MotionFilter{};
    for (MotionFilter& filter : surface_filters_) {
      filter = MotionFilter{};
    }
    for (SurfaceState& state : surface_states_) {
      state.reset();
    }
    wing_lift_coefficient_.reset();
    cycle_average_.reset();
    window_.clear();
    flap_armed_ = false;
  }

  differentiate(input.body, dt, body_filter_);
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    differentiate(input.surfaces[i], dt, surface_filters_[i]);
    const HingeDefinition& hinge = model_.hinges[i];
    const Vec3 up_axis = hinge.upAxis();
    output.up_angle[i] =
        hingeAngle(input.body.orientation, input.surfaces[i].orientation, hinge.rest_pose.orientation, up_axis);
    output.up_rate[i] = hingeRate(input.body.angular_velocity, input.surfaces[i], up_axis);
  }

  // ---- flight frame: flight direction and lift direction in the plane of symmetry -----------------------
  const Quat& body_orientation = input.body.orientation;
  const Vec3 forward = body_orientation.rotate(Vec3{1.0, 0.0, 0.0});
  const Vec3 left = body_orientation.rotate(Vec3{0.0, 1.0, 0.0});
  const Vec3 up = body_orientation.rotate(Vec3{0.0, 0.0, 1.0});
  const Vec3 air_relative = input.body.linear_velocity - config_.wind;  // body relative to the air
  const double airspeed = air_relative.norm();
  const Vec3 in_plane = removeSpanwiseComponent(air_relative, left);
  Vec3 flight_direction = forward;
  Vec3 lift_direction = up;
  if (in_plane.norm() > 0.2) {
    flight_direction = normalized(in_plane, forward);
    lift_direction = normalized(cross(-left, flight_direction), up);  // "right" x flight direction
  }

  // ---- wings -------------------------------------------------------------------------------------------------
  const auto surface_motion = [&](std::size_t i, double flap_rate) {
    SurfaceMotion motion;
    motion.position = input.surfaces[i].position;
    motion.orientation = input.surfaces[i].orientation;
    motion.linear_velocity = input.surfaces[i].linear_velocity;
    motion.angular_velocity = input.surfaces[i].angular_velocity;
    motion.linear_acceleration = surface_filters_[i].linear_acceleration;
    motion.angular_acceleration = surface_filters_[i].angular_acceleration;
    motion.flap_rate = flap_rate;
    return motion;
  };

  Vec3 wing_force{};
  for (std::size_t i : {static_cast<std::size_t>(kLeftWing), static_cast<std::size_t>(kRightWing)}) {
    const SurfaceLoads loads = computeSurfaceLoads(model_.surfaces[i], surface_motion(i, output.up_rate[i]),
                                                   config_.wind, density, false, dt, &surface_states_[i]);
    output.surfaces[i] = loads.wrenchAboutOrigin();
    wing_force += loads.force;
    // What the compliant skin is doing (zero for the rigid-plate wing).
    const SurfaceState& skin = surface_states_[i];
    output.wing_twist[i] = skin.twist;
    double camber_sum = 0.0;
    for (double camber : skin.camber) {
      camber_sum += camber;
    }
    output.wing_camber[i] = skin.camber.empty() ? 0.0 : camber_sum / static_cast<double>(skin.camber.size());
  }

  // ---- downwash of the wings at the tail -----------------------------------------------------------------------
  const double dynamic_pressure = 0.5 * density * airspeed * airspeed;
  double wing_lift_coefficient = 0.0;
  if (airspeed > 1.0) {
    wing_lift_coefficient = clampValue(dot(wing_force, lift_direction) / (dynamic_pressure * model_.wingArea()), -2.0, 2.0);
  }
  const double filtered_coefficient = wing_lift_coefficient_.update(wing_lift_coefficient, dt);
  output.downwash_angle = model_.downwash.factor * filtered_coefficient;
  const Vec3 induced_velocity = lift_direction * (-output.downwash_angle * airspeed);

  // ---- tail halves ---------------------------------------------------------------------------------------------
  for (std::size_t i : {static_cast<std::size_t>(kLeftTail), static_cast<std::size_t>(kRightTail)}) {
    const SurfaceLoads loads =
        computeSurfaceLoads(model_.surfaces[i], surface_motion(i, 0.0), config_.wind + induced_velocity, density);
    output.surfaces[i] = loads.wrenchAboutOrigin();
  }

  // ---- fuselage drag ---------------------------------------------------------------------------------------------
  const Vec3 drag_point = body_orientation.rotate(model_.body_drag.reference_point);
  const Vec3 point_velocity = input.body.linear_velocity + cross(input.body.angular_velocity, drag_point) - config_.wind;
  const Vec3 point_velocity_body = body_orientation.inverseRotate(point_velocity);
  const double point_speed = point_velocity.norm();
  const Vec3& drag_area = model_.body_drag.drag_area;
  const Vec3 drag_body{-0.5 * density * point_speed * drag_area.x * point_velocity_body.x,
                       -0.5 * density * point_speed * drag_area.y * point_velocity_body.y,
                       -0.5 * density * point_speed * drag_area.z * point_velocity_body.z};
  const Vec3 drag_world = body_orientation.rotate(drag_body);
  output.body = Wrench{drag_world, cross(drag_point, drag_world)};

  // ---- fuselage plate (keel) and head: side force slice by slice ----------------------------------------------
  const KeelModel& keel = model_.keel;
  double head_deflection = 0.0;
  if (keel.head_max_deflection != 0.0) {
    const double command = clampValue(
        normaliseStickCommand(input.head_stick) + config_.head_roll_mix * normaliseStickCommand(input.roll_stick), -1.0,
        1.0);
    // Stick +1 = to the right; a head turned to the right is a negative rotation about body z.
    head_deflection = head_servo_.update(-command * std::fabs(keel.head_max_deflection), dt);
  }
  output.head_deflection = head_deflection;
  const double cos_head = std::cos(head_deflection);
  const double sin_head = std::sin(head_deflection);
  for (const KeelStation& station : keel.stations) {
    Vec3 point{station.x, keel.plane_y, station.z};
    Vec3 tangent{1.0, 0.0, 0.0};
    Vec3 normal{0.0, 1.0, 0.0};
    if (station.x > keel.head_hinge_x && head_deflection != 0.0) {
      const double ahead = station.x - keel.head_hinge_x;
      point = Vec3{keel.head_hinge_x + ahead * cos_head, keel.plane_y + ahead * sin_head, station.z};
      tangent = Vec3{cos_head, sin_head, 0.0};
      normal = Vec3{-sin_head, cos_head, 0.0};
    }
    const Vec3 arm = body_orientation.rotate(point);
    const Vec3 normal_world = body_orientation.rotate(normal);
    const Vec3 slice_velocity = input.body.linear_velocity + cross(input.body.angular_velocity, arm) - config_.wind;
    const double axial = dot(slice_velocity, body_orientation.rotate(tangent));
    const double cross_flow = dot(slice_velocity, normal_world);
    const double side = -0.5 * density * station.height * keel.slice_length *
                        (keel.potential_factor * std::fabs(axial) * cross_flow +
                         keel.vortex_factor * cross_flow * std::fabs(cross_flow));
    const Vec3 slice_force = normal_world * side;
    output.body.force += slice_force;
    output.body.torque += cross(arm, slice_force);
  }

  // ---- optional vertical fin: a low-aspect-ratio plate in the plane of symmetry ------------------------------------
  const FinModel& fin = model_.fin;
  if (fin.area > 0.0) {
    const Vec3 arm = body_orientation.rotate(fin.position);
    const Vec3 fin_velocity = input.body.linear_velocity + cross(input.body.angular_velocity, arm) - config_.wind;
    const double axial = dot(fin_velocity, forward);
    const double cross_flow = dot(fin_velocity, left);
    const double side = -0.5 * density * fin.area *
                        (fin.liftSlope() * std::fabs(axial) * cross_flow +
                         fin.cross_flow_drag * cross_flow * std::fabs(cross_flow));
    const Vec3 fin_force = left * side;
    output.body.force += fin_force;
    output.body.torque += cross(arm, fin_force);
  }

  // ---- totals ------------------------------------------------------------------------------------------------------
  const Vec3 centre_of_mass = body_orientation.rotate(centre_of_mass_body_);  // from the body link origin
  Vec3 total_force = output.body.force;
  Vec3 total_moment = output.body.torque - cross(centre_of_mass, output.body.force);
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    const Vec3 origin = input.surfaces[i].position - input.body.position;
    total_force += output.surfaces[i].force;
    total_moment += output.surfaces[i].torque + cross(origin - centre_of_mass, output.surfaces[i].force);
  }
  output.total_force = total_force;
  output.total_moment_body = body_orientation.inverseRotate(total_moment);
  output.velocity = input.body.linear_velocity;
  output.acceleration = body_filter_.linear_acceleration;
  output.height = input.body.position.z;
  output.attitude = attitudeFromOrientation(body_orientation);
  const Vec3 air_relative_body = body_orientation.inverseRotate(air_relative);
  output.angle_of_attack = airspeed > 0.2 ? std::atan2(-air_relative_body.z, air_relative_body.x) : 0.0;
  output.sideslip = airspeed > 0.2 ? std::atan2(air_relative_body.y, air_relative_body.x) : 0.0;

  ForceSample sample;
  sample.time = input.time + dt;
  sample.dt = dt;
  sample.lift = dot(total_force, lift_direction);
  sample.thrust = dot(total_force, flight_direction);
  sample.wing_lift = dot(wing_force, lift_direction);
  sample.wing_thrust = dot(wing_force, flight_direction);
  sample.airspeed = airspeed;
  sample.pitch_up = output.attitude.pitch_up;
  sample.height = output.height;
  output.forces = sample;

  // ---- wingbeat averages: one wingbeat = flap angle rising through zero twice -----------------------------------
  cycle_average_.add(sample);
  window_.add(sample);
  const double flap = 0.5 * (output.up_angle[kLeftWing] + output.up_angle[kRightWing]);
  const double flap_rate = 0.5 * (std::fabs(output.up_rate[kLeftWing]) + std::fabs(output.up_rate[kRightWing]));
  const double activity = flap_activity_.update(flap_rate, dt);
  bool finished = false;
  bool flapping = false;
  if (flap < -config_.flap_zero_hysteresis) {
    flap_armed_ = true;
  } else if (flap_armed_ && flap >= 0.0) {
    flap_armed_ = false;
    finished = true;
    flapping = true;
  }
  if (!finished && activity < 0.05 && cycle_average_.duration() >= config_.idle_cycle_time) {
    finished = true;  // wings at rest: report a plain time average
    flap_armed_ = false;
  }
  if (finished) {
    const ForceSample mean = cycle_average_.mean();
    WingbeatRecord record;
    record.index = ++wingbeat_index_;
    record.time_end = sample.time;
    record.period = cycle_average_.duration();
    record.frequency = flapping && record.period > 0.0 ? 1.0 / record.period : 0.0;
    record.lift = mean.lift;
    record.thrust = mean.thrust;
    record.wing_lift = mean.wing_lift;
    record.wing_thrust = mean.wing_thrust;
    record.airspeed = mean.airspeed;
    record.pitch_up = mean.pitch_up;
    record.height = mean.height;
    cycle_average_.reset();
    // When the flapping drive reports its wingbeats, recordDriveWingbeat() writes the rows instead.
    if (csv_.isOpen() && sample.time - last_drive_summary_time_ > 2.0) {
      csv_.write(record);
    }
    output.wingbeat_completed = true;
    output.wingbeat = record;
  }

  // ---- launch assist: a uniform acceleration field, so no link is pushed relative to another -------------------
  if (launch_time_left_ > 0.0) {
    const Vec3 target{config_.launch_speed * std::cos(config_.start_heading),
                      config_.launch_speed * std::sin(config_.start_heading), 0.0};
    Vec3 acceleration = (target - input.body.linear_velocity) * config_.launch_gain;
    const double magnitude = acceleration.norm();
    if (magnitude > config_.launch_max_acceleration && magnitude > 0.0) {
      acceleration *= config_.launch_max_acceleration / magnitude;
    }
    acceleration.z += kGravity;  // the launcher carries the weight
    output.launch_active = true;
    output.launch_acceleration = acceleration;
    launch_time_left_ -= dt;
  }
  return output;
}

WingbeatRecord AeroLogic::recordDriveWingbeat(const WingbeatDriveSummary& summary) {
  WingbeatRecord record;
  record.index = summary.index;
  record.time_end = summary.time_end;
  record.period = summary.period;
  record.frequency = summary.frequency;
  ForceSample mean;
  if (window_.average(summary.time_end - summary.period, summary.time_end, mean)) {
    record.lift = mean.lift;
    record.thrust = mean.thrust;
    record.wing_lift = mean.wing_lift;
    record.wing_thrust = mean.wing_thrust;
    record.airspeed = mean.airspeed;
    record.pitch_up = mean.pitch_up;
    record.height = mean.height;
  }
  applyDriveSummary(summary, record);
  last_drive_summary_time_ = summary.time_end;
  if (csv_.isOpen()) {
    csv_.write(record);
  }
  return record;
}

// ================================================================================== flapping drive

namespace {
/// Pitch stick deflections up to this count as "centred" for the climb command of the height controller.
const double kClimbStickDeadband = 0.05;
/// A descent by stick fades out above its floor: commanded rate = height above the floor / this time [s].
const double kDescentFlareTime = 1.5;
}  // namespace

void describeFlappingParams(FlappingConfig& config, ParamBinder& binder) {
  MotorParams& motor = config.drive.motor;
  LinkageParams& linkage = config.drive.linkage;
  SpeedControlParams& speed = config.drive.speed;
  binder.add("motor_supply_voltage", motor.supply_voltage, "V", "battery voltage");
  binder.add("motor_torque_constant", motor.torque_constant, "N m/A", "torque constant = back-EMF constant");
  binder.add("motor_winding_resistance", motor.winding_resistance, "ohm", "winding resistance");
  binder.add("motor_no_load_current", motor.no_load_current, "A", "no-load current (motor friction)");
  binder.add("motor_rotor_inertia", motor.rotor_inertia, "kg m^2", "rotor inertia");
  binder.add("gear_ratio", motor.gear_ratio, "-", "motor revolutions per crank revolution");
  binder.add("gear_efficiency", motor.gear_efficiency, "-", "gearbox efficiency");
  binder.add("motor_current_limit", motor.current_limit, "A", "current limit of the speed controller");
  binder.add("motor_allow_regeneration", motor.allow_regeneration, "-", "true: the controller may brake");

  binder.add("flap_amplitude", config.flap_amplitude, "rad", "half stroke of the wings");
  binder.add("rocker_length", config.rocker_length, "m", "lever on the wing spar");
  binder.add("hinge_distance", config.hinge_distance, "m",
             "crank shaft to wing hinge; crank radius and pushrod length follow from it and the amplitude");
  binder.add("coupling_stiffness", linkage.coupling_stiffness, "N m/rad", "pushrod stiffness at the wing hinge");
  binder.add("coupling_damping", linkage.coupling_damping, "N m s/rad", "pushrod damping at the wing hinge");
  binder.add("differential_stiffness", linkage.differential_stiffness, "N m/rad",
             "stiffness against a difference between the two wing angles");
  binder.add("differential_damping", linkage.differential_damping, "N m s/rad",
             "damping of a difference between the two wing angles");
  binder.add("coupling_torque_limit", linkage.coupling_torque_limit, "N m", "largest pushrod torque on one wing");
  binder.add("crank_inertia", linkage.crank_inertia, "kg m^2", "inertia of crank and output gear");
  binder.add("crank_viscous_friction", linkage.crank_viscous_friction, "N m s/rad", "crank bearing friction");

  binder.add("speed_kp", speed.kp, "V s/rad", "crank-speed controller, proportional");
  binder.add("speed_ki", speed.ki, "V/rad", "crank-speed controller, integral");
  binder.add("frequency_slew", speed.frequency_slew, "Hz/s", "rate limit of the frequency command");
  binder.add("max_frequency", speed.max_frequency, "Hz", "largest flapping frequency");
  binder.add("min_frequency", speed.min_frequency, "Hz", "commands below this switch the motor off");

  HeightControlParams& height = config.height;
  binder.add("height_kp", height.kp, "Hz/m", "height controller, proportional");
  binder.add("height_ki", height.ki, "Hz/(m s)", "height controller, integral");
  binder.add("height_kd", height.kd, "Hz s/m", "height controller, climb-rate damping");
  binder.add("height_correction_min", height.correction_min, "Hz", "lowest frequency correction");
  binder.add("height_correction_max", height.correction_max, "Hz", "highest frequency correction");
  binder.add("height_integral_limit", height.integral_limit, "Hz", "bound of the integral part");
  binder.add("height_trim_frequency", height.trim_frequency, "Hz", "frequency for level flight");
  binder.add("height_filter_time", height.rate_filter_time, "s", "low-pass on height and climb rate");
  binder.add("height_climb_rate_up", height.climb_rate_up, "m/s",
             "climb at full back pitch stick while the height is held; 0 = the stick does not move the height");
  binder.add("height_climb_rate_down", height.climb_rate_down, "m/s",
             "descent at full forward pitch stick while the height is held");
  binder.add("height_climb_feedforward", height.climb_feedforward, "Hz s/m",
             "flapping frequency added per m/s of commanded climb");
  binder.add("height_climb_slew", height.climb_slew, "m/s^2",
             "how fast the commanded climb rate follows the pitch stick; 0 = at once");
  binder.add("height_capture_lead", height.capture_lead_time, "s",
             "stick let go: the height held is the height now plus the climb rate times this");
  binder.add("height_descent_floor", height.descent_floor, "m",
             "a descent by pitch stick levels out at this height; 0 = no floor");

  binder.add("ground_cutoff", config.ground_cutoff, "-", "stop the motor close to the ground");
  binder.add("ground_cutoff_height", config.ground_cutoff_height, "m", "height of the ground cut-off");
  binder.add("hold_height_after_start", config.hold_height_after_start, "-",
             "after the start command hold the start height until a frequency is commanded");
  binder.add("torque_trace_csv", config.torque_trace_csv, "path", "CSV of the motor torque inside each wingbeat");
  binder.add("torque_trace_decimation", config.torque_trace_decimation, "-", "write every n-th step to the trace");
  binder.add("drive_wingbeat_csv", config.drive_wingbeat_csv, "path", "CSV with one row of motor data per wingbeat");
}

FlapDriveParams FlappingLogic::resolveDrive(const FlappingConfig& config) {
  FlapDriveParams params = config.drive;
  // Designed from the two lengths the airframe fixes, so any stroke the user asks for is buildable
  // (a smaller stroke needs a smaller crank radius, it never makes the mechanism impossible).
  params.linkage.geometry =
      CrankRocker::designForHinge(config.flap_amplitude, config.rocker_length, config.hinge_distance);
  return params;
}

FlappingLogic::FlappingLogic(const FlappingConfig& config)
    : config_(config),
      drive_(resolveDrive(config)),
      height_filter_(config.height.rate_filter_time),
      climb_filter_(config.height.rate_filter_time),
      climb_command_(config.height.climb_slew, 0.0) {
  PidGains gains;
  gains.kp = config.height.kp;
  gains.ki = config.height.ki;
  gains.kd = config.height.kd;
  gains.output_min = config.height.correction_min;
  // The drive cannot flap faster than max_frequency: the controller has to know that ceiling, or its
  // integral part keeps growing during a long climb at the limit and the bird overshoots.
  gains.output_max = std::min(config.height.correction_max,
                              std::max(0.0, config.drive.speed.max_frequency - config.height.trim_frequency));
  gains.integral_limit = config.height.integral_limit;
  height_pid_.setGains(gains);

  if (!config_.torque_trace_csv.empty()) {
    trace_csv_.open(config_.torque_trace_csv, config_.torque_trace_decimation);
  }
  if (!config_.drive_wingbeat_csv.empty()) {
    drive_csv_.open(config_.drive_wingbeat_csv, std::ios::out | std::ios::trunc);
    if (drive_csv_.is_open()) {
      drive_csv_.imbue(std::locale::classic());
      drive_csv_ << "time_s,wingbeat,frequency_hz,motor_torque_mean_Nm,motor_torque_rms_Nm,motor_torque_peak_Nm,"
                    "crank_torque_mean_Nm,crank_torque_peak_Nm,mechanical_power_W,electrical_power_W,voltage_V,"
                    "current_A\n";
    }
  }
}

void FlappingLogic::reset() {
  drive_.reset();
  height_pid_.reset();
  height_filter_.reset();
  climb_filter_.reset();
  climb_command_.reset(0.0);
  stick_active_ = false;
}

FlappingOutput FlappingLogic::update(const FlappingInput& input) {
  FlappingOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;
  const double max_frequency = config_.drive.speed.max_frequency;

  const double height = height_filter_.update(input.height, dt);
  const double climb_rate = climb_filter_.update(input.vertical_speed, dt);

  double frequency = std::isfinite(input.frequency_command) ? input.frequency_command : 0.0;
  double held_height = input.height_setpoint;
  double climb_command = 0.0;
  if (input.height_hold) {
    // Pitch stick: a climb rate instead of a height.  The commanded rate follows the stick at
    // climb_slew, so the drive is not kicked when the stick is pulled and the bird is caught softly
    // when it is let go.  While a rate is commanded the height to hold is the height the bird has, so
    // nothing winds up; the damping term then works on the difference to the commanded rate, and the
    // frequency that belongs to that rate is added directly.
    const double stick = normaliseStickCommand(input.climb_stick);
    const double full_rate = stick > 0.0 ? config_.height.climb_rate_up : config_.height.climb_rate_down;
    double wanted_rate = std::fabs(stick) > kClimbStickDeadband ? stick * std::max(full_rate, 0.0) : 0.0;
    if (wanted_rate < 0.0 && config_.height.descent_floor > 0.0) {
      // The bird has no undercarriage: a descent by stick levels out above the ground instead of ending on it.
      const double room = std::max(height - config_.height.descent_floor, 0.0);
      wanted_rate = std::max(wanted_rate, -room / kDescentFlareTime);
    }
    climb_command = climb_command_.update(wanted_rate, dt);
    const bool stick_active = std::fabs(climb_command) > 1e-9;
    if (stick_active) {
      held_height = height;
    } else if (stick_active_) {
      // The command is back at zero in this step: hold where the bird comes to rest, a little
      // further along its path.
      held_height = height + climb_rate * config_.height.capture_lead_time;
    }
    stick_active_ = stick_active;

    const double correction = height_pid_.update(held_height - height, climb_rate - climb_command, dt) +
                              config_.height.climb_feedforward * climb_command;
    frequency = config_.height.trim_frequency + correction;
  } else {
    height_pid_.reset();
    climb_command_.reset(0.0);
    stick_active_ = false;
  }
  frequency = clampValue(frequency, 0.0, max_frequency);

  const bool enabled = !(config_.ground_cutoff && input.height < config_.ground_cutoff_height);
  const DriveSample& sample = drive_.update(input.time, dt, frequency, enabled, input.left, input.right);

  output.left_up_torque = sample.left_up_torque;
  output.right_up_torque = sample.right_up_torque;
  output.frequency_setpoint = frequency;
  output.height_setpoint = held_height;
  output.climb_rate_command = climb_command;
  output.motor_enabled = enabled;
  output.sample = sample;
  trace_csv_.write(sample, input.left, input.right);

  if (drive_.wingbeatCompleted()) {
    output.wingbeat_completed = true;
    output.wingbeat = drive_.lastWingbeat();
    if (drive_csv_.is_open()) {
      const WingbeatDriveSummary& beat = output.wingbeat;
      drive_csv_ << std::setprecision(8) << beat.time_end << ',' << beat.index << ',' << beat.frequency << ','
                 << beat.motor_torque_mean << ',' << beat.motor_torque_rms << ',' << beat.motor_torque_peak << ','
                 << beat.crank_torque_mean << ',' << beat.crank_torque_peak << ',' << beat.mechanical_power_mean
                 << ',' << beat.electrical_power_mean << ',' << beat.voltage_mean << ',' << beat.current_mean << "\n";
      drive_csv_.flush();
    }
  }
  return output;
}

void FlappingCommandState::onFrequency(double frequency_hz) {
  frequency_command_ = std::isfinite(frequency_hz) ? frequency_hz : 0.0;
  height_hold_ = false;
  capture_pending_ = false;
}

void FlappingCommandState::onHeightSetpoint(double height_m) {
  if (!std::isfinite(height_m)) {
    return;
  }
  height_setpoint_ = height_m;
  height_hold_ = true;
  capture_pending_ = false;
}

void FlappingCommandState::onHeightMoved(double height_m) {
  if (height_hold_ && std::isfinite(height_m)) {
    height_setpoint_ = height_m;
  }
}

void FlappingCommandState::onStart(double time) {
  if (!hold_height_after_start_) {
    return;
  }
  capture_pending_ = true;
  capture_time_ = time + capture_delay_;
}

void FlappingCommandState::apply(double time, double height, FlappingInput& input) {
  if (capture_pending_ && time >= capture_time_) {
    capture_pending_ = false;
    height_setpoint_ = height;
    height_hold_ = true;
  }
  input.frequency_command = frequency_command_;
  input.height_hold = height_hold_;
  input.height_setpoint = height_setpoint_;
}

// ============================================================================ pitch / roll with the tail

TailAxisConfig makePitchConfig() {
  TailAxisConfig config;
  config.kp = 0.8;
  config.ki = 0.8;
  config.kd = 0.06;
  config.max_deflection = 0.35;
  config.integral_limit = 0.3;
  // Level flight at the cruise speed (ornithopter_cli trim): attitude, elevator and the speed itself.
  config.trim_setpoint = 0.098;    // 5.6 deg nose up
  config.trim_deflection = 0.080;  // 4.6 deg of up elevator
  config.speed_reference = 10.5;
  config.speed_gain = 0.05;        // 2.9 deg of attitude per m/s
  config.speed_range = 0.25;       // enough nose-down authority to keep flying speed when the motor stops
  // +/- 2.3 deg at full stick.  With the speed hold the bird settles about 0.5 m/s slower (stick back) or
  // faster (stick forward); a larger range would let a held stick slow it down into the stall.
  config.stick_range = 0.04;
  config.stick_sign = 1.0;
  config.filter_time = 0.08;
  return config;
}

TailAxisConfig makeRollConfig() {
  TailAxisConfig config;
  config.kp = 0.5;
  config.ki = 0.1;
  config.kd = 0.1;
  config.max_deflection = 0.17;
  config.integral_limit = 0.1;
  config.trim_setpoint = 0.0;
  config.stick_range = 0.35;  // +/- 20 deg of bank at full stick
  config.stick_sign = 1.0;
  config.filter_time = 0.08;
  return config;
}

void describeTailAxisParams(TailAxisConfig& config, ParamBinder& binder) {
  binder.add("kp", config.kp, "rad/rad", "tail deflection per unit attitude error");
  binder.add("ki", config.ki, "1/s", "integral gain");
  binder.add("kd", config.kd, "s", "tail deflection per unit attitude rate");
  binder.add("max_deflection", config.max_deflection, "rad", "authority of this axis on the tail");
  binder.add("integral_limit", config.integral_limit, "rad", "bound of the integral part");
  binder.add("trim_setpoint", config.trim_setpoint, "rad", "attitude held with the stick centred");
  binder.add("trim_deflection", config.trim_deflection, "rad",
             "tail deflection the controller works around (elevator of level flight)");
  binder.add("stick_range", config.stick_range, "rad", "attitude change at full stick");
  binder.add("stick_sign", config.stick_sign, "-", "+1 or -1: direction of the legacy stick command");
  binder.add("filter_time", config.filter_time, "s", "low-pass on measured attitude and rate");
  binder.add("speed_reference", config.speed_reference, "m/s",
             "pitch axis: speed held by raising or lowering the nose; 0 = attitude hold only");
  binder.add("speed_gain", config.speed_gain, "rad s/m", "pitch axis: attitude change per m/s of speed error");
  binder.add("speed_range", config.speed_range, "rad", "pitch axis: bound of the speed-hold attitude change");
  binder.add("speed_filter_time", config.speed_filter_time, "s", "pitch axis: lag of the speed-hold attitude change");
  binder.add("wind", config.wind, "m/s",
             "pitch axis: steady wind in world axes (same value as in the lift_drag plugin); the held speed is the airspeed");
  binder.add("servo_stiffness", config.servo.stiffness, "N m/rad", "tail servo stiffness");
  binder.add("servo_damping", config.servo.damping, "N m s/rad", "tail servo damping");
  binder.add("servo_slew_rate", config.servo.slew_rate, "rad/s", "tail servo speed");
  binder.add("servo_torque_limit", config.servo.torque_limit, "N m", "tail servo torque limit");
}

TailAxisLogic::TailAxisLogic(TailAxis axis, const TailAxisConfig& config)
    : axis_(axis),
      config_(config),
      attitude_filter_(config.filter_time),
      rate_filter_(config.filter_time),
      speed_correction_(config.speed_filter_time),
      servo_command_(config.servo.slew_rate, config.trim_deflection) {
  PidGains gains;
  gains.kp = config.kp;
  gains.ki = config.ki;
  gains.kd = config.kd;
  gains.output_min = -std::fabs(config.max_deflection);
  gains.output_max = std::fabs(config.max_deflection);
  gains.integral_limit = std::fabs(config.integral_limit);
  pid_.setGains(gains);
}

void TailAxisLogic::reset() {
  pid_.reset();
  attitude_filter_.reset();
  rate_filter_.reset();
  speed_correction_.reset();
  servo_command_.reset(config_.trim_deflection);
}

TailAxisOutput TailAxisLogic::update(const TailAxisInput& input) {
  TailAxisOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;

  const Attitude attitude = attitudeFromOrientation(input.body_orientation);
  const Vec3 rates_body = input.body_orientation.inverseRotate(input.body_angular_velocity);

  double measured_raw = 0.0;
  double rate_raw = 0.0;
  double deflection = 0.0;
  double deflection_rate = 0.0;
  if (axis_ == TailAxis::kPitch) {
    // Pitch axis = body y (left).  Nose up is a negative rotation about it.
    measured_raw = attitude.pitch_up;
    rate_raw = -rates_body.y;
    deflection = 0.5 * (input.left_up_angle + input.right_up_angle);
    deflection_rate = 0.5 * (input.left_up_rate + input.right_up_rate);
  } else {
    // Roll axis = body x (forward).  Right wing down is a positive rotation about it.
    measured_raw = attitude.roll_right;
    rate_raw = rates_body.x;
    deflection = 0.5 * (input.right_up_angle - input.left_up_angle);
    deflection_rate = 0.5 * (input.right_up_rate - input.left_up_rate);
  }
  const double measured = attitude_filter_.update(measured_raw, dt);
  const double measured_rate = rate_filter_.update(rate_raw, dt);

  const double stick = normaliseStickCommand(input.stick);
  double setpoint =
      input.use_setpoint ? input.setpoint : config_.trim_setpoint + config_.stick_sign * stick * config_.stick_range;

  // Speed hold of the pitch axis: slower than the reference lowers the nose.  Nothing is added while the
  // bird does not fly yet (below half the reference speed) or while an explicit attitude is commanded.
  // It stays active while the stick is deflected: the stick then trades speed against attitude along the
  // level-flight trim (nose up = slower), and a stick held back cannot fly the bird into the stall.
  double speed_target = 0.0;
  if (axis_ == TailAxis::kPitch && config_.speed_reference > 0.0 && !input.use_setpoint && !input.direct) {
    const double forward_speed =
        dot(input.body_linear_velocity - config_.wind, input.body_orientation.rotate(Vec3{1.0, 0.0, 0.0}));
    if (forward_speed > 0.5 * config_.speed_reference) {
      const double range = std::fabs(config_.speed_range);
      speed_target = clampValue(config_.speed_gain * (forward_speed - config_.speed_reference), -range, range);
    }
  }
  setpoint += speed_correction_.update(speed_target, dt);

  // Elevator: trailing edges up pitches the nose up.  Roll: right trailing edge up / left down rolls right.
  double command = 0.0;
  if (input.direct) {
    pid_.reset();
    command = clampValue(input.direct_deflection, -std::fabs(config_.max_deflection), std::fabs(config_.max_deflection));
  } else {
    const double limit = std::fabs(config_.max_deflection);
    command = clampValue(config_.trim_deflection + pid_.update(wrapPi(setpoint - measured), measured_rate, dt),
                         -limit, limit);
  }
  const double servo_target = servo_command_.update(command, dt);
  const double torque =
      clampValue(config_.servo.stiffness * (servo_target - deflection) - config_.servo.damping * deflection_rate,
                 -config_.servo.torque_limit, config_.servo.torque_limit);

  if (axis_ == TailAxis::kPitch) {
    output.left_up_torque = torque;
    output.right_up_torque = torque;
  } else {
    output.left_up_torque = -torque;
    output.right_up_torque = torque;
  }
  output.setpoint = setpoint;
  output.measured = measured;
  output.measured_rate = measured_rate;
  output.deflection_command = command;
  output.deflection = deflection;
  return output;
}

}  // namespace ornithopter
