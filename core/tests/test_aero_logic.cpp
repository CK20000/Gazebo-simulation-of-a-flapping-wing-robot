#include "mini_test.hpp"

#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "ornithopter/flight_sim.hpp"

using namespace ornithopter;

namespace {

// The bird in a prescribed state: body pose/velocity and joint angles set by the test,
// link states produced by the same kinematics the Windows simulation uses.
struct Scene {
  AeroLogic aero;
  TreeDynamics dynamics;
  TreeState state;

  explicit Scene(const AeroConfig& config = AeroConfig())
      : aero(config), dynamics(makeBird2Tree(aero.model())), state(dynamics.restState()) {
    state.position = Vec3{0.0, 0.0, 10.0};
  }

  void fly(double speed, double pitch_up_deg, double heading = 0.0) {
    state.orientation = Quat::fromRpy(0.0, -degToRad(pitch_up_deg), heading);
    state.linear_velocity = Vec3{speed * std::cos(heading), speed * std::sin(heading), 0.0};
  }

  void setUp(std::size_t surface, double up_angle, double up_rate = 0.0) {
    const double sign = aero.model().hinges[surface].up_sign;
    state.q[surface] = sign * up_angle;
    state.qd[surface] = sign * up_rate;
  }

  AeroInput input(double time, double dt) const {
    AeroInput in;
    in.time = time;
    in.dt = dt;
    in.body = dynamics.baseKinematics(state);
    for (std::size_t i = 0; i < kSurfaceCount; ++i) {
      in.surfaces[i] = dynamics.linkKinematics(state, i);
    }
    return in;
  }

  // Steady state of a glide (lets the downwash lag settle).
  AeroOutput settle(int steps = 800, double dt = 0.001) {
    AeroOutput output;
    for (int k = 0; k < steps; ++k) {
      output = aero.update(input(k * dt, dt));
    }
    return output;
  }
};

int countFields(const std::string& line) {
  int fields = 1;
  for (char c : line) {
    if (c == ',') {
      ++fields;
    }
  }
  return fields;
}

}  // namespace

TEST_CASE(aero_logic, glide_forces_are_plausible) {
  Scene scene;
  scene.fly(8.0, 6.0);
  const AeroOutput output = scene.settle();
  const Bird2Model& model = scene.aero.model();
  const double q_area = 0.5 * 1.23 * 64.0 * model.wingArea();
  const double thin_wing_lift = q_area * model.surfaces[kLeftWing].airfoil.lift_slope * degToRad(6.0);
  CHECK_VALUE(output.forces.lift > 0.8 * thin_wing_lift && output.forces.lift < 1.25 * thin_wing_lift, output.forces.lift);
  CHECK_VALUE(output.forces.thrust < -0.15 && output.forces.thrust > -0.9, output.forces.thrust);  // a glide has drag
  CHECK_NEAR(output.forces.airspeed, 8.0, 1e-12);
  CHECK_NEAR(output.angle_of_attack, degToRad(6.0), 1e-9);
  CHECK_NEAR(output.attitude.pitch_up, degToRad(6.0), 1e-12);
  CHECK_NEAR(output.height, 10.0, 1e-12);
  CHECK(output.downwash_angle > 0.0);
  CHECK(output.forces.wing_lift > 0.85 * output.forces.lift);  // the wings carry the bird, not the tail
}

TEST_CASE(aero_logic, symmetric_flight_has_no_lateral_load) {
  Scene scene;
  scene.fly(8.0, 6.0);
  const AeroOutput output = scene.settle();
  const Vec3 force_body = scene.state.orientation.inverseRotate(output.total_force);
  CHECK_NEAR(force_body.y, 0.0, 2e-3);
  CHECK_NEAR(output.total_moment_body.x, 0.0, 2e-3);  // roll
  CHECK_NEAR(output.total_moment_body.z, 0.0, 2e-3);  // yaw
}

TEST_CASE(aero_logic, lift_and_thrust_use_the_in_plane_velocity) {
  // Level body, 10 deg of sideslip: lift is vertical and thrust is along the body x axis, as the
  // in-plane velocity v - (v.s)s demands.
  Scene scene;
  const double slip = degToRad(10.0);
  scene.state.linear_velocity = Vec3{8.0 * std::cos(slip), 8.0 * std::sin(slip), 0.0};
  const AeroOutput output = scene.settle();
  CHECK_NEAR(output.forces.lift, output.total_force.z, 1e-9);
  CHECK_NEAR(output.forces.thrust, output.total_force.x, 1e-9);
  // Sideslip pushes the fuselage sideways, against the lateral motion.
  CHECK(output.total_force.y < 0.0);
}

TEST_CASE(aero_logic, elevator_and_differential_tail_act_on_the_right_axes) {
  const auto moments = [](double left_up, double right_up) {
    Scene scene;
    scene.fly(8.0, 6.0);
    scene.setUp(kLeftTail, left_up);
    scene.setUp(kRightTail, right_up);
    return scene.settle().total_moment_body;
  };
  const Vec3 neutral = moments(0.0, 0.0);
  const Vec3 elevator_up = moments(0.1, 0.1);
  const Vec3 roll_right = moments(-0.1, 0.1);   // right half up, left half down
  const Vec3 roll_left = moments(0.1, -0.1);

  // Elevator: trailing edges up -> nose up, i.e. a negative moment about body +y; no roll.
  CHECK_VALUE(-(elevator_up.y - neutral.y) > 0.02, -(elevator_up.y - neutral.y));
  CHECK_NEAR(elevator_up.x - neutral.x, 0.0, 1e-3);

  // Differential: a moment about body +x (roll right positive), hardly any pitch.
  const double right = roll_right.x - neutral.x;
  const double left = roll_left.x - neutral.x;
  CHECK_VALUE(right > 0.003, right);
  CHECK_VALUE(left < -0.003, left);
  CHECK_NEAR(right, -left, 0.02 * std::fabs(right));  // symmetric roll moments
  CHECK(std::fabs(roll_right.y - neutral.y) < 0.2 * std::fabs(elevator_up.y - neutral.y));
}

TEST_CASE(aero_logic, results_do_not_depend_on_heading_or_on_who_moves) {
  Scene north;
  north.fly(8.0, 6.0, 0.0);
  const AeroOutput reference = north.settle();

  Scene turned;
  turned.fly(8.0, 6.0, 1.3);
  const AeroOutput rotated = turned.settle();
  CHECK_NEAR(rotated.forces.lift, reference.forces.lift, 1e-9);
  CHECK_NEAR(rotated.forces.thrust, reference.forces.thrust, 1e-9);
  CHECK_NEAR(rotated.total_moment_body.y, reference.total_moment_body.y, 1e-9);

  // 3 m/s over the ground into a 5 m/s head wind is the same flight as 8 m/s in still air.
  AeroConfig windy;
  windy.wind = Vec3{-5.0, 0.0, 0.0};
  Scene headwind(windy);
  headwind.fly(3.0, 6.0);
  const AeroOutput in_wind = headwind.settle();
  CHECK_NEAR(in_wind.forces.lift, reference.forces.lift, 1e-9);
  CHECK_NEAR(in_wind.forces.airspeed, 8.0, 1e-12);
}

TEST_CASE(aero_logic, still_air_and_still_wings_give_no_force) {
  Scene scene;
  const AeroOutput output = scene.settle(50);
  CHECK_NEAR(output.total_force.norm(), 0.0, 1e-12);
  CHECK(isFinite(output.total_moment_body));
  CHECK_NEAR(output.forces.lift, 0.0, 1e-12);
}

TEST_CASE(aero_logic, lift_follows_the_wings_not_a_clock) {
  // Wings at rest: the lift is steady, whatever the time.
  Scene glide;
  glide.fly(8.0, 6.0);
  glide.settle();
  double lowest = 1e9;
  double highest = -1e9;
  for (int k = 0; k < 1000; ++k) {
    const double lift = glide.aero.update(glide.input(0.8 + k * 0.001, 0.001)).forces.lift;
    lowest = std::min(lowest, lift);
    highest = std::max(highest, lift);
  }
  CHECK_VALUE(highest - lowest < 1e-3, highest - lowest);

  // Wings flapping at 3 Hz: the lift oscillates at 3 Hz (the original always used 1 Hz).
  Scene flapping;
  flapping.fly(8.0, 6.0);
  const double frequency = 3.0;
  const double omega = kTwoPi * frequency;
  const double dt = 0.0005;
  const int steps = 4000;  // 2 s = 6 wingbeats = 2 periods of 1 Hz
  double sin3 = 0.0;
  double cos3 = 0.0;
  double sin1 = 0.0;
  double cos1 = 0.0;
  for (int k = -2000; k < steps; ++k) {  // one second of run-in first
    const double time = k * dt;
    const double angle = kBird2FlapAmplitude * std::sin(omega * time);
    const double rate = kBird2FlapAmplitude * omega * std::cos(omega * time);
    flapping.setUp(kLeftWing, angle, rate);
    flapping.setUp(kRightWing, angle, rate);
    const double lift = flapping.aero.update(flapping.input(time, dt)).forces.lift;
    if (k >= 0) {
      sin3 += lift * std::sin(omega * time);
      cos3 += lift * std::cos(omega * time);
      sin1 += lift * std::sin(kTwoPi * time);
      cos1 += lift * std::cos(kTwoPi * time);
    }
  }
  const double amplitude_at_flap_frequency = 2.0 * std::hypot(sin3, cos3) / steps;
  const double amplitude_at_one_hertz = 2.0 * std::hypot(sin1, cos1) / steps;
  CHECK_VALUE(amplitude_at_flap_frequency > 0.2, amplitude_at_flap_frequency);
  CHECK_VALUE(amplitude_at_one_hertz < 0.05 * amplitude_at_flap_frequency, amplitude_at_one_hertz);
}

TEST_CASE(aero_logic, every_frequency_gives_a_defined_lift) {
  const AeroConfig config;
  PrescribedCondition condition;
  condition.speed = 8.0;
  condition.pitch_up = degToRad(6.0);
  condition.frequency = 0.0;
  const double glide = averagePrescribedFlapping(config, condition).lift;
  // Fractional frequencies, below 1 Hz and above 8 Hz: all computed the same way.
  double previous = glide;
  for (double frequency : {0.5, 1.0, 2.5, 4.0, 4.7, 8.0, 9.5, 12.0}) {
    condition.frequency = frequency;
    const FlapAverages averages = averagePrescribedFlapping(config, condition);
    CHECK(std::isfinite(averages.lift) && std::isfinite(averages.thrust));
    CHECK_VALUE(averages.lift > 0.3 * glide && averages.lift < 4.0 * glide, averages.lift);
    CHECK(averages.lift_max >= averages.lift && averages.lift_min <= averages.lift);
    previous = averages.lift;
  }
  (void)previous;
  // Slow flapping is close to the glide; no jump when the wings start to move.
  condition.frequency = 0.25;
  CHECK_NEAR(averagePrescribedFlapping(config, condition).lift, glide, 0.15 * glide);
}

TEST_CASE(aero_logic, flapping_produces_thrust_and_absorbs_power) {
  const AeroConfig config;
  PrescribedCondition condition;
  condition.speed = 8.0;
  condition.pitch_up = degToRad(6.0);
  condition.frequency = 0.0;
  const FlapAverages glide = averagePrescribedFlapping(config, condition);
  condition.frequency = 6.0;
  const FlapAverages flapping = averagePrescribedFlapping(config, condition);
  CHECK_VALUE(flapping.wing_thrust > glide.wing_thrust + 0.1, flapping.wing_thrust - glide.wing_thrust);
  CHECK_VALUE(flapping.aero_power > 0.5, flapping.aero_power);  // the wings do work on the air
  CHECK_NEAR(glide.aero_power, 0.0, 1e-12);
  CHECK(flapping.hinge_moment_peak > 0.05);
  // Without passive twist the same motion gives less thrust: the feathering is what makes it efficient.
  AeroConfig rigid = config;
  rigid.aero.wing_twist.rate_gain = 0.0;
  CHECK(averagePrescribedFlapping(rigid, condition).wing_thrust < flapping.wing_thrust);
}

TEST_CASE(aero_logic, wing_downwash_unloads_the_tail) {
  const auto tail_lift = [](double downwash_factor) {
    AeroConfig config;
    config.aero.downwash.factor = downwash_factor;
    Scene scene(config);
    scene.fly(8.0, 6.0);
    const AeroOutput output = scene.settle();
    return output.surfaces[kLeftTail].force.z + output.surfaces[kRightTail].force.z;
  };
  const double without = tail_lift(0.0);
  const double with = tail_lift(0.073);
  CHECK(without > 0.0);
  CHECK_VALUE(with < 0.9 * without, with / without);
}

TEST_CASE(aero_logic, wingbeats_are_detected_from_the_flap_angle) {
  AeroConfig config;
  Scene scene(config);
  scene.fly(8.0, 6.0);
  const double frequency = 5.0;
  const double omega = kTwoPi * frequency;
  const double dt = 0.0005;
  std::vector<WingbeatRecord> records;
  for (int k = 0; k < 4000; ++k) {  // 2 s
    const double time = k * dt;
    const double angle = kBird2FlapAmplitude * std::sin(omega * time);
    const double rate = kBird2FlapAmplitude * omega * std::cos(omega * time);
    scene.setUp(kLeftWing, angle, rate);
    scene.setUp(kRightWing, angle, rate);
    const AeroOutput output = scene.aero.update(scene.input(time, dt));
    CHECK_NEAR(output.up_angle[kLeftWing], angle, 1e-9);
    CHECK_NEAR(output.up_rate[kRightWing], rate, 1e-9);
    if (output.wingbeat_completed) {
      records.push_back(output.wingbeat);
    }
  }
  REQUIRE(records.size() >= 8);
  for (std::size_t i = 1; i < records.size(); ++i) {  // the first one may be a partial cycle
    CHECK_NEAR(records[i].frequency, frequency, 0.01 * frequency);
    CHECK_NEAR(records[i].period, 1.0 / frequency, 0.01 / frequency);
    CHECK(!records[i].has_drive);
  }

  // Wings at rest: plain time averages, reported with frequency 0.
  Scene idle(config);
  idle.fly(8.0, 6.0);
  int idle_records = 0;
  for (int k = 0; k < 2600; ++k) {
    const AeroOutput output = idle.aero.update(idle.input(k * 0.001, 0.001));
    if (output.wingbeat_completed) {
      ++idle_records;
      CHECK_NEAR(output.wingbeat.frequency, 0.0, 0.0);
      CHECK_NEAR(output.wingbeat.period, config.idle_cycle_time, 0.002);
    }
  }
  CHECK(idle_records == 2);
}

TEST_CASE(aero_logic, launch_assist_and_start_pose) {
  AeroConfig config;
  config.start_heading = 0.5 * kPi;
  config.start_position = Vec3{1.0, 2.0, 3.0};
  Scene scene(config);

  const Pose pose = scene.aero.startPose();
  CHECK_NEAR(pose.position.z, 3.0, 0.0);
  const Attitude attitude = attitudeFromOrientation(pose.orientation);
  CHECK_NEAR(attitude.pitch_up, config.start_pitch_up, 1e-12);
  CHECK_NEAR(attitude.heading, 0.5 * kPi, 1e-12);

  AeroInput first = scene.input(0.0, 0.001);
  first.start_requested = true;
  const AeroOutput output = scene.aero.update(first);
  CHECK(output.launch_active);
  // From rest: full acceleration along the start heading (+y here), and the weight is carried.
  CHECK_NEAR(output.launch_acceleration.y, config.launch_max_acceleration, 1e-9);
  CHECK_NEAR(output.launch_acceleration.x, 0.0, 1e-9);
  CHECK_NEAR(output.launch_acceleration.z, kGravity, 1e-9);

  // At the launch speed nothing more is added horizontally; after the launch time it ends.
  scene.state.linear_velocity = Vec3{0.0, config.launch_speed, 0.0};
  int active_steps = 1;
  for (int k = 1; k < 2000; ++k) {
    const AeroOutput later = scene.aero.update(scene.input(k * 0.001, 0.001));
    if (later.launch_active) {
      ++active_steps;
      CHECK_NEAR(later.launch_acceleration.y, 0.0, 1e-9);
    } else {
      CHECK_NEAR(later.launch_acceleration.norm(), 0.0, 0.0);
    }
  }
  CHECK_NEAR(active_steps * 0.001, config.launch_duration, 0.002);
}

TEST_CASE(aero_logic, wingbeat_csv_joins_forces_with_motor_torque) {
  const std::string path = "test_wingbeat_log.csv";
  {
    AeroConfig config;
    config.wingbeat_csv = path;
    Scene scene(config);
    scene.fly(8.0, 6.0);
    AeroOutput output;
    for (int k = 0; k < 900; ++k) {  // 0.9 s: shorter than the idle averaging period
      output = scene.aero.update(scene.input(k * 0.001, 0.001));
    }
    WingbeatDriveSummary summary;
    summary.index = 7;
    summary.time_end = 0.9;
    summary.period = 0.2;
    summary.frequency = 5.0;
    summary.motor_torque_mean = 0.011;
    summary.motor_torque_rms = 0.013;
    summary.motor_torque_peak = 0.02;
    const WingbeatRecord record = scene.aero.recordDriveWingbeat(summary);
    CHECK(record.has_drive);
    CHECK_NEAR(record.frequency, 5.0, 0.0);
    CHECK_NEAR(record.motor_torque_mean, 0.011, 0.0);
    // Glide: the window average equals the (steady) instantaneous lift.
    CHECK_NEAR(record.lift, output.forces.lift, 1e-3);
    CHECK_NEAR(record.airspeed, 8.0, 1e-9);
  }
  std::ifstream file(path);
  REQUIRE(file.is_open());
  std::string header;
  std::string row;
  std::getline(file, header);
  std::getline(file, row);
  CHECK(header == WingbeatCsvWriter::header());
  CHECK(countFields(header) == 16);
  CHECK(countFields(row) == 16);
  CHECK(row.find(",7,5,") != std::string::npos);  // wingbeat index 7 at 5 Hz
  std::string extra;
  CHECK(!std::getline(file, extra));  // the idle averages were not written twice
}

TEST_CASE(aero_logic, wingbeat_csv_without_a_drive_leaves_motor_columns_empty) {
  const std::string path = "test_wingbeat_log_no_drive.csv";
  {
    AeroConfig config;
    config.wingbeat_csv = path;
    Scene scene(config);
    scene.fly(8.0, 6.0);
    for (int k = 0; k < 4200; ++k) {  // > 2 s without any drive report: self-detected averages are logged
      scene.aero.update(scene.input(k * 0.001, 0.001));
    }
  }
  std::ifstream file(path);
  REQUIRE(file.is_open());
  std::string line;
  int rows = 0;
  std::getline(file, line);  // header
  while (std::getline(file, line)) {
    ++rows;
    CHECK(countFields(line) == 16);
    CHECK(line.find(",,,,,,") != std::string::npos);
  }
  CHECK(rows >= 2);
}

TEST_CASE(aero_logic, reset_forgets_filters_and_launch) {
  Scene scene;
  scene.fly(8.0, 6.0);
  AeroInput first = scene.input(0.0, 0.001);
  first.start_requested = true;
  CHECK(scene.aero.update(first).launch_active);
  CHECK(scene.aero.update(scene.input(0.001, 0.001)).launch_active);

  // A world reset: the time starts again and the bird is at rest.  Without reset() the jump in
  // velocity would look like a huge acceleration to the added-mass model.
  scene.aero.reset();
  scene.state.linear_velocity = Vec3{};
  const AeroOutput after = scene.aero.update(scene.input(0.0, 0.001));
  CHECK(!after.launch_active);
  CHECK_NEAR(after.acceleration.norm(), 0.0, 1e-12);
  CHECK_NEAR(after.total_force.norm(), 0.0, 1e-9);
}

TEST_CASE(aero_logic, fuselage_plate_and_dihedral_shape_the_lateral_behaviour) {
  const LateralStability lateral = lateralStability(AeroConfig(), 8.0, degToRad(6.0));
  CHECK_VALUE(lateral.side_area > 0.01 && lateral.side_area < 0.04, lateral.side_area);
  CHECK(lateral.head_area > 0.0 && lateral.head_area < 0.3 * lateral.side_area);
  CHECK_VALUE(lateral.side_force_slope < -0.05, lateral.side_force_slope);  // the plate resists the slip
  CHECK_VALUE(lateral.roll_moment_slope > 0.0, lateral.roll_moment_slope);  // dihedral: rolls away from the slip
  // A head turned to the left pulls the nose to the left: it sits ahead of the centre of mass.
  CHECK_VALUE(lateral.yaw_moment_per_head > 0.0, lateral.yaw_moment_per_head);

  // Where the side area sits decides the weathercock stability.  Compared with a bird without
  // any side area, a plate behind the centre of mass turns the nose into the slip and a plate
  // ahead of it turns the nose away.
  const auto yaw_slope_with_plate = [](double x, double height) {
    AeroConfig config;
    config.aero.keel.stations = {KeelStation{x, height, 0.01}};
    config.aero.keel.slice_length = 0.4;
    return lateralStability(config, 8.0, degToRad(6.0)).yaw_moment_slope;
  };
  const double no_plate = yaw_slope_with_plate(0.0, 0.0);
  CHECK_VALUE(yaw_slope_with_plate(-0.15, 0.05) > no_plate + 0.02, yaw_slope_with_plate(-0.15, 0.05) - no_plate);
  CHECK_VALUE(yaw_slope_with_plate(0.20, 0.05) < no_plate - 0.02, yaw_slope_with_plate(0.20, 0.05) - no_plate);
}

TEST_CASE(aero_logic, fixed_head_ignores_commands_and_steerable_head_follows_them) {
  // As built: the head is part of the fuselage plate.
  Scene fixed;
  fixed.fly(8.0, 6.0);
  AeroOutput reference;
  AeroOutput commanded;
  for (int k = 0; k < 300; ++k) {
    reference = fixed.aero.update(fixed.input(k * 0.001, 0.001));
  }
  Scene same;
  same.fly(8.0, 6.0);
  for (int k = 0; k < 300; ++k) {
    AeroInput in = same.input(k * 0.001, 0.001);
    in.head_stick = 1.0;
    in.roll_stick = 1.0;
    commanded = same.aero.update(in);
  }
  CHECK_NEAR(commanded.head_deflection, 0.0, 0.0);
  CHECK_NEAR((commanded.total_force - reference.total_force).norm(), 0.0, 1e-12);

  // With a hinge and a servo: stick to the right turns the head to the right (negative about z),
  // the roll stick is mixed in, and the nose is pulled to the right.
  AeroConfig config;
  config.aero.keel.head_max_deflection = 0.3;
  Scene steerable(config);
  steerable.fly(8.0, 6.0);
  AeroOutput turned;
  for (int k = 0; k < 600; ++k) {
    AeroInput in = steerable.input(k * 0.001, 0.001);
    in.roll_stick = 1.0;
    turned = steerable.aero.update(in);
  }
  CHECK_NEAR(turned.head_deflection, -0.3, 1e-3);
  CHECK(turned.total_moment_body.z < reference.total_moment_body.z - 1e-4);  // yaw to the right
  const Vec3 force_body = steerable.state.orientation.inverseRotate(turned.total_force);
  CHECK(force_body.y < -1e-3);  // and a side force to the right
}

TEST_CASE(aero_logic, membrane_wing_reports_camber_and_twist) {
  AeroConfig config;
  config.aero.wing_membrane.enabled = true;
  Scene scene(config);
  scene.fly(8.0, 6.0);
  const AeroOutput output = scene.settle(1500);
  CHECK_VALUE(output.wing_camber[0] > 0.003 && output.wing_camber[0] < 0.1, output.wing_camber[0]);
  CHECK_NEAR(output.wing_camber[0], output.wing_camber[1], 2e-3);
  CHECK_VALUE(output.wing_twist[0] < 0.0 && output.wing_twist[0] > -0.6, output.wing_twist[0]);
  CHECK_NEAR(output.wing_twist[0], output.wing_twist[1], 5e-3);
  CHECK(output.forces.lift > 0.5);

  // The rigid-plate wing reports none.
  Scene plate;
  plate.fly(8.0, 6.0);
  const AeroOutput rigid = plate.settle(200);
  CHECK_NEAR(rigid.wing_camber[0], 0.0, 0.0);
  CHECK_NEAR(rigid.wing_twist[0], 0.0, 0.0);
}
