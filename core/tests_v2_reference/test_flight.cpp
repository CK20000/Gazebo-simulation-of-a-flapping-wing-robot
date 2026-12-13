#include "mini_test.hpp"

#include <cmath>
#include <fstream>
#include <string>

#include "ornithopter/flight_sim.hpp"

using namespace ornithopter;

namespace {

struct Means {
  double height{0.0};
  double pitch_up{0.0};
  double roll_right{0.0};
  double airspeed{0.0};
  double frequency{0.0};
  double electrical_power{0.0};
  double lowest_height{1e9};
  double heading_change{0.0};  ///< accumulated (unwrapped) change of heading over the interval [rad]
  bool finite{true};
};

Means averageOver(FlightSim& sim, const PilotCommand& command, double duration) {
  Means means;
  const long steps = static_cast<long>(std::llround(duration / sim.config().dt));
  double previous_heading = attitudeFromOrientation(sim.state().orientation).heading;
  for (long k = 0; k < steps; ++k) {
    const FlightSample& sample = sim.step(command);
    means.height += sample.body.position.z;
    means.pitch_up += sample.aero.attitude.pitch_up;
    means.roll_right += sample.aero.attitude.roll_right;
    means.airspeed += sample.aero.forces.airspeed;
    means.frequency += sample.flapping.sample.crank_speed / kTwoPi;
    means.electrical_power += sample.flapping.sample.electrical_power;
    means.lowest_height = std::min(means.lowest_height, sample.body.position.z);
    means.heading_change += wrapPi(sample.aero.attitude.heading - previous_heading);
    previous_heading = sample.aero.attitude.heading;
    means.finite = means.finite && isFinite(sample.body.position) && isFinite(sample.body.linear_velocity);
  }
  const double count = static_cast<double>(steps);
  means.height /= count;
  means.pitch_up /= count;
  means.roll_right /= count;
  means.airspeed /= count;
  means.frequency /= count;
  means.electrical_power /= count;
  return means;
}

FlightSimConfig highStartConfig() {
  FlightSimConfig config;
  config.aero.start_position = Vec3{0.0, 0.0, 30.0};  // room for the transients of a test
  return config;
}

}  // namespace

TEST_CASE(flight, wind_tunnel_drive_moves_the_wings_through_the_linkage) {
  FlightSimConfig config;
  config.fixed_base = true;
  config.flapping.ground_cutoff = false;
  FlightSim sim(config);
  sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::fromRpy(0.0, -degToRad(6.0), 0.0), Vec3{8.0, 0.0, 0.0});
  PilotCommand command;
  command.frequency = 4.0;
  command.tail_direct = true;
  sim.run(command, 3.0);
  sim.clearWingbeats();

  double tracking_error = 0.0;
  double highest = -1.0;
  double lowest = 1.0;
  double asymmetry = 0.0;
  for (int k = 0; k < 2500; ++k) {
    const FlightSample& sample = sim.step(command);
    tracking_error = std::max(
        tracking_error, std::fabs(sample.flapping.sample.wing_angle_demand - sample.up_angle[kLeftWing]));
    highest = std::max(highest, sample.up_angle[kLeftWing]);
    lowest = std::min(lowest, sample.up_angle[kLeftWing]);
    asymmetry = std::max(asymmetry, std::fabs(sample.up_angle[kLeftWing] - sample.up_angle[kRightWing]));
  }
  CHECK_VALUE(tracking_error < 0.05, tracking_error);
  CHECK_VALUE(highest > 0.30 && highest < 0.41, highest);
  CHECK_VALUE(lowest < -0.30 && lowest > -0.41, lowest);
  CHECK_VALUE(asymmetry < 0.01, asymmetry);
  // The mount held the body.
  CHECK_NEAR(sim.state().linear_velocity.x, 8.0, 0.0);
  CHECK_NEAR(sim.state().angular_velocity.norm(), 0.0, 0.0);

  const std::vector<WingbeatRecord>& beats = sim.wingbeats();
  REQUIRE(beats.size() >= 8);
  for (const WingbeatRecord& beat : beats) {
    CHECK_NEAR(beat.frequency, 4.0, 0.12);
    CHECK(beat.has_drive);
    CHECK(beat.motor_torque_mean > 0.0);
    CHECK(beat.motor_torque_peak >= beat.motor_torque_rms);
    CHECK_VALUE(beat.electrical_power_mean > 0.3 && beat.electrical_power_mean < 60.0, beat.electrical_power_mean);
    CHECK(beat.electrical_power_mean >= beat.mechanical_power_mean);
    CHECK(std::isfinite(beat.lift) && std::isfinite(beat.thrust));
    CHECK_NEAR(beat.airspeed, 8.0, 1e-9);
  }
}

TEST_CASE(flight, motor_torque_trace_covers_every_wingbeat) {
  const std::string path = "test_torque_trace.csv";
  {
    FlightSimConfig config;
    config.fixed_base = true;
    config.flapping.ground_cutoff = false;
    config.flapping.torque_trace_csv = path;
    config.flapping.torque_trace_decimation = 2;
    FlightSim sim(config);
    sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::identity(), Vec3{8.0, 0.0, 0.0});
    PilotCommand command;
    command.frequency = 5.0;
    command.tail_direct = true;
    sim.run(command, 2.0);
  }
  std::ifstream file(path);
  REQUIRE(file.is_open());
  std::string line;
  std::getline(file, line);
  CHECK(line == TorqueTraceCsvWriter::header());
  int rows = 0;
  long last_wingbeat = -1;
  bool ordered = true;
  bool phase_in_range = true;
  while (std::getline(file, line)) {
    ++rows;
    // columns: time, wingbeat, phase, motor torque, ...
    const std::size_t first = line.find(',');
    const std::size_t second = line.find(',', first + 1);
    const std::size_t third = line.find(',', second + 1);
    const long wingbeat = std::stol(line.substr(first + 1, second - first - 1));
    const double phase = std::stod(line.substr(second + 1, third - second - 1));
    ordered = ordered && wingbeat >= last_wingbeat;
    phase_in_range = phase_in_range && phase >= 0.0 && phase < 1.0;
    last_wingbeat = wingbeat;
  }
  CHECK(rows == 1000);            // 2 s at 1 kHz, every second step
  CHECK(ordered);
  CHECK(phase_in_range);
  CHECK_VALUE(last_wingbeat >= 6, last_wingbeat);  // several complete wingbeats were traced
}

TEST_CASE(flight, start_command_launches_without_touching_velocities) {
  FlightSimConfig config = highStartConfig();
  FlightSim sim(config);
  sim.start();
  // Right after the command the bird is at the start pose and at rest: speed comes from forces only.
  CHECK_NEAR(sim.state().position.z, 30.0, 0.0);
  CHECK_NEAR(sim.state().linear_velocity.norm(), 0.0, 0.0);

  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 30.0;
  double largest_acceleration = 0.0;
  Vec3 previous_velocity = sim.state().linear_velocity;
  const long launch_steps = static_cast<long>(std::llround(config.aero.launch_duration / config.dt));
  for (long k = 0; k < launch_steps; ++k) {
    sim.step(command);
    const Vec3 velocity = sim.state().linear_velocity;
    largest_acceleration = std::max(largest_acceleration, (velocity - previous_velocity).norm() / config.dt);
    previous_velocity = velocity;
  }
  // No velocity jump: the acceleration stayed finite (launch limit plus wing reactions).
  CHECK_VALUE(largest_acceleration < 4.0 * config.aero.launch_max_acceleration, largest_acceleration);
  const double speed = sim.sample().aero.forces.airspeed;
  CHECK_VALUE(speed > 0.85 * config.aero.launch_speed && speed < 1.15 * config.aero.launch_speed, speed);
  CHECK_VALUE(std::fabs(sim.state().position.z - 30.0) < 1.0, sim.state().position.z);
}

TEST_CASE(flight, free_flight_holds_height_pitch_and_roll) {
  const FlightSimConfig config = highStartConfig();
  FlightSim sim(config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 30.0;
  const Means transient = averageOver(sim, command, 25.0);
  const Means steady = averageOver(sim, command, 8.0);

  CHECK(transient.finite && steady.finite);
  CHECK_VALUE(transient.lowest_height > 24.0, transient.lowest_height);
  CHECK_VALUE(std::fabs(steady.height - 30.0) < 0.5, steady.height);
  CHECK_VALUE(std::fabs(steady.pitch_up - config.pitch.trim_setpoint) < degToRad(3.0), radToDeg(steady.pitch_up));
  CHECK_VALUE(std::fabs(steady.roll_right) < degToRad(4.0), radToDeg(steady.roll_right));
  // The tail holds the cruise speed; the flapping frequency stays clear of what the drive can deliver.
  CHECK_VALUE(std::fabs(steady.airspeed - config.pitch.speed_reference) < 0.5, steady.airspeed);
  CHECK_VALUE(steady.frequency > 2.0 && steady.frequency < config.flapping.drive.speed.max_frequency - 1.0,
              steady.frequency);
  CHECK_VALUE(steady.electrical_power > 1.0 && steady.electrical_power < 50.0, steady.electrical_power);
  // In level flight the cycle-averaged lift carries the weight.
  const std::vector<WingbeatRecord>& beats = sim.wingbeats();
  REQUIRE(beats.size() > 20);
  double lift = 0.0;
  const std::size_t last = 20;
  for (std::size_t i = beats.size() - last; i < beats.size(); ++i) {
    lift += beats[i].lift / static_cast<double>(last);
  }
  CHECK_NEAR(lift, kBird2TotalMass * kGravity, 0.15 * kBird2TotalMass * kGravity);
}

TEST_CASE(flight, a_slow_or_fast_launch_ends_in_the_same_level_flight) {
  // The start values are the level-flight trim; a launch that misses the cruise speed by 1.5 m/s
  // either way is brought back to it by the speed hold of the pitch axis.
  for (double launch_speed : {9.0, 12.0}) {
    FlightSimConfig config = highStartConfig();
    config.aero.launch_speed = launch_speed;
    FlightSim sim(config);
    sim.start();
    PilotCommand command;
    command.height_hold = true;
    command.height_setpoint = 30.0;
    const Means transient = averageOver(sim, command, 25.0);
    const Means steady = averageOver(sim, command, 6.0);
    CHECK(transient.finite && steady.finite);
    CHECK_VALUE(transient.lowest_height > 26.0, transient.lowest_height);
    CHECK_VALUE(std::fabs(steady.height - 30.0) < 0.5, steady.height);
    CHECK_VALUE(std::fabs(steady.airspeed - config.pitch.speed_reference) < 0.5, steady.airspeed);
    CHECK_VALUE(std::fabs(steady.roll_right) < degToRad(4.0), radToDeg(steady.roll_right));
  }
}

TEST_CASE(flight, roll_commands_bank_and_turn_the_bird_symmetrically) {
  const FlightSimConfig config = highStartConfig();
  double mean_roll[2] = {0.0, 0.0};
  double heading_change[2] = {0.0, 0.0};
  const double sticks[2] = {1.0, -1.0};
  for (int run = 0; run < 2; ++run) {
    FlightSim sim(config);
    sim.start();
    PilotCommand command;
    command.height_hold = true;
    command.height_setpoint = 30.0;
    averageOver(sim, command, 15.0);
    command.roll_stick = sticks[run];
    const Means entering = averageOver(sim, command, 8.0);
    const Means banked = averageOver(sim, command, 4.0);
    mean_roll[run] = banked.roll_right;
    heading_change[run] = entering.heading_change + banked.heading_change;
    CHECK(banked.finite);
    CHECK_VALUE(banked.lowest_height > 20.0, banked.lowest_height);
  }
  // Stick right: right wing down and the nose swings to the right (heading decreases); stick left mirrors it.
  CHECK_VALUE(mean_roll[0] > degToRad(5.0), radToDeg(mean_roll[0]));
  CHECK_VALUE(mean_roll[1] < -degToRad(5.0), radToDeg(mean_roll[1]));
  CHECK_VALUE(heading_change[0] < -0.1, heading_change[0]);
  CHECK_VALUE(heading_change[1] > 0.1, heading_change[1]);
  CHECK_VALUE(std::fabs(mean_roll[0] + mean_roll[1]) < 0.3 * std::fabs(mean_roll[0]),
              radToDeg(mean_roll[0] + mean_roll[1]));
}

TEST_CASE(flight, pitch_stick_trades_speed_against_attitude) {
  const FlightSimConfig config = highStartConfig();
  double pitch[3] = {0.0, 0.0, 0.0};
  double speed[3] = {0.0, 0.0, 0.0};
  const double sticks[3] = {0.0, 1.0, -1.0};
  for (int run = 0; run < 3; ++run) {
    FlightSim sim(config);
    sim.start();
    PilotCommand command;
    command.height_hold = true;
    command.height_setpoint = 30.0;
    averageOver(sim, command, 15.0);
    command.pitch_stick = sticks[run];
    averageOver(sim, command, 10.0);
    const Means held = averageOver(sim, command, 5.0);
    pitch[run] = held.pitch_up;
    speed[run] = held.airspeed;
    // The stick is held for 15 s: the bird keeps flying level at its new speed (no stall, no dive).
    CHECK(held.finite);
    CHECK_VALUE(std::fabs(held.height - 30.0) < 1.0, held.height);
    CHECK_VALUE(std::fabs(held.roll_right) < degToRad(4.0), radToDeg(held.roll_right));
  }
  // Stick back: nose up and slower.  Stick forward: nose down and faster.  The speed hold stays in the
  // loop, so the attitude settles at about half the stick range and the speed moves by about 0.5 m/s.
  // (Towards higher speeds the trim attitude changes little, so the nose-down side is the smaller one.)
  const double range = config.pitch.stick_range;
  CHECK_VALUE(pitch[1] - pitch[0] > 0.15 * range && pitch[1] - pitch[0] < range, radToDeg(pitch[1] - pitch[0]));
  CHECK_VALUE(pitch[2] - pitch[0] < -0.05 * range && pitch[2] - pitch[0] > -range, radToDeg(pitch[2] - pitch[0]));
  CHECK_VALUE(speed[1] < speed[0] - 0.2 && speed[1] > speed[0] - 1.0, speed[1]);
  CHECK_VALUE(speed[2] > speed[0] + 0.2 && speed[2] < speed[0] + 1.2, speed[2]);
}

TEST_CASE(flight, height_setpoint_step_is_followed) {
  const FlightSimConfig config = highStartConfig();
  FlightSim sim(config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 30.0;
  averageOver(sim, command, 20.0);
  command.height_setpoint = 33.0;
  averageOver(sim, command, 20.0);
  const Means after = averageOver(sim, command, 5.0);
  CHECK(after.finite);
  CHECK_VALUE(std::fabs(after.height - 33.0) < 0.8, after.height);
}

TEST_CASE(flight, wings_stop_and_bird_descends_when_the_motor_is_off) {
  const FlightSimConfig config = highStartConfig();
  FlightSim sim(config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 30.0;
  averageOver(sim, command, 15.0);
  PilotCommand glide;        // manual mode, frequency 0
  const Means gliding = averageOver(sim, glide, 2.0);
  CHECK(gliding.finite);
  CHECK_VALUE(std::fabs(sim.sample().flapping.sample.crank_speed) < 3.0, sim.sample().flapping.sample.crank_speed);
  CHECK_VALUE(sim.state().linear_velocity.z < 0.0, sim.state().linear_velocity.z);  // a glide descends
  // The lift pushes the free-wheeling wings to the top of their stroke.
  CHECK_VALUE(sim.sample().up_angle[kLeftWing] > 0.2, sim.sample().up_angle[kLeftWing]);
  CHECK_NEAR(sim.sample().up_angle[kLeftWing], sim.sample().up_angle[kRightWing], 0.01);
  CHECK_VALUE(std::fabs(gliding.roll_right) < degToRad(6.0), radToDeg(gliding.roll_right));
}

TEST_CASE(flight, a_small_fin_keeps_the_glide_under_control) {
  // With the wings stopped at the top (26 deg of dihedral) and no vertical surface behind the centre
  // of mass, the airframe of the 3-D model departs into a spiral within a few seconds of gliding.
  // The optional fin (not in the 3-D model) is what a glide needs; this test flies that variant.
  FlightSimConfig config = highStartConfig();
  config.aero.start_position.z = 60.0;
  config.aero.aero.fin.area = 0.006;
  FlightSim sim(config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 60.0;
  const Means powered = averageOver(sim, command, 15.0);
  CHECK_VALUE(std::fabs(powered.roll_right) < degToRad(4.0), radToDeg(powered.roll_right));

  PilotCommand glide;
  averageOver(sim, glide, 3.0);  // wings come to rest, the nose goes down
  double largest_bank = 0.0;
  double lowest_speed = 1e9;
  const double start_height = sim.state().position.z;
  const double duration = 12.0;
  const long steps = static_cast<long>(std::llround(duration / config.dt));
  bool finite = true;
  for (long k = 0; k < steps; ++k) {
    const FlightSample& sample = sim.step(glide);
    largest_bank = std::max(largest_bank, std::fabs(sample.aero.attitude.roll_right));
    lowest_speed = std::min(lowest_speed, sample.aero.forces.airspeed);
    finite = finite && isFinite(sample.body.position);
  }
  const double sink_rate = (start_height - sim.state().position.z) / duration;
  CHECK(finite);
  CHECK_VALUE(largest_bank < degToRad(35.0), radToDeg(largest_bank));
  CHECK_VALUE(lowest_speed > 6.5, lowest_speed);
  CHECK_VALUE(sink_rate > 0.8 && sink_rate < 3.5, sink_rate);  // glide ratio between about 2.5 and 10
}

TEST_CASE(flight, membrane_wing_flies_level_too) {
  FlightSimConfig config = highStartConfig();
  config.aero.aero.wing_membrane.enabled = true;  // camber and twist follow the load
  FlightSim sim(config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 30.0;
  const Means transient = averageOver(sim, command, 25.0);
  const Means steady = averageOver(sim, command, 8.0);
  CHECK(transient.finite && steady.finite);
  CHECK_VALUE(transient.lowest_height > 22.0, transient.lowest_height);
  CHECK_VALUE(std::fabs(steady.height - 30.0) < 1.0, steady.height);
  CHECK_VALUE(std::fabs(steady.roll_right) < degToRad(5.0), radToDeg(steady.roll_right));
  CHECK_VALUE(steady.frequency > 2.0 && steady.frequency < config.flapping.drive.speed.max_frequency - 1.0,
              steady.frequency);
  // The skin was working: it twisted nose-down on average and carried camber.
  CHECK(std::fabs(sim.sample().aero.wing_camber[0]) > 1e-3);
}

TEST_CASE(flight, steerable_head_turns_the_bird) {
  FlightSimConfig config = highStartConfig();
  config.aero.aero.keel.head_max_deflection = 0.35;  // a hinged head: not in the 3-D model as built
  double heading_change[2] = {0.0, 0.0};
  const double sticks[2] = {1.0, -1.0};
  for (int run = 0; run < 2; ++run) {
    FlightSim sim(config);
    sim.start();
    PilotCommand command;
    command.height_hold = true;
    command.height_setpoint = 30.0;
    averageOver(sim, command, 15.0);
    command.head_stick = sticks[run];  // head only: the roll stick stays centred
    const Means turning = averageOver(sim, command, 10.0);
    heading_change[run] = turning.heading_change;
    CHECK(turning.finite);
    CHECK_VALUE(turning.lowest_height > 20.0, turning.lowest_height);
    CHECK_NEAR(sim.sample().aero.head_deflection, -sticks[run] * 0.35, 1e-3);
  }
  // Head to the right: the nose follows to the right (heading decreases); head to the left mirrors it.
  CHECK_VALUE(heading_change[0] < -0.03, heading_change[0]);
  CHECK_VALUE(heading_change[1] > 0.03, heading_change[1]);
}

// ------------------------------------------------------------------------------------- level-flight trim

namespace {

LevelTrimOptions trimOptionsFor(const FlightSimConfig& config) {
  LevelTrimOptions options;
  options.amplitude = config.flapping.flap_amplitude;
  options.frequency_max = config.flapping.drive.speed.max_frequency;
  options.pitch_guess = config.pitch.trim_setpoint;
  options.frequency_guess = config.flapping.height.trim_frequency;
  options.elevator_guess = config.pitch.trim_deflection;
  return options;
}

PrescribedCondition conditionAt(const LevelTrim& trim, const LevelTrimOptions& options) {
  PrescribedCondition condition;
  condition.speed = trim.speed;
  condition.pitch_up = trim.pitch_up;
  condition.frequency = trim.frequency;
  condition.elevator = trim.elevator;
  condition.amplitude = options.amplitude;
  condition.steps_per_cycle = options.steps_per_cycle;
  condition.settle_cycles = options.settle_cycles;
  condition.average_cycles = options.average_cycles;
  return condition;
}

}  // namespace

TEST_CASE(flight, level_flight_trim_balances_lift_thrust_and_moment) {
  const FlightSimConfig config;
  const LevelTrimOptions options = trimOptionsFor(config);
  const double weight = kBird2TotalMass * kGravity;

  const LevelTrim trim = levelFlightTrim(config.aero, config.aero.launch_speed, options);
  REQUIRE(trim.found);
  CHECK_VALUE(trim.pitch_up > degToRad(2.0) && trim.pitch_up < degToRad(10.0), radToDeg(trim.pitch_up));
  CHECK_VALUE(trim.frequency > 4.0 && trim.frequency < options.frequency_max - 1.0, trim.frequency);
  CHECK_VALUE(std::fabs(trim.elevator) < degToRad(12.0), radToDeg(trim.elevator));

  // The point really is an equilibrium of the cycle-averaged forces.
  const FlapAverages averages = averagePrescribedFlapping(config.aero, conditionAt(trim, options));
  CHECK_NEAR(averages.lift, weight, 0.005 * weight);
  CHECK_NEAR(averages.thrust, 0.0, 0.005 * weight);
  CHECK_NEAR(averages.pitch_moment_nose_up, 0.0, 0.001);
  CHECK_VALUE(averages.aero_power > 3.0 && averages.aero_power < 40.0, averages.aero_power);

  // Faster flight needs less attitude; far below the cruise speed there is no level flight at all
  // (the wing cannot carry the weight any more, or the drive cannot overcome the drag).
  LevelTrimOptions from_trim = options;
  from_trim.pitch_guess = trim.pitch_up;
  from_trim.frequency_guess = trim.frequency;
  from_trim.elevator_guess = trim.elevator;
  const LevelTrim faster = levelFlightTrim(config.aero, config.aero.launch_speed + 1.5, from_trim);
  REQUIRE(faster.found);
  CHECK_VALUE(faster.pitch_up < trim.pitch_up, radToDeg(faster.pitch_up));
  const LevelTrim too_slow = levelFlightTrim(config.aero, 6.0, options);
  CHECK(!too_slow.found);
  CHECK(too_slow.lift_error < 0.0 || too_slow.thrust_error < 0.0);
}

TEST_CASE(flight, defaults_start_the_bird_in_its_level_flight_trim) {
  // Start attitude, controller setpoints and the elevator the pitch loop works around are the trim of
  // the launch speed, so "start" puts the bird into level flight instead of into a transient.
  const FlightSimConfig config;
  const LevelTrim trim = levelFlightTrim(config.aero, config.aero.launch_speed, trimOptionsFor(config));
  REQUIRE(trim.found);
  CHECK_NEAR(config.aero.start_pitch_up, trim.pitch_up, degToRad(0.5));
  CHECK_NEAR(config.pitch.trim_setpoint, trim.pitch_up, degToRad(0.5));
  CHECK_NEAR(config.pitch.trim_deflection, trim.elevator, degToRad(1.0));
  CHECK_NEAR(config.pitch.speed_reference, config.aero.launch_speed, 1e-12);
  // In free flight the fuselage answers every wingbeat by heaving and pitching, which costs thrust:
  // the bird needs a higher frequency than the same bird on a wind-tunnel mount.
  const double mount_frequency = trim.frequency;
  CHECK_VALUE(config.flapping.height.trim_frequency > mount_frequency &&
                  config.flapping.height.trim_frequency < mount_frequency + 2.5,
              mount_frequency);
}

TEST_CASE(flight, flapping_sideslip_derivatives_and_the_optional_fin) {
  const FlightSimConfig config;
  const LevelTrimOptions options = trimOptionsFor(config);
  const LevelTrim trim = levelFlightTrim(config.aero, config.aero.launch_speed, options);
  REQUIRE(trim.found);
  PrescribedCondition condition = conditionAt(trim, options);

  // Without sideslip the lateral loads of the symmetric bird average out.
  const FlapAverages straight = averagePrescribedFlapping(config.aero, condition);
  CHECK_VALUE(std::fabs(straight.side_force_left) < 0.02, straight.side_force_left);
  CHECK_VALUE(std::fabs(straight.yaw_moment_left) < 0.01, straight.yaw_moment_left);
  CHECK_VALUE(std::fabs(straight.roll_moment_right) < 0.01, straight.roll_moment_right);

  // As built: the dihedral rolls the bird away from the slip, the side force resists it.
  const LateralStability as_built = lateralStabilityFlapping(config.aero, condition);
  CHECK_VALUE(as_built.roll_moment_slope > 0.3, as_built.roll_moment_slope);
  CHECK_VALUE(as_built.side_force_slope < 0.0, as_built.side_force_slope);
  CHECK(std::isfinite(as_built.yaw_moment_slope));

  // A fin behind the centre of mass adds weathercock stability: dynamic pressure * area * slope * arm.
  AeroConfig finned = config.aero;
  finned.aero.fin.area = 0.008;
  const LateralStability with_fin = lateralStabilityFlapping(finned, condition);
  const Bird2Model model = makeBird2Model(finned.aero);
  const double dynamic_pressure = 0.5 * config.aero.air_density * trim.speed * trim.speed;
  const double arm = model.centreOfMass().x - model.fin.position.x;
  const double expected = dynamic_pressure * model.fin.area * model.fin.liftSlope() * arm;
  CHECK_VALUE(expected > 0.05, expected);
  CHECK_NEAR(with_fin.yaw_moment_slope - as_built.yaw_moment_slope, expected, 0.25 * expected);
  CHECK_VALUE(with_fin.side_force_slope < as_built.side_force_slope, with_fin.side_force_slope);
  // No fin by default: that is the airframe of the 3-D model.
  CHECK_NEAR(makeBird2Model().fin.area, 0.0, 0.0);
}

