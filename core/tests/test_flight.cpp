#include "mini_test.hpp"

#include <cmath>
#include <utility>

#include "ornithopter/flight_sim.hpp"
#include "test_support.hpp"

using namespace ornithopter;

namespace {

struct FlightSummary {
  double frequency{0.0};
  double power{0.0};
  double pitch{0.0};
  double speed{0.0};
  double height_error{0.0};
  double roll_peak{0.0};
  bool crashed{false};
};

FlightSummary fly(const Airframe& airframe_in, double duration, double roll_stick = 0.0, double yaw_stick = 0.0) {
  Airframe airframe = airframe_in;
  airframe.logs = LogSettings{};
  FlightSim sim(airframe);
  sim.start();
  FlightSummary summary;
  double held = airframe.launch.start_position.z;
  double window = 0.0;
  const double dt = sim.config().dt;
  const long steps = static_cast<long>(std::llround(duration / dt));
  for (long k = 0; k < steps; ++k) {
    PilotCommand command;
    command.height_hold = true;
    command.height_setpoint = held;
    if (sim.time() > 0.5 * duration) {
      command.roll_stick = roll_stick;
      command.yaw_stick = yaw_stick;
    }
    const FlightSample& sample = sim.step(command);
    held = sample.drive.height_setpoint;
    if (sample.body.position.z < 0.0) {
      summary.crashed = true;
      break;
    }
    if (sim.time() >= duration - 5.0) {
      window += dt;
      summary.frequency += sample.drive.sample.crank_speed / kTwoPi * dt;
      summary.power += sample.drive.sample.electrical_power * dt;
      summary.pitch += sample.aero.attitude.pitch_up * dt;
      summary.speed += sample.aero.forces.airspeed * dt;
      summary.height_error += (sample.body.position.z - held) * dt;
      summary.roll_peak = std::max(summary.roll_peak, std::fabs(sample.aero.attitude.roll_right));
    }
  }
  if (window > 0.0) {
    summary.frequency /= window;
    summary.power /= window;
    summary.pitch /= window;
    summary.speed /= window;
    summary.height_error /= window;
  }
  return summary;
}

}  // namespace

TEST_CASE(regression, bird2_flies_exactly_as_in_v2) {
  // v2 (the v2 release, ornithopter_cli fly --duration 30), last 5 s: 7.931 Hz, 25.620 W,
  // 5.465 deg nose up, 10.509 m/s.
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  const FlightSummary summary = fly(airframe, 30.0);
  CHECK(!summary.crashed);
  CHECK_NEAR(summary.frequency, 7.931, 0.002);
  CHECK_NEAR(summary.power, 25.620, 0.01);
  CHECK_NEAR(radToDeg(summary.pitch), 5.465, 0.002);
  CHECK_NEAR(summary.speed, 10.509, 0.002);
}

TEST_CASE(regression, bird2_level_trim_as_in_v2) {
  // v2 ornithopter_cli trim at 10.5 m/s (sinusoidal +/-0.35 rad): 5.63 deg, 6.44 Hz, 4.56 deg, 11.85 W.
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  LevelTrimOptions options;
  options.use_mechanism = false;
  options.amplitude = 0.35;
  options.pitch_guess = 0.098;
  options.frequency_guess = 6.4;
  options.elevator_guess = 0.08;
  const LevelTrim trim = levelFlightTrim(airframe, 10.5, options);
  CHECK(trim.found);
  CHECK_NEAR(radToDeg(trim.pitch_up), 5.63, 0.03);
  CHECK_NEAR(trim.frequency, 6.44, 0.03);
  CHECK_NEAR(radToDeg(trim.elevator), 4.56, 0.05);
  CHECK_NEAR(trim.averages.aero_power, 11.85, 0.1);
}

TEST_CASE(flight, an_airframe_that_is_not_bird2_runs_through_the_same_simulator) {
  // The generic conventional ornithopter (elevator and rudder on their own joints, no roll control):
  // on a wind-tunnel mount the drive reaches its frequency, the servos follow the mixer, and the
  // rudder yaws the nose the way its sign says.
  const Airframe airframe = airframeFromJson(test_support::conventionalOrnithopter());
  struct Mounted {
    double frequency{0.0};
    double lift{0.0};
    double elevator{0.0};
    double rudder{0.0};
    double yaw_moment{0.0};
    bool wingbeats{false};
  };
  const auto mounted = [&](double rudder) {
    FlightSimConfig config;
    config.fixed_base = true;
    FlightSim sim(airframe, config);
    sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::fromRpy(0.0, -0.08, 0.0), Vec3{7.0, 0.0, 0.0});
    PilotCommand command;
    command.frequency = 5.0;
    command.direct = true;
    command.elevator = 0.1;
    command.rudder = rudder;
    sim.run(command, 2.0);
    sim.clearWingbeats();
    Mounted result;
    const int steps = 1000;
    for (int k = 0; k < steps; ++k) {
      result.yaw_moment += sim.step(command).aero.total_moment_body.z / steps;
    }
    result.wingbeats = !sim.wingbeats().empty();
    if (result.wingbeats) {
      result.frequency = sim.wingbeats().back().frequency;
      result.lift = sim.wingbeats().back().lift;
    }
    result.elevator = sim.sample().control.deflection[0];
    result.rudder = sim.sample().control.deflection[1];
    return result;
  };
  const Mounted neutral = mounted(0.0);
  REQUIRE(neutral.wingbeats);
  CHECK_NEAR(neutral.frequency, 5.0, 0.05);
  CHECK(neutral.lift > 0.0);
  CHECK_NEAR(neutral.elevator, 0.1, 0.02);  // trailing edge up
  CHECK_NEAR(neutral.rudder, 0.0, 0.02);    // centred
  const Mounted turned = mounted(0.2);
  CHECK_NEAR(turned.rudder, 0.2, 0.03);
  CHECK_VALUE(turned.yaw_moment > neutral.yaw_moment + 0.002, turned.yaw_moment - neutral.yaw_moment);  // nose left

  // And free flight runs without numerical trouble for a second (stability is the airframe's business).
  FlightSim free(airframe);
  free.start();
  PilotCommand command;
  command.frequency = 5.0;
  bool finite = true;
  for (int k = 0; k < 1000; ++k) {
    const FlightSample& step = free.step(command);
    finite = finite && isFinite(step.body.position) && std::isfinite(step.aero.forces.lift);
  }
  CHECK(finite);
}

TEST_CASE(flight, full_physics_bird2_flies_level) {
  // Wake, dynamic stall and strip pitch-rate terms together: bird2 still flies a steady level flight.
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"),
                                         {"aero.wake.enabled=true", "aero.dynamic_stall=true",
                                          "aero.pitch_rate_effects=true"});
  const FlightSummary summary = fly(airframe, 20.0);
  CHECK(!summary.crashed);
  CHECK_VALUE(std::fabs(summary.height_error) < 0.3, summary.height_error);
  CHECK_VALUE(summary.frequency > 5.0 && summary.frequency < 10.01, summary.frequency);
  CHECK_VALUE(summary.roll_peak < degToRad(5.0), radToDeg(summary.roll_peak));
}


TEST_CASE(flight, plane_crank_drive_flaps_both_wings_alike_on_the_mount) {
  // The conventional test airframe with the gears parallel to the body: one crank shaft in the plane
  // of symmetry, a ball-jointed pushrod to each wing.  On the mount the drive reaches its frequency
  // and the two wing joints stay mirror images (no roll moment from the drive).
  Json json = test_support::conventionalOrnithopter();
  Json& drive = json["drive"];
  drive.erase("four_bar");
  drive.set("layout", "plane_crank");
  Json plane = Json::object();
  plane.set("design", "target");
  plane.set("amplitude_deg", 28.0);
  plane.set("mid_stroke_deg", 5.0);
  plane.set("rocker_length", 0.015);
  plane.set("pin_offset", 0.004);
  plane.set("hinge_y", 0.006);
  plane.set("hinge_z", 0.03);
  drive.set("plane_crank", plane);
  const Airframe airframe = airframeFromJson(json);
  FlightSimConfig config;
  config.fixed_base = true;
  FlightSim sim(airframe, config);
  sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::fromRpy(0.0, -0.08, 0.0), Vec3{7.0, 0.0, 0.0});
  PilotCommand command;
  command.frequency = 5.0;
  command.direct = true;
  sim.run(command, 2.0);
  double largest_difference = 0.0;
  double roll = 0.0;
  const int steps = 1000;
  const int left = airframe.links[static_cast<std::size_t>(airframe.drive.joints[0].link)].dof;
  const int right = airframe.links[static_cast<std::size_t>(airframe.drive.joints[1].link)].dof;
  for (int k = 0; k < steps; ++k) {
    const FlightSample& sample = sim.step(command);
    const TreeState& state = sim.state();
    const double up_left = airframe.drive.joints[0].up_sign * state.q[static_cast<std::size_t>(left)];
    const double up_right = airframe.drive.joints[1].up_sign * state.q[static_cast<std::size_t>(right)];
    largest_difference = std::max(largest_difference, std::fabs(up_left - up_right));
    roll += sample.aero.total_moment_body.x / steps;
  }
  REQUIRE(!sim.wingbeats().empty());
  CHECK_NEAR(sim.wingbeats().back().frequency, 5.0, 0.05);
  CHECK_VALUE(largest_difference < 1e-6, largest_difference);
  CHECK_VALUE(std::fabs(roll) < 1e-3, roll);
}
