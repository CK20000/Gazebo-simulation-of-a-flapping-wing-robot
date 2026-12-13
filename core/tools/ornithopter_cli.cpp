// ornithopter_cli - the physics library on the command line, for any airframe file.
//
//   ornithopter_cli <command> [--airframe FILE] [--set path=value ...] [--physics full] [options]
//
// Run without arguments for the list of commands.  Every number of an airframe can be changed for
// one run with --set (e.g. --set drive.motor.supply_voltage=7.4); --physics full switches on the
// vortex wake, dynamic stall and the strip pitch-rate terms together.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ornithopter/airframe.hpp"
#include "ornithopter/bird2.hpp"
#include "ornithopter/flight_sim.hpp"
#include "ornithopter/mechanism.hpp"

using namespace ornithopter;

namespace {

const char* kUsage =
    "usage: ornithopter_cli <command> [--airframe FILE] [--set path=value ...] [--physics full|quasi-steady] [options]\n"
    "\n"
    "commands\n"
    "  info                          summary of the airframe and what looks wrong in it\n"
    "  mechanism [--out CSV]         kinematics of the flapping mechanism over one crank revolution\n"
    "  prescribed                    cycle-averaged forces for one point (--frequency --speed --pitch-deg\n"
    "                                --elevator-deg [--sinusoid --amplitude-deg --mid-deg])\n"
    "  trim [--from --to --step]     steady level flight over speed (power curve) [--out CSV] [--sinusoid]\n"
    "  stability [--speed --pitch-deg]  neutral point, static margin, sideslip derivatives\n"
    "  drive [--from --to --step]    frequency sweep with motor and mechanism, body on a mount [--out CSV]\n"
    "  fly [--duration --out-dir]    free flight with all controllers; see the fly options in docs/user_guide.md\n"
    "  timing [--duration]           cost of the aerodynamics per simulated second (real-time check)\n"
    "  export-bird2 --out FILE       write v2's bird2 as an airframe file\n"
    "\n"
    "The default airframe is airframes/bird3/airframe.json (from the working directory).\n";

struct Arguments {
  std::string command;
  std::map<std::string, std::string> options;
  std::vector<std::string> overrides;

  bool has(const std::string& name) const { return options.count(name) > 0; }
  double number(const std::string& name, double fallback) const {
    const auto found = options.find(name);
    if (found == options.end()) {
      return fallback;
    }
    std::istringstream stream(found->second);
    stream.imbue(std::locale::classic());
    double value = 0.0;
    stream >> value;
    if (stream.fail()) {
      throw std::invalid_argument("--" + name + ": not a number: " + found->second);
    }
    return value;
  }
  std::string text(const std::string& name, const std::string& fallback) const {
    const auto found = options.find(name);
    return found == options.end() ? fallback : found->second;
  }
};

Arguments parseArguments(int argc, char** argv) {
  Arguments arguments;
  if (argc < 2) {
    throw std::invalid_argument("missing command");
  }
  arguments.command = argv[1];
  for (int index = 2; index < argc; ++index) {
    const std::string token = argv[index];
    if (token == "--set") {
      if (index + 1 >= argc) {
        throw std::invalid_argument("--set needs path=value");
      }
      arguments.overrides.push_back(argv[++index]);
    } else if (token.rfind("--", 0) == 0) {
      const std::string name = token.substr(2);
      const bool has_value = index + 1 < argc && std::string(argv[index + 1]).rfind("--", 0) != 0;
      arguments.options[name] = has_value ? argv[++index] : "true";
    } else if (token.find('=') != std::string::npos) {
      arguments.overrides.push_back(token);  // name=value without --set
    } else {
      throw std::invalid_argument("unexpected argument: " + token);
    }
  }
  return arguments;
}

Airframe loadFromArguments(const Arguments& arguments) {
  std::vector<std::string> overrides;
  const std::string physics = arguments.text("physics", "");
  if (physics == "full") {
    overrides.push_back("aero.wake.enabled=true");
    overrides.push_back("aero.dynamic_stall=true");
    overrides.push_back("aero.pitch_rate_effects=true");
  } else if (physics == "quasi-steady") {
    overrides.push_back("aero.wake.enabled=false");
    overrides.push_back("aero.dynamic_stall=false");
    overrides.push_back("aero.pitch_rate_effects=false");
  } else if (!physics.empty()) {
    throw std::invalid_argument("--physics: full or quasi-steady");
  }
  if (arguments.has("wake")) {
    overrides.push_back("aero.wake.enabled=true");
  }
  overrides.insert(overrides.end(), arguments.overrides.begin(), arguments.overrides.end());
  return loadAirframe(arguments.text("airframe", "airframes/bird3/airframe.json"), overrides);
}

std::ofstream openCsv(const std::string& path) {
  std::ofstream stream(path, std::ios::out | std::ios::trunc);
  if (!stream.is_open()) {
    throw std::runtime_error("cannot write " + path);
  }
  stream.imbue(std::locale::classic());
  stream << std::setprecision(8);
  return stream;
}

double tipTravel(const Airframe& airframe) {
  if (!airframe.drive.present) {
    return 0.0;
  }
  const FlapMechanism mechanism = makeFlapMechanism(airframe.drive.params);
  return 2.0 * std::sin(mechanism.linkage().amplitude()) * 0.5 * airframe.wingSpan();
}

// ---------------------------------------------------------------------------------------------------- info

int commandInfo(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  std::cout << describeAirframe(airframe);
  const std::vector<std::string> notes = checkAirframe(airframe);
  if (notes.empty()) {
    std::cout << "checks: nothing to report\n";
  } else {
    std::cout << "checks:\n";
    for (const std::string& note : notes) {
      std::cout << "  - " << note << "\n";
    }
  }
  return 0;
}

int commandExportBird2(const Arguments& arguments) {
  const std::string path = arguments.text("out", "airframe.json");
  bird2AirframeJson().save(path);
  std::cout << "written: " << path << "\n";
  return 0;
}

// ----------------------------------------------------------------------------------------------- mechanism

int commandMechanism(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  if (!airframe.drive.present) {
    throw std::runtime_error("the airframe has no flapping drive");
  }
  const FlapDriveParams& params = airframe.drive.params;
  const FlapMechanism mechanism = makeFlapMechanism(params);
  const WingLinkage& linkage = mechanism.linkage();
  const bool plane = params.layout == MechanismLayout::kPlaneCrank;
  std::cout << std::fixed << std::setprecision(3);
  if (plane) {
    const PlaneCrankGeometry& g = params.plane_crank;
    std::cout << "plane crank (left side, x forward, y towards the tip, z up, crank centre at the origin) [mm]\n"
              << "  crank radius " << g.crank_radius * 1000.0 << ", crank pin " << g.pin_offset * 1000.0
              << " off the plane of symmetry, pushrod " << g.coupler_length * 1000.0 << ", lever "
              << g.rocker_length * 1000.0 << " in the plane x = " << g.lever_x * 1000.0 << ", hinge at (y "
              << g.hinge_y * 1000.0 << ", z " << g.hinge_z * 1000.0 << "), branch " << g.branch << ", lever angle "
              << radToDeg(g.lever_angle) << " deg\n";
  } else {
    const FourBarGeometry& g = params.four_bar;
    std::cout << "four-bar (left side, u towards the tip, v up, crank centre at the origin) [mm]\n"
              << "  crank radius " << g.crank_radius * 1000.0 << ", pushrod " << g.coupler_length * 1000.0 << ", lever "
              << g.rocker_length * 1000.0 << ", hinge at (" << g.hinge_u * 1000.0 << ", " << g.hinge_v * 1000.0
              << "), branch " << g.branch << ", lever angle " << radToDeg(g.lever_angle) << " deg\n";
  }
  std::cout << std::setprecision(2) << "  stroke " << radToDeg(linkage.angleMin()) << " .. "
            << radToDeg(linkage.angleMax()) << " deg (amplitude " << radToDeg(linkage.amplitude())
            << ", middle " << radToDeg(linkage.midStroke()) << ")\n"
            << "  downstroke / upstroke time " << linkage.downstrokeRatio() << "\n"
            << "  smallest transmission angle " << radToDeg(linkage.minTransmissionAngle()) << " deg\n"
            << "  largest pushrod force per N m of hinge torque " << linkage.maxPushrodForcePerTorque() << " N\n"
            << "  layout " << mechanismLayoutName(params.layout) << ", phase of the right wing behind the left "
            << radToDeg(mechanism.phaseDifference()) << " deg\n";
  const std::string path = arguments.text("out", "");
  if (!path.empty()) {
    std::ofstream csv = openCsv(path);
    csv << "crank_deg,left_wing_deg,right_wing_deg,left_ratio,right_ratio,transmission_deg,lever_arm_mm,"
           "pin_x_mm,pin_y_mm,pin_z_mm,joint_x_mm,joint_y_mm,joint_z_mm\n";
    for (int k = 0; k <= 360; ++k) {
      const double psi = degToRad(static_cast<double>(k));
      double pin[3] = {0.0, 0.0, 0.0};
      double joint[3] = {0.0, 0.0, 0.0};
      if (plane) {
        dynamic_cast<const PlaneCrank&>(linkage).points(psi, pin, joint);
      } else {
        // planar four-bar: u -> y (towards the tip), v -> z, in the plane x = 0
        mechanism.fourBar().points(psi, pin[1], pin[2], joint[1], joint[2]);
      }
      csv << k << ',' << radToDeg(mechanism.wingAngle(0, psi)) << ',' << radToDeg(mechanism.wingAngle(1, psi)) << ','
          << mechanism.ratio(0, psi) << ',' << mechanism.ratio(1, psi) << ','
          << radToDeg(linkage.transmissionAngle(psi)) << ',' << linkage.pushrodLeverArm(psi) * 1000.0;
      for (int axis = 0; axis < 3; ++axis) {
        csv << ',' << pin[axis] * 1000.0;
      }
      for (int axis = 0; axis < 3; ++axis) {
        csv << ',' << joint[axis] * 1000.0;
      }
      csv << "\n";
    }
    std::cout << "written: " << path << "\n";
  }
  return 0;
}

// --------------------------------------------------------------------------------------------- prescribed

PrescribedCondition conditionFrom(const Airframe& airframe, const Arguments& arguments) {
  PrescribedCondition condition;
  condition.frequency = arguments.number("frequency", airframe.controller.height.trim_frequency);
  condition.speed = arguments.number("speed", airframe.launch.launch_speed);
  condition.pitch_up = degToRad(arguments.number("pitch-deg", radToDeg(airframe.launch.start_pitch_up)));
  condition.elevator = degToRad(arguments.number("elevator-deg", radToDeg(airframe.controller.pitch.trim_deflection)));
  condition.use_mechanism = !arguments.has("sinusoid");
  condition.amplitude = degToRad(arguments.number("amplitude-deg", 20.05));
  condition.mid_stroke = degToRad(arguments.number("mid-deg", 0.0));
  condition.steps_per_cycle = static_cast<int>(arguments.number("steps-per-cycle", 400));
  condition.settle_cycles = static_cast<int>(arguments.number("settle-cycles", 2));
  condition.average_cycles = static_cast<int>(arguments.number("average-cycles", 2));
  return condition;
}

int commandPrescribed(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  const PrescribedCondition condition = conditionFrom(airframe, arguments);
  const FlapAverages averages = averagePrescribedFlapping(airframe, condition);
  std::cout << std::fixed << std::setprecision(4);
  std::cout << "lift_N = " << averages.lift << "\nthrust_N = " << averages.thrust << "\nwing_lift_N = "
            << averages.wing_lift << "\nwing_thrust_N = " << averages.wing_thrust << "\npitch_moment_Nm = "
            << averages.pitch_moment_nose_up << "\naero_power_W = " << averages.aero_power
            << "\nhinge_moment_peak_Nm = " << averages.hinge_moment_peak << "\nlift_min_N = " << averages.lift_min
            << "\nlift_max_N = " << averages.lift_max << "\nweight_N = " << airframe.totalMass() * kGravity << "\n";
  return 0;
}

// --------------------------------------------------------------------------------------------------- trim

int commandTrim(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  const double from = arguments.number("from", airframe.launch.launch_speed - 1.0);
  const double to = arguments.number("to", airframe.launch.launch_speed + 2.0);
  const double step = std::max(arguments.number("step", 0.5), 0.05);
  const std::string path = arguments.text("out", "level_flight_trim.csv");

  LevelTrimOptions options;
  options.use_mechanism = !arguments.has("sinusoid");
  options.amplitude = degToRad(arguments.number("amplitude-deg", 20.05));
  options.frequency_max = arguments.number("max-frequency", airframe.drive.params.speed.max_frequency);
  options.pitch_guess = airframe.controller.pitch.trim_setpoint;
  options.frequency_guess = arguments.number("frequency-guess", 0.82 * airframe.controller.height.trim_frequency);
  options.elevator_guess = airframe.controller.pitch.trim_deflection;
  options.steps_per_cycle = static_cast<int>(arguments.number("steps-per-cycle", 200));
  options.settle_cycles = static_cast<int>(arguments.number("settle-cycles", 1));

  std::ofstream csv = openCsv(path);
  csv << "speed_mps,found,pitch_deg,frequency_hz,elevator_deg,lift_N,net_thrust_N,pitch_moment_Nm,aero_power_W,"
         "hinge_moment_peak_Nm,lift_min_N,lift_max_N,strouhal,yaw_moment_slope_Nm_per_rad,roll_moment_slope_Nm_per_rad,"
         "limit\n";
  const double weight = airframe.totalMass() * kGravity;
  const double tip_travel = tipTravel(airframe);
  std::cout << "Steady level flight of " << airframe.name << " (lift = weight " << std::setprecision(4) << weight
            << " N, thrust = drag, no pitching moment), up to " << options.frequency_max << " Hz\n";
  std::cout << " V[m/s]  pitch[deg]  f[Hz]  elevator[deg]  aero power[W]  St    yaw slope  roll slope  result\n";
  std::cout << std::fixed;

  std::vector<double> speeds;
  for (double speed = from; speed <= to + 1e-9; speed += step) {
    speeds.push_back(speed);
  }
  const auto solve = [&](double speed, const LevelTrim* neighbour) {
    LevelTrimOptions local = options;
    if (neighbour != nullptr) {
      local.pitch_guess = neighbour->pitch_up;
      local.frequency_guess = neighbour->frequency;
      local.elevator_guess = neighbour->elevator;
    }
    return levelFlightTrim(airframe, speed, local);
  };
  std::vector<LevelTrim> trims(speeds.size());
  const LevelTrim* last_found = nullptr;
  for (std::size_t i = 0; i < speeds.size(); ++i) {
    trims[i] = solve(speeds[i], last_found);
    if (trims[i].found) {
      last_found = &trims[i];
    }
  }
  for (std::size_t i = speeds.size(); i-- > 0;) {
    if (!trims[i].found && i + 1 < speeds.size() && trims[i + 1].found) {
      const LevelTrim retry = solve(speeds[i], &trims[i + 1]);
      if (retry.found) {
        trims[i] = retry;
      }
    }
  }
  double best_power = 1e300;
  double best_speed = 0.0;
  double slowest = -1.0;
  double fastest = -1.0;
  for (std::size_t i = 0; i < speeds.size(); ++i) {
    const double speed = speeds[i];
    const LevelTrim& trim = trims[i];
    std::string limit;
    if (!trim.found) {
      limit = trim.frequency_limited && trim.thrust_error < 0.0
                  ? "thrust"
                  : trim.pitch_limited && trim.lift_error < 0.0 ? "lift"
                                                                : trim.elevator_limited ? "elevator" : "no convergence";
    }
    const double strouhal = speed > 0.0 ? trim.frequency * tip_travel / speed : 0.0;
    LateralStability lateral;
    if (trim.found && !arguments.has("no-lateral")) {
      PrescribedCondition condition;
      condition.speed = speed;
      condition.pitch_up = trim.pitch_up;
      condition.frequency = trim.frequency;
      condition.elevator = trim.elevator;
      condition.use_mechanism = options.use_mechanism;
      condition.amplitude = options.amplitude;
      condition.steps_per_cycle = options.steps_per_cycle;
      condition.settle_cycles = options.settle_cycles;
      condition.average_cycles = options.average_cycles;
      lateral = lateralStabilityFlapping(airframe, condition);
    }
    csv << speed << ',' << (trim.found ? 1 : 0) << ',' << radToDeg(trim.pitch_up) << ',' << trim.frequency << ','
        << radToDeg(trim.elevator) << ',' << trim.averages.lift << ',' << trim.averages.thrust << ','
        << trim.averages.pitch_moment_nose_up << ',' << trim.averages.aero_power << ','
        << trim.averages.hinge_moment_peak << ',' << trim.averages.lift_min << ',' << trim.averages.lift_max << ','
        << strouhal << ',' << lateral.yaw_moment_slope << ',' << lateral.roll_moment_slope << ',' << limit << "\n";
    std::cout << std::setprecision(2) << std::setw(7) << speed << std::setw(12) << radToDeg(trim.pitch_up)
              << std::setw(7) << trim.frequency << std::setw(15) << radToDeg(trim.elevator) << std::setw(15)
              << trim.averages.aero_power << std::setw(6) << strouhal << std::setprecision(3) << std::setw(11)
              << lateral.yaw_moment_slope << std::setw(12) << lateral.roll_moment_slope << "   ";
    if (trim.found) {
      std::cout << "level flight\n";
      if (trim.averages.aero_power < best_power) {
        best_power = trim.averages.aero_power;
        best_speed = speed;
      }
      slowest = slowest < 0.0 ? speed : slowest;
      fastest = speed;
    } else {
      std::cout << "none (" << limit << ")\n";
    }
  }
  if (slowest > 0.0) {
    std::cout << std::setprecision(2) << "level flight found from " << slowest << " to " << fastest
              << " m/s; least aerodynamic power " << best_power << " W at " << best_speed << " m/s\n";
  } else {
    std::cout << "no level flight found in this speed range\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

// ---------------------------------------------------------------------------------------------- stability

int commandStability(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  const double speed = arguments.number("speed", airframe.launch.launch_speed);
  const double pitch = degToRad(arguments.number("pitch-deg", radToDeg(airframe.launch.start_pitch_up)));
  const StaticStability longitudinal = staticStability(airframe, speed, pitch);
  const LateralStability lateral = lateralStability(airframe, speed, pitch);
  std::cout << std::fixed << std::setprecision(4);
  std::cout << "glide at " << speed << " m/s, " << radToDeg(pitch) << " deg nose up, wings at rest\n"
            << "  lift slope " << longitudinal.lift_slope << " N/rad, pitching-moment slope "
            << longitudinal.moment_slope_nose_up << " N m/rad\n"
            << "  neutral point x " << longitudinal.neutral_point_x << " m, centre of mass x "
            << longitudinal.centre_of_mass_x << " m, static margin " << longitudinal.static_margin * 100.0
            << " % of the mean chord (positive = stable)\n"
            << "  sideslip: side force " << lateral.side_force_slope << " N/rad, yaw " << lateral.yaw_moment_slope
            << " N m/rad (positive = weathercock stable), roll " << lateral.roll_moment_slope
            << " N m/rad (positive = dihedral effect)\n";
  if (airframe.drive.present) {
    PrescribedCondition condition = conditionFrom(airframe, arguments);
    condition.speed = speed;
    condition.pitch_up = pitch;
    const LateralStability flapping = lateralStabilityFlapping(airframe, condition);
    std::cout << "  while flapping at " << condition.frequency << " Hz: yaw " << flapping.yaw_moment_slope
              << " N m/rad, roll " << flapping.roll_moment_slope << " N m/rad\n";
  }
  return 0;
}

// -------------------------------------------------------------------------------------------------- drive

int commandDrive(const Arguments& arguments) {
  const Airframe airframe = loadFromArguments(arguments);
  if (!airframe.drive.present) {
    throw std::runtime_error("the airframe has no flapping drive");
  }
  const double from = arguments.number("from", 1.0);
  const double to = arguments.number("to", airframe.drive.params.speed.max_frequency);
  const double step = std::max(arguments.number("step", 1.0), 0.1);
  const double speed = arguments.number("speed", airframe.launch.launch_speed);
  const double pitch = degToRad(arguments.number("pitch-deg", radToDeg(airframe.launch.start_pitch_up)));
  const double elevator = degToRad(arguments.number("elevator-deg", radToDeg(airframe.controller.pitch.trim_deflection)));
  const double settle = arguments.number("settle", 2.0);
  const double average = arguments.number("average", 2.0);
  const std::string path = arguments.text("out", "frequency_sweep.csv");
  std::ofstream csv = openCsv(path);
  csv << "frequency_command_hz,frequency_hz,lift_N,thrust_N,motor_torque_mean_Nm,motor_torque_rms_Nm,"
         "motor_torque_peak_Nm,current_rms_A,mechanical_power_W,electrical_power_W,pushrod_force_peak_N\n";
  std::cout << "body on a mount at " << speed << " m/s, " << radToDeg(pitch) << " deg nose up, elevator "
            << radToDeg(elevator) << " deg\n";
  std::cout << " f cmd  f [Hz]  lift [N]  thrust [N]  torque mean/rms/peak [mN m]  I rms [A]  P mech [W]  P el [W]  "
               "pushrod [N]\n";
  std::cout << std::fixed;
  for (double frequency = from; frequency <= to + 1e-9; frequency += step) {
    FlightSimConfig config;
    config.fixed_base = true;
    Airframe quiet = airframe;
    quiet.logs = LogSettings{};
    FlightSim sim(quiet, config);
    sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::fromRpy(0.0, -pitch, 0.0) * quiet.flight_frame.conjugate(),
                     Vec3{speed, 0.0, 0.0});
    PilotCommand command;
    command.frequency = frequency;
    command.direct = true;
    command.elevator = elevator;
    sim.run(command, settle);
    sim.clearWingbeats();
    sim.run(command, average);
    const std::vector<WingbeatRecord>& beats = sim.wingbeats();
    if (beats.empty()) {
      continue;
    }
    WingbeatRecord mean;
    double rms_squared = 0.0;
    double current_rms_squared = 0.0;
    double pushrod = 0.0;
    double peak = 0.0;
    double period = 0.0;
    for (const WingbeatRecord& beat : beats) {
      mean.frequency += beat.frequency * beat.period;
      mean.lift += beat.lift * beat.period;
      mean.thrust += beat.thrust * beat.period;
      mean.motor_torque_mean += beat.motor_torque_mean * beat.period;
      rms_squared += beat.motor_torque_rms * beat.motor_torque_rms * beat.period;
      mean.mechanical_power_mean += beat.mechanical_power_mean * beat.period;
      mean.electrical_power_mean += beat.electrical_power_mean * beat.period;
      peak = std::max(peak, beat.motor_torque_peak);
      period += beat.period;
    }
    (void)current_rms_squared;
    (void)pushrod;
    const WingbeatDriveSummary& last = sim.drive().drive().lastWingbeat();
    const double f = mean.frequency / period;
    csv << frequency << ',' << f << ',' << mean.lift / period << ',' << mean.thrust / period << ','
        << mean.motor_torque_mean / period << ',' << std::sqrt(rms_squared / period) << ',' << peak << ','
        << last.current_rms << ',' << mean.mechanical_power_mean / period << ',' << mean.electrical_power_mean / period
        << ',' << last.pushrod_force_peak << "\n";
    std::cout << std::setprecision(1) << std::setw(6) << frequency << std::setprecision(2) << std::setw(8) << f
              << std::setw(10) << mean.lift / period << std::setw(12) << mean.thrust / period << std::setprecision(1)
              << std::setw(11) << 1000.0 * mean.motor_torque_mean / period << " / " << std::setw(5)
              << 1000.0 * std::sqrt(rms_squared / period) << " / " << std::setw(5) << 1000.0 * peak
              << std::setprecision(2) << std::setw(10) << last.current_rms << std::setw(12)
              << mean.mechanical_power_mean / period << std::setw(10) << mean.electrical_power_mean / period
              << std::setprecision(0) << std::setw(10) << last.pushrod_force_peak << "\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

// ---------------------------------------------------------------------------------------------------- fly

int commandFly(const Arguments& arguments) {
  Airframe airframe = loadFromArguments(arguments);
  const double duration = arguments.number("duration", 30.0);
  const std::string out_dir = arguments.text("out-dir", ".");
  const auto window = [&](const std::string& name, double& value, double& from, double& to) {
    value = arguments.number(name + "-stick", 0.0);
    from = arguments.number(name + "-from", 1e9);
    to = arguments.number(name + "-to", 1e9);
  };
  double roll_stick = 0.0, roll_from = 0.0, roll_to = 0.0;
  double pitch_stick = 0.0, pitch_from = 0.0, pitch_to = 0.0;
  double climb_stick = 0.0, climb_from = 0.0, climb_to = 0.0;
  double yaw_stick = 0.0, yaw_from = 0.0, yaw_to = 0.0;
  double head_stick = 0.0, head_from = 0.0, head_to = 0.0;
  window("roll", roll_stick, roll_from, roll_to);
  window("pitch", pitch_stick, pitch_from, pitch_to);
  window("climb", climb_stick, climb_from, climb_to);
  window("yaw", yaw_stick, yaw_from, yaw_to);
  window("head", head_stick, head_from, head_to);
  const double height_step = arguments.number("height-step", 0.0);
  const double height_step_time = arguments.number("height-step-time", 1e9);
  const double manual_frequency = arguments.number("frequency", -1.0);
  const double motor_off_time = arguments.number("motor-off-time", 1e9);
  const bool write_files = !arguments.has("no-files");
  if (write_files) {
    airframe.logs.wingbeat_csv = out_dir + "/flight_wingbeats.csv";
    airframe.logs.drive_wingbeat_csv = out_dir + "/flight_drive_wingbeats.csv";
    airframe.logs.torque_trace_csv = arguments.has("trace") ? out_dir + "/flight_torque_trace.csv" : "";
  } else {
    airframe.logs = LogSettings{};
  }
  FlightSimConfig config;
  config.dt = arguments.number("dt", 0.001);
  FlightSim sim(airframe, config);
  sim.start();
  const double start_height = airframe.launch.start_position.z;

  std::ofstream history;
  if (write_files) {
    history = openCsv(out_dir + "/flight_history.csv");
    history << "time_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,roll_right_deg,pitch_up_deg,heading_deg,airspeed_mps,"
               "angle_of_attack_deg,lift_N,thrust_N,frequency_setpoint_hz,crank_speed_hz,elevator_command_deg,"
               "roll_command_deg,rudder_command_deg,mean_flap_deg,motor_torque_Nm,motor_current_A,electrical_power_W,"
               "battery_V,state_of_charge,pushrod_force_N,height_setpoint_m,sideslip_deg,wind_x,wind_y,wind_z\n";
  }
  const long steps = static_cast<long>(std::llround(duration / config.dt));
  const long log_every = std::max(1L, static_cast<long>(std::llround(0.01 / config.dt)));
  // Linkage loads at every step (strength and fatigue checks, tools/linkage_loads.py).
  const double linkage_from = arguments.number("linkage-log", -1.0);
  std::ofstream linkage_log;
  std::size_t linkage_wings = 0;
  if (write_files && linkage_from >= 0.0) {
    linkage_log = openCsv(out_dir + "/flight_linkage.csv");
    linkage_wings = airframe.drive.joints.size();
    linkage_log << "time_s,crank_deg,crank_speed_hz,crank_torque_Nm,motor_torque_Nm,current_A";
    for (std::size_t i = 0; i < linkage_wings; ++i) {
      const std::string w = "w" + std::to_string(i) + "_";
      linkage_log << ',' << w << "angle_deg," << w << "demand_deg," << w << "pushrod_torque_Nm," << w
                  << "pushrod_force_N," << w << "lever_arm_mm," << w << "spring_torque_Nm";
    }
    linkage_log << "\n";
  }
  double tail_time = 0.0;
  double sums[8] = {0, 0, 0, 0, 0, 0, 0, 0};
  double roll_peak = 0.0;
  double held_height = start_height;
  bool height_step_done = false;
  bool crashed = false;
  const double summary_window = arguments.number("summary-window", 5.0);
  for (long k = 0; k < steps; ++k) {
    const double time = sim.time();
    if (!height_step_done && time >= height_step_time) {
      held_height += height_step;
      height_step_done = true;
    }
    const auto in = [&](double from, double to) { return time >= from && time < to; };
    PilotCommand command;
    command.height_hold = manual_frequency < 0.0 && time < motor_off_time;
    command.frequency = time < motor_off_time ? std::max(manual_frequency, 0.0) : 0.0;
    command.height_setpoint = held_height;
    command.roll_stick = in(roll_from, roll_to) ? roll_stick : 0.0;
    command.pitch_stick = in(pitch_from, pitch_to) ? pitch_stick : 0.0;
    command.climb_stick = in(climb_from, climb_to) ? climb_stick : 0.0;
    command.yaw_stick = in(yaw_from, yaw_to) ? yaw_stick : 0.0;
    command.head_stick = in(head_from, head_to) ? head_stick : 0.0;
    const FlightSample& sample = sim.step(command);
    if (command.height_hold) {
      held_height = sample.drive.height_setpoint;
    }
    if (linkage_log.is_open() && sample.time >= linkage_from) {
      const DriveSample& drive = sample.drive.sample;
      const double crank_deg = radToDeg(drive.crank_angle - kTwoPi * std::floor(drive.crank_angle / kTwoPi));
      linkage_log << sample.time << ',' << crank_deg << ',' << drive.crank_speed / kTwoPi << ',' << drive.crank_torque
                  << ',' << drive.motor_torque << ',' << drive.current;
      for (std::size_t i = 0; i < linkage_wings; ++i) {
        const auto at = [i](const std::vector<double>& values) { return i < values.size() ? values[i] : 0.0; };
        linkage_log << ',' << radToDeg(at(drive.wing_angle)) << ',' << radToDeg(at(drive.wing_demand)) << ','
                    << at(drive.pushrod_torque) << ',' << at(drive.pushrod_axial) << ',' << 1000.0 * at(drive.lever_arm)
                    << ',' << at(drive.spring_torque);
      }
      linkage_log << "\n";
    }
    if (write_files && k % log_every == 0) {
      const Attitude& attitude = sample.aero.attitude;
      const DriveSample& drive = sample.drive.sample;
      history << sample.time << ',' << sample.body.position.x << ',' << sample.body.position.y << ','
              << sample.body.position.z << ',' << sample.body.linear_velocity.x << ',' << sample.body.linear_velocity.y
              << ',' << sample.body.linear_velocity.z << ',' << radToDeg(attitude.roll_right) << ','
              << radToDeg(attitude.pitch_up) << ',' << radToDeg(attitude.heading) << ',' << sample.aero.forces.airspeed
              << ',' << radToDeg(sample.aero.angle_of_attack) << ',' << sample.aero.forces.lift << ','
              << sample.aero.forces.thrust << ',' << sample.drive.frequency_setpoint << ','
              << drive.crank_speed / kTwoPi << ',' << radToDeg(sample.control.pitch.command) << ','
              << radToDeg(sample.control.roll.command) << ',' << radToDeg(sample.control.yaw.command) << ','
              << radToDeg(sample.aero.mean_flap_angle) << ',' << drive.motor_torque << ',' << drive.current << ','
              << drive.electrical_power << ',' << drive.battery_voltage << ',' << drive.state_of_charge << ','
              << drive.pushrod_force << ',' << command.height_setpoint << ',' << radToDeg(sample.aero.sideslip) << ','
              << sample.aero.air_velocity.x << ',' << sample.aero.air_velocity.y << ',' << sample.aero.air_velocity.z
              << "\n";
    }
    if (time >= duration - summary_window) {
      tail_time += config.dt;
      sums[0] += (sample.body.position.z - command.height_setpoint) * config.dt;
      sums[1] += sample.aero.attitude.pitch_up * config.dt;
      sums[2] += sample.aero.attitude.roll_right * config.dt;
      sums[3] += sample.aero.forces.airspeed * config.dt;
      sums[4] += sample.drive.sample.crank_speed / kTwoPi * config.dt;
      sums[5] += sample.drive.sample.electrical_power * config.dt;
      sums[6] += sample.drive.sample.current * sample.drive.sample.current * config.dt;
      sums[7] = std::max(sums[7], sample.drive.sample.pushrod_force);
      roll_peak = std::max(roll_peak, std::fabs(sample.aero.attitude.roll_right));
    }
    if (sample.body.position.z < 0.0 || !isFinite(sample.body.position)) {
      crashed = true;
      std::cout << "flight ended at t = " << time << " s: "
                << (sample.body.position.z < 0.0 ? "ground" : "not finite") << "\n";
      break;
    }
  }
  std::cout << std::fixed << std::setprecision(3);
  if (tail_time > 0.0) {
    std::cout << "mean over the last " << tail_time << " s:\n"
              << "  height_error_m = " << sums[0] / tail_time << "\n"
              << "  pitch_up_deg = " << radToDeg(sums[1] / tail_time) << "\n"
              << "  roll_right_deg = " << radToDeg(sums[2] / tail_time) << "\n"
              << "  roll_peak_deg = " << radToDeg(roll_peak) << "\n"
              << "  airspeed_mps = " << sums[3] / tail_time << "\n"
              << "  flap_frequency_hz = " << sums[4] / tail_time << "\n"
              << "  electrical_power_W = " << sums[5] / tail_time << "\n"
              << "  motor_current_rms_A = " << std::sqrt(sums[6] / tail_time) << "\n"
              << "  pushrod_force_peak_N = " << sums[7] << "\n"
              << "  state_of_charge = " << sim.drive().drive().stateOfCharge() << "\n";
  }
  std::cout << "wingbeats logged: " << sim.wingbeats().size() << (crashed ? " (crashed)" : "") << "\n";
  if (write_files) {
    std::cout << "written: " << out_dir << "/flight_history.csv, flight_wingbeats.csv, flight_drive_wingbeats.csv\n";
  }
  return crashed ? 2 : 0;
}

// ------------------------------------------------------------------------------------------------- timing

int commandTiming(const Arguments& arguments) {
  Airframe airframe = loadFromArguments(arguments);
  airframe.logs = LogSettings{};
  const double duration = arguments.number("duration", 5.0);
  FlightSim sim(airframe);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = airframe.launch.start_position.z;
  const auto begin = std::chrono::steady_clock::now();
  sim.run(command, duration);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  std::cout << std::fixed << std::setprecision(3) << "simulated " << duration << " s in " << seconds
            << " s of computing: " << duration / seconds << " x real time (whole simulation, 1 ms step)\n";
  if (airframe.aero.wake.enabled) {
    std::cout << "vortex segments in the wake: " << sim.aero().wake().segmentCount() << "\n";
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    if (argc < 2 || std::string(argv[1]) == "--help" || std::string(argv[1]) == "help") {
      std::cout << kUsage;
      return argc < 2 ? 1 : 0;
    }
    const Arguments arguments = parseArguments(argc, argv);
    if (arguments.command == "info") {
      return commandInfo(arguments);
    }
    if (arguments.command == "export-bird2") {
      return commandExportBird2(arguments);
    }
    if (arguments.command == "mechanism") {
      return commandMechanism(arguments);
    }
    if (arguments.command == "prescribed") {
      return commandPrescribed(arguments);
    }
    if (arguments.command == "trim") {
      return commandTrim(arguments);
    }
    if (arguments.command == "stability") {
      return commandStability(arguments);
    }
    if (arguments.command == "drive") {
      return commandDrive(arguments);
    }
    if (arguments.command == "fly") {
      return commandFly(arguments);
    }
    if (arguments.command == "timing") {
      return commandTiming(arguments);
    }
    std::cerr << "unknown command: " << arguments.command << "\n" << kUsage;
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << "\n";
    return 1;
  }
}
