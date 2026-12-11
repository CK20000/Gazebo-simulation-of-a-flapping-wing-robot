// Command-line front end of the ornithopter physics library (no ROS, no Gazebo).
//
//   ornithopter_cli params                         parameter tables and model summary
//   ornithopter_cli stability   [--speed --pitch-deg --frequency --elevator-deg --at-trim]
//   ornithopter_cli table       [--speed --pitch-deg --elevator-deg --amplitude --out]   default: cruise condition
//   ornithopter_cli equilibrium [--pitch-deg --amplitude --out]
//   ornithopter_cli trim        [--from --to --step --max-frequency --amplitude --out]   level flight over speed
//   ornithopter_cli drive       [--speed --pitch-deg --from --to --step --self-propelled --out --trace-frequency --trace-out]
//   ornithopter_cli fly         [--duration --out-dir --roll-stick --pitch-stick --climb-stick --height-step
//                                --motor-off-time ...]
//   ornithopter_cli calibrate   [--evaluations --out]
//   ornithopter_cli maneuver    [--settle --duration --head-deg --out]   turns with tail, head and both
//
// Every command also takes --body-com-x <m> (centre of mass of the fuselage link, for battery-position studies).
// Any parameter can be overridden with name=value (see `params`); tail controller parameters take
// the prefix pitch. or roll. (for example pitch.kp=1.0).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <locale>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "ornithopter/flight_sim.hpp"

namespace {

using namespace ornithopter;

struct Arguments {
  std::string command;
  std::map<std::string, std::string> options;
  std::vector<std::string> assignments;

  bool has(const std::string& name) const { return options.count(name) > 0; }
  double number(const std::string& name, double fallback) const {
    const auto found = options.find(name);
    return found == options.end() ? fallback : parseDouble(found->second);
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
    if (token.rfind("--", 0) == 0) {
      const std::string name = token.substr(2);
      // A flag is an option without a value (the next token is another option, an assignment or the end).
      const bool has_value = index + 1 < argc && std::string(argv[index + 1]).rfind("--", 0) != 0 &&
                             std::string(argv[index + 1]).find('=') == std::string::npos;
      if (has_value) {
        arguments.options[name] = argv[++index];
      } else {
        arguments.options[name] = "true";
      }
    } else if (token.find('=') != std::string::npos) {
      arguments.assignments.push_back(token);
    } else {
      throw std::invalid_argument("unexpected argument: " + token);
    }
  }
  return arguments;
}

struct Configs {
  AeroConfig aero{};
  FlappingConfig flapping{};
  TailAxisConfig pitch{makePitchConfig()};
  TailAxisConfig roll{makeRollConfig()};
};

Configs buildConfigs(const Arguments& arguments) {
  Configs configs;
  ParamBinder aero_binder;
  ParamBinder flapping_binder;
  ParamBinder pitch_binder;
  ParamBinder roll_binder;
  describeAeroParams(configs.aero, aero_binder);
  describeFlappingParams(configs.flapping, flapping_binder);
  describeTailAxisParams(configs.pitch, pitch_binder);
  describeTailAxisParams(configs.roll, roll_binder);

  MapParamSource aero_source;
  MapParamSource flapping_source;
  MapParamSource pitch_source;
  MapParamSource roll_source;
  for (const std::string& assignment : arguments.assignments) {
    const std::string name = assignment.substr(0, assignment.find('='));
    if (name.rfind("pitch.", 0) == 0 && pitch_binder.knows(name.substr(6))) {
      pitch_source.setFromAssignment(assignment.substr(6));
    } else if (name.rfind("roll.", 0) == 0 && roll_binder.knows(name.substr(5))) {
      roll_source.setFromAssignment(assignment.substr(5));
    } else if (aero_binder.knows(name)) {
      aero_source.setFromAssignment(assignment);
    } else if (flapping_binder.knows(name)) {
      flapping_source.setFromAssignment(assignment);
    } else {
      throw std::invalid_argument("unknown parameter: " + name);
    }
  }
  aero_binder.load(aero_source);
  flapping_binder.load(flapping_source);
  pitch_binder.load(pitch_source);
  roll_binder.load(roll_source);
  // Battery position study: not a plugin parameter, because a simulator reads the centre of mass from model.sdf.
  if (arguments.has("body-com-x")) {
    configs.aero.aero.body_com_x = arguments.number("body-com-x", configs.aero.aero.body_com_x);
  }
  return configs;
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

PrescribedCondition conditionFrom(const Arguments& arguments, double default_speed, double default_pitch_deg) {
  PrescribedCondition condition;
  condition.speed = arguments.number("speed", default_speed);
  condition.pitch_up = degToRad(arguments.number("pitch-deg", default_pitch_deg));
  condition.elevator = degToRad(arguments.number("elevator-deg", 0.0));
  condition.amplitude = arguments.number("amplitude", kBird2FlapAmplitude);
  condition.steps_per_cycle = static_cast<int>(arguments.number("steps-per-cycle", 400));
  return condition;
}

/// Elevator (trailing edge up positive) that zeroes the mean pitching moment for a condition.
double trimElevator(const AeroConfig& config, PrescribedCondition condition, double limit = 0.35) {
  const auto moment = [&](double elevator) {
    condition.elevator = elevator;
    return averagePrescribedFlapping(config, condition).pitch_moment_nose_up;
  };
  double low = -limit;
  double high = limit;
  double moment_low = moment(low);
  double moment_high = moment(high);
  if (moment_low * moment_high > 0.0) {
    return std::fabs(moment_low) < std::fabs(moment_high) ? low : high;  // no trim inside the limits
  }
  for (int iteration = 0; iteration < 18; ++iteration) {
    const double middle = 0.5 * (low + high);
    const double moment_middle = moment(middle);
    if (moment_low * moment_middle <= 0.0) {
      high = middle;
      moment_high = moment_middle;
    } else {
      low = middle;
      moment_low = moment_middle;
    }
  }
  return 0.5 * (low + high);
}

// ------------------------------------------------------------------------------------------------- params

void printVec(std::ostream& out, const std::string& name, const Vec3& value) {
  out << name << " = " << formatDouble(value.x) << " " << formatDouble(value.y) << " " << formatDouble(value.z)
      << "\n";
}

int commandParams(Configs& configs) {
  ParamBinder aero_binder;
  ParamBinder flapping_binder;
  ParamBinder pitch_binder;
  ParamBinder roll_binder;
  describeAeroParams(configs.aero, aero_binder);
  describeFlappingParams(configs.flapping, flapping_binder);
  describeTailAxisParams(configs.pitch, pitch_binder);
  describeTailAxisParams(configs.roll, roll_binder);

  std::ostream& out = std::cout;
  out << "[aero]\n";
  aero_binder.dump(out);
  out << "[flapping]\n";
  flapping_binder.dump(out);
  out << "[pitch]\n";
  pitch_binder.dump(out);
  out << "[roll]\n";
  roll_binder.dump(out);

  const Bird2Model model = makeBird2Model(configs.aero.aero);
  out << "[model]\n";
  out << "total_mass = " << formatDouble(model.totalMass()) << "\n";
  out << "body_link = " << model.body_link << "\n";
  out << "body_mass = " << formatDouble(model.body.mass) << "\n";
  printVec(out, "body_com", model.body.com);
  out << "body_inertia = " << formatDouble(model.body.inertia(0, 0)) << " " << formatDouble(model.body.inertia(1, 1))
      << " " << formatDouble(model.body.inertia(2, 2)) << " " << formatDouble(model.body.inertia(0, 1)) << " "
      << formatDouble(model.body.inertia(0, 2)) << " " << formatDouble(model.body.inertia(1, 2)) << "\n";
  printVec(out, "centre_of_mass", model.centreOfMass());
  out << "wing_area = " << formatDouble(model.wingArea()) << "\n";
  out << "wing_span = " << formatDouble(model.wingSpan()) << "\n";
  out << "wing_aspect_ratio = " << formatDouble(model.wingAspectRatio()) << "\n";
  out << "mean_aerodynamic_chord = " << formatDouble(model.meanAerodynamicChord()) << "\n";
  out << "keel_side_area = " << formatDouble(model.keel.sideArea()) << "\n";
  out << "keel_head_area = " << formatDouble(model.keel.headArea()) << "\n";
  out << "tail_area = "
      << formatDouble(model.surfaces[kLeftTail].geometry.area() + model.surfaces[kRightTail].geometry.area()) << "\n";
  for (std::size_t i = 0; i < kSurfaceCount; ++i) {
    const HingeDefinition& hinge = model.hinges[i];
    const RigidBodyProperties& link = model.surface_bodies[i];
    const std::string prefix = "hinge." + hinge.joint_name + ".";
    out << prefix << "link = " << hinge.link_name << "\n";
    printVec(out, prefix + "position", hinge.rest_pose.position);
    printVec(out, prefix + "axis", hinge.joint_axis);
    out << prefix << "up_sign = " << formatDouble(hinge.up_sign) << "\n";
    out << prefix << "lower = " << formatDouble(hinge.lower_limit) << "\n";
    out << prefix << "upper = " << formatDouble(hinge.upper_limit) << "\n";
    out << prefix << "effort = " << formatDouble(hinge.effort_limit) << "\n";
    out << prefix << "velocity = " << formatDouble(hinge.velocity_limit) << "\n";
    out << prefix << "damping = " << formatDouble(hinge.damping) << "\n";
    out << prefix << "mass = " << formatDouble(link.mass) << "\n";
    printVec(out, prefix + "com", link.com);
    out << prefix << "surface_area = " << formatDouble(model.surfaces[i].geometry.area()) << "\n";
  }

  const FlappingLogic flapping(configs.flapping);
  const CrankRockerGeometry& geometry = flapping.drive().mechanism().geometry();
  out << "[mechanism]\n";
  out << "crank_radius = " << formatDouble(geometry.crank_radius) << "\n";
  out << "coupler_length = " << formatDouble(geometry.coupler_length) << "\n";
  out << "rocker_length = " << formatDouble(geometry.rocker_length) << "\n";
  out << "ground_length = " << formatDouble(geometry.ground_length) << "\n";
  out << "amplitude = " << formatDouble(flapping.drive().mechanism().amplitude()) << "\n";
  out << "min_transmission_angle_deg = " << formatDouble(radToDeg(flapping.drive().mechanism().minTransmissionAngle()))
      << "\n";
  out << "reflected_inertia = " << formatDouble(flapping.drive().reflectedInertia()) << "\n";
  return 0;
}

// --------------------------------------------------------------------------------------------- stability

int commandStability(const Configs& configs, const Arguments& arguments) {
  // Default: the cruise condition (launch speed and trim attitude).
  const double speed = arguments.number("speed", configs.aero.launch_speed);
  const double pitch = degToRad(arguments.number("pitch-deg", radToDeg(configs.pitch.trim_setpoint)));
  const StaticStability stability = staticStability(configs.aero, speed, pitch);
  std::cout << std::fixed << std::setprecision(5);
  std::cout << "speed_mps = " << speed << "\n";
  std::cout << "pitch_deg = " << radToDeg(pitch) << "\n";
  std::cout << "lift_slope_N_per_rad = " << stability.lift_slope << "\n";
  std::cout << "moment_slope_nose_up_Nm_per_rad = " << stability.moment_slope_nose_up << "\n";
  std::cout << "centre_of_mass_x_m = " << stability.centre_of_mass_x << "\n";
  std::cout << "neutral_point_x_m = " << stability.neutral_point_x << "\n";
  std::cout << "static_margin_fraction_of_mac = " << stability.static_margin << "\n";

  // Lateral: the fuselage plate as a fin, the dihedral of the wings, and what a steerable head adds.
  const LateralStability lateral = lateralStability(configs.aero, speed, pitch);
  std::cout << "side_area_m2 = " << lateral.side_area << "\n";
  std::cout << "head_area_m2 = " << lateral.head_area << "\n";
  std::cout << "side_area_centre_x_m = " << lateral.side_area_centre_x << "\n";
  std::cout << "side_force_slope_N_per_rad = " << lateral.side_force_slope << "\n";
  std::cout << "yaw_moment_slope_Nm_per_rad = " << lateral.yaw_moment_slope
            << (lateral.yaw_moment_slope > 0.0 ? "   (nose turns into the slip: stable)" : "   (nose turns away: unstable)")
            << "\n";
  std::cout << "roll_moment_slope_Nm_per_rad = " << lateral.roll_moment_slope << "\n";
  std::cout << "yaw_moment_per_head_yaw_Nm_per_rad = " << lateral.yaw_moment_per_head << "\n";

  // The same sideslip derivatives with the wings flapping: at a given frequency, or at the level-flight
  // trim of this speed (--at-trim).
  PrescribedCondition flapping;
  flapping.speed = speed;
  flapping.pitch_up = pitch;
  flapping.frequency = arguments.number("frequency", 0.0);
  flapping.elevator = degToRad(arguments.number("elevator-deg", 0.0));
  flapping.amplitude = arguments.number("amplitude", configs.flapping.flap_amplitude);
  if (arguments.has("at-trim")) {
    LevelTrimOptions options;
    options.amplitude = flapping.amplitude;
    options.frequency_max = configs.flapping.drive.speed.max_frequency;
    options.pitch_guess = configs.pitch.trim_setpoint;
    options.frequency_guess = configs.flapping.height.trim_frequency;
    const LevelTrim trim = levelFlightTrim(configs.aero, speed, options);
    std::cout << "level_trim_found = " << (trim.found ? 1 : 0) << "\n";
    std::cout << "level_trim_pitch_deg = " << radToDeg(trim.pitch_up) << "\n";
    std::cout << "level_trim_frequency_hz = " << trim.frequency << "\n";
    std::cout << "level_trim_elevator_deg = " << radToDeg(trim.elevator) << "\n";
    std::cout << "level_trim_aero_power_W = " << trim.averages.aero_power << "\n";
    flapping.pitch_up = trim.pitch_up;
    flapping.frequency = trim.frequency;
    flapping.elevator = trim.elevator;
  }
  if (flapping.frequency > 0.0) {
    const LateralStability beating = lateralStabilityFlapping(configs.aero, flapping);
    std::cout << "flapping_frequency_hz = " << flapping.frequency << "\n";
    std::cout << "flapping_side_force_slope_N_per_rad = " << beating.side_force_slope << "\n";
    std::cout << "flapping_yaw_moment_slope_Nm_per_rad = " << beating.yaw_moment_slope
              << (beating.yaw_moment_slope > 0.0 ? "   (stable)" : "   (unstable)") << "\n";
    std::cout << "flapping_roll_moment_slope_Nm_per_rad = " << beating.roll_moment_slope << "\n";
  }
  return 0;
}

// ------------------------------------------------------------------------------------- lift table (Step 3)

void writeLiftRowHeader(std::ostream& csv, bool with_speed) {
  csv << "frequency_hz,";
  if (with_speed) {
    csv << "self_propelled_speed_mps,";
  }
  csv << "model_lift_N,legacy_table_lift_N,difference_N,difference_percent_of_legacy,difference_percent_of_weight,"
         "model_thrust_N,wing_lift_N,wing_thrust_N,lift_min_N,lift_max_N,aero_power_W,hinge_moment_peak_Nm\n";
}

void writeLiftRow(std::ostream& csv, double frequency, double speed, bool with_speed, const FlapAverages& averages) {
  const double legacy = legacyLiftAt(frequency);
  const double difference = averages.lift - legacy;
  const double weight = kBird2TotalMass * kGravity;
  csv << frequency << ',';
  if (with_speed) {
    csv << speed << ',';
  }
  csv << averages.lift << ',' << legacy << ',' << difference << ',' << (legacy > 0.0 ? 100.0 * difference / legacy : 0.0)
      << ',' << 100.0 * difference / weight << ',' << averages.thrust << ',' << averages.wing_lift << ','
      << averages.wing_thrust << ',' << averages.lift_min << ',' << averages.lift_max << ',' << averages.aero_power
      << ',' << averages.hinge_moment_peak << "\n";
}

int commandTable(const Configs& configs, const Arguments& arguments) {
  // Default: the cruise condition - launch speed, trim attitude and trim elevator of level flight.
  PrescribedCondition condition =
      conditionFrom(arguments, configs.aero.launch_speed, radToDeg(configs.pitch.trim_setpoint));
  if (!arguments.has("elevator-deg")) {
    condition.elevator = configs.pitch.trim_deflection;
  }
  const std::string path = arguments.text("out", "lift_table_fixed_speed.csv");
  std::ofstream csv = openCsv(path);
  writeLiftRowHeader(csv, false);

  std::cout << "Cycle-averaged lift, wings flapping +/-" << condition.amplitude << " rad at " << condition.speed
            << " m/s, pitch " << radToDeg(condition.pitch_up) << " deg, elevator " << radToDeg(condition.elevator)
            << " deg\n";
  std::cout << " f[Hz]  model[N]  old table[N]  difference[N]  thrust[N]\n";
  std::cout << std::fixed << std::setprecision(4);
  for (int frequency = 1; frequency <= 8; ++frequency) {
    condition.frequency = frequency;
    const FlapAverages averages = averagePrescribedFlapping(configs.aero, condition);
    writeLiftRow(csv, frequency, condition.speed, false, averages);
    std::cout << std::setw(5) << frequency << std::setw(11) << averages.lift << std::setw(13)
              << kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)] << std::setw(15)
              << averages.lift - kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)] << std::setw(11)
              << averages.thrust << "\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

struct EquilibriumPoint {
  double speed{0.0};
  FlapAverages averages{};
  bool found{false};
};

EquilibriumPoint equilibriumAt(const AeroConfig& config, PrescribedCondition condition, double frequency) {
  EquilibriumPoint point;
  condition.frequency = frequency;
  const double speed = selfPropelledSpeed(config, condition);
  if (speed > 0.0) {
    condition.speed = speed;
    point.speed = speed;
    point.averages = averagePrescribedFlapping(config, condition);
    point.found = true;
  }
  return point;
}

int commandEquilibrium(const Configs& configs, const Arguments& arguments) {
  PrescribedCondition condition =
      conditionFrom(arguments, configs.aero.launch_speed, radToDeg(configs.pitch.trim_setpoint));
  if (!arguments.has("elevator-deg")) {
    condition.elevator = configs.pitch.trim_deflection;  // elevator of level flight at the cruise speed
  }
  const std::string path = arguments.text("out", "lift_table_self_propelled.csv");
  std::ofstream csv = openCsv(path);
  writeLiftRowHeader(csv, true);

  std::cout << "Cycle-averaged lift at the self-propelled speed (mean thrust = drag), pitch "
            << radToDeg(condition.pitch_up) << " deg, elevator " << radToDeg(condition.elevator) << " deg\n";
  std::cout << " f[Hz]  speed[m/s]  model[N]  old table[N]  difference[N]\n";
  std::cout << std::fixed << std::setprecision(4);
  for (int frequency = 1; frequency <= 8; ++frequency) {
    const EquilibriumPoint point = equilibriumAt(configs.aero, condition, frequency);
    writeLiftRow(csv, frequency, point.speed, true, point.averages);
    std::cout << std::setw(5) << frequency << std::setw(12) << point.speed << std::setw(10) << point.averages.lift
              << std::setw(13) << kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)] << std::setw(15)
              << point.averages.lift - kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)]
              << (point.found ? "" : "   (no self-propelled speed: thrust never exceeds drag)") << "\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

// --------------------------------------------------------------- level-flight trim over speed (power curve)

int commandTrim(const Configs& configs, const Arguments& arguments) {
  const double from = arguments.number("from", 5.0);
  const double to = arguments.number("to", 12.0);
  const double step = std::max(arguments.number("step", 1.0), 0.05);
  const std::string path = arguments.text("out", "level_flight_trim.csv");

  LevelTrimOptions options;
  options.amplitude = arguments.number("amplitude", configs.flapping.flap_amplitude);
  options.frequency_max = arguments.number("max-frequency", configs.flapping.drive.speed.max_frequency);
  options.pitch_guess = configs.pitch.trim_setpoint;
  options.frequency_guess = configs.flapping.height.trim_frequency;
  options.steps_per_cycle = static_cast<int>(arguments.number("steps-per-cycle", 200));

  std::ofstream csv = openCsv(path);
  csv << "speed_mps,found,pitch_deg,frequency_hz,elevator_deg,lift_N,net_thrust_N,pitch_moment_Nm,aero_power_W,"
         "hinge_moment_peak_Nm,lift_min_N,lift_max_N,strouhal,yaw_moment_slope_Nm_per_rad,"
         "roll_moment_slope_Nm_per_rad,limit\n";

  const Bird2Model model = makeBird2Model(configs.aero.aero);
  const double weight = model.totalMass() * kGravity;
  // Peak-to-peak travel of the wing tip, for the Strouhal number f * A / V.
  const double tip_travel = 2.0 * std::sin(options.amplitude) * 0.5 * model.wingSpan();

  std::cout << "Steady level flight (lift = weight " << formatDouble(weight) << " N, thrust = drag, no pitching moment), "
            << "flapping +/-" << options.amplitude << " rad, up to " << options.frequency_max << " Hz\n";
  std::cout << " V[m/s]  pitch[deg]  f[Hz]  elevator[deg]  aero power[W]  St    yaw slope  roll slope  result\n";
  std::cout << "                                                               [N m/rad of sideslip]\n";
  std::cout << std::fixed;

  std::vector<double> speeds;
  for (double speed = from; speed <= to + 1e-9; speed += step) {
    speeds.push_back(speed);
  }
  const auto solve = [&](double speed, const LevelTrim* neighbour) {
    LevelTrimOptions local = options;
    if (neighbour != nullptr) {  // neighbouring speeds have neighbouring trims
      local.pitch_guess = neighbour->pitch_up;
      local.frequency_guess = neighbour->frequency;
      local.elevator_guess = neighbour->elevator;
    }
    return levelFlightTrim(configs.aero, speed, local);
  };
  // First pass upwards, each speed continued from the last trim found; then the speeds that failed
  // are tried again from the trim of the neighbour above and of the neighbour below.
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
  for (std::size_t i = 1; i < speeds.size(); ++i) {
    if (!trims[i].found && trims[i - 1].found) {
      const LevelTrim retry = solve(speeds[i], &trims[i - 1]);
      if (retry.found) {
        trims[i] = retry;
      }
    }
  }

  double best_power = 1e300;
  double best_power_speed = 0.0;
  double slowest = -1.0;
  double fastest = -1.0;
  for (std::size_t i = 0; i < speeds.size(); ++i) {
    const double speed = speeds[i];
    const LevelTrim& trim = trims[i];
    std::string limit;
    if (!trim.found) {
      if (trim.frequency_limited && trim.thrust_error < 0.0) {
        limit = "thrust";
      } else if (trim.pitch_limited && trim.lift_error < 0.0) {
        limit = "lift";
      } else if (trim.elevator_limited) {
        limit = "elevator";
      } else {
        limit = "no convergence";
      }
    }
    const double strouhal = speed > 0.0 ? trim.frequency * tip_travel / speed : 0.0;
    // Sideslip derivatives of the flapping bird at this point (positive yaw slope = weathercock stable).
    LateralStability lateral;
    if (trim.found) {
      PrescribedCondition condition;
      condition.speed = speed;
      condition.pitch_up = trim.pitch_up;
      condition.frequency = trim.frequency;
      condition.elevator = trim.elevator;
      condition.amplitude = options.amplitude;
      condition.steps_per_cycle = options.steps_per_cycle;
      condition.settle_cycles = options.settle_cycles;
      condition.average_cycles = options.average_cycles;
      lateral = lateralStabilityFlapping(configs.aero, condition);
    }
    csv << speed << ',' << (trim.found ? 1 : 0) << ',' << radToDeg(trim.pitch_up) << ',' << trim.frequency << ','
        << radToDeg(trim.elevator) << ',' << trim.averages.lift << ',' << trim.averages.thrust << ','
        << trim.averages.pitch_moment_nose_up << ',' << trim.averages.aero_power << ','
        << trim.averages.hinge_moment_peak << ',' << trim.averages.lift_min << ',' << trim.averages.lift_max << ','
        << strouhal << ',' << lateral.yaw_moment_slope << ',' << lateral.roll_moment_slope << ',' << limit << "\n";

    std::cout << std::setprecision(2) << std::setw(7) << speed << std::setw(12) << radToDeg(trim.pitch_up)
              << std::setw(7) << trim.frequency << std::setw(15) << radToDeg(trim.elevator) << std::setw(15)
              << trim.averages.aero_power << std::setw(6) << strouhal << std::setprecision(3) << std::setw(11)
              << lateral.yaw_moment_slope << std::setw(12) << lateral.roll_moment_slope << std::setprecision(2)
              << "   ";
    if (trim.found) {
      std::cout << "level flight\n";
      if (trim.averages.aero_power < best_power) {
        best_power = trim.averages.aero_power;
        best_power_speed = speed;
      }
      slowest = slowest < 0.0 ? speed : slowest;
      fastest = speed;
    } else {
      std::cout << "none (" << limit << "): lift " << std::showpos << trim.lift_error << " N, thrust "
                << trim.thrust_error << " N" << std::noshowpos << "\n";
    }
  }
  if (slowest > 0.0) {
    std::cout << "level flight found from " << slowest << " to " << fastest << " m/s; least aerodynamic power "
              << best_power << " W at " << best_power_speed << " m/s\n";
  } else {
    std::cout << "no level flight in this speed range\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

// ------------------------------------------------------------------ frequency sweep with the drive (Step 7)

int commandDrive(const Configs& configs, const Arguments& arguments) {
  const double from = arguments.number("from", 1.0);
  const double to = arguments.number("to", configs.flapping.drive.speed.max_frequency);
  const double step = std::max(arguments.number("step", 1.0), 0.05);
  const double fixed_speed = arguments.number("speed", configs.aero.launch_speed);
  const double pitch = degToRad(arguments.number("pitch-deg", radToDeg(configs.pitch.trim_setpoint)));
  const bool self_propelled = arguments.has("self-propelled");
  const double trace_frequency = arguments.number("trace-frequency", -1.0);
  const std::string trace_path = arguments.text("trace-out", "torque_trace.csv");
  const std::string path = arguments.text("out", "frequency_sweep.csv");

  PrescribedCondition glide;
  glide.frequency = 0.0;
  glide.speed = fixed_speed;
  glide.pitch_up = pitch;
  const double elevator = arguments.has("elevator-deg")    ? degToRad(arguments.number("elevator-deg", 0.0))
                          : arguments.has("glide-trim")     ? trimElevator(configs.aero, glide)
                                                            : configs.pitch.trim_deflection;

  std::ofstream csv = openCsv(path);
  csv << "commanded_frequency_hz,measured_frequency_hz,speed_mps,pitch_deg,lift_N,thrust_N,wing_lift_N,wing_thrust_N,"
         "motor_torque_mean_Nm,motor_torque_rms_Nm,motor_torque_peak_Nm,crank_torque_mean_Nm,mechanical_power_W,"
         "electrical_power_W,wingbeats_averaged\n";

  std::cout << "Frequency sweep with motor and crank (body on a wind-tunnel mount), pitch " << radToDeg(pitch)
            << " deg\n";
  std::cout << " f cmd  f meas  speed   lift[N]  thrust[N]  motor torque mean/rms/peak [mN m]  P elec[W]\n";
  std::cout << std::fixed << std::setprecision(3);
  for (double frequency = from; frequency <= to + 1e-9; frequency += step) {
    double speed = fixed_speed;
    if (self_propelled) {
      PrescribedCondition condition = glide;
      condition.frequency = frequency;
      condition.elevator = elevator;
      const double found = selfPropelledSpeed(configs.aero, condition);
      if (found > 0.0) {
        speed = found;
      }
    }

    FlightSimConfig sim_config;
    sim_config.aero = configs.aero;
    sim_config.aero.wingbeat_csv.clear();
    sim_config.flapping = configs.flapping;
    sim_config.flapping.ground_cutoff = false;
    sim_config.flapping.torque_trace_csv.clear();
    sim_config.flapping.drive_wingbeat_csv.clear();
    if (trace_frequency > 0.0 && std::fabs(frequency - trace_frequency) < 0.5 * step) {
      sim_config.flapping.torque_trace_csv = trace_path;
      sim_config.flapping.torque_trace_decimation = 1;
    }
    sim_config.pitch = configs.pitch;
    sim_config.roll = configs.roll;
    sim_config.fixed_base = true;
    sim_config.dt = arguments.number("dt", 0.001);

    FlightSim sim(sim_config);
    sim.setBodyState(Vec3{0.0, 0.0, 10.0}, Quat::fromRpy(0.0, -pitch, 0.0), Vec3{speed, 0.0, 0.0});
    PilotCommand command;
    command.frequency = frequency;
    command.tail_direct = true;
    command.elevator = elevator;

    const double period = 1.0 / std::max(frequency, 0.2);
    sim.run(command, 2.5 + 3.0 * period);  // spin-up
    sim.clearWingbeats();
    sim.run(command, std::max(2.0, 8.0 * period));

    const std::vector<WingbeatRecord>& beats = sim.wingbeats();
    WingbeatRecord mean;
    for (const WingbeatRecord& beat : beats) {
      mean.frequency += beat.frequency;
      mean.lift += beat.lift;
      mean.thrust += beat.thrust;
      mean.wing_lift += beat.wing_lift;
      mean.wing_thrust += beat.wing_thrust;
      mean.motor_torque_mean += beat.motor_torque_mean;
      mean.motor_torque_rms += beat.motor_torque_rms;
      mean.motor_torque_peak = std::max(mean.motor_torque_peak, beat.motor_torque_peak);
      mean.crank_torque_mean += beat.crank_torque_mean;
      mean.mechanical_power_mean += beat.mechanical_power_mean;
      mean.electrical_power_mean += beat.electrical_power_mean;
    }
    const double count = beats.empty() ? 1.0 : static_cast<double>(beats.size());
    csv << frequency << ',' << mean.frequency / count << ',' << speed << ',' << radToDeg(pitch) << ','
        << mean.lift / count << ',' << mean.thrust / count << ',' << mean.wing_lift / count << ','
        << mean.wing_thrust / count << ',' << mean.motor_torque_mean / count << ',' << mean.motor_torque_rms / count
        << ',' << mean.motor_torque_peak << ',' << mean.crank_torque_mean / count << ','
        << mean.mechanical_power_mean / count << ',' << mean.electrical_power_mean / count << ',' << beats.size()
        << "\n";
    std::cout << std::setw(6) << frequency << std::setw(8) << mean.frequency / count << std::setw(7) << speed
              << std::setw(10) << mean.lift / count << std::setw(11) << mean.thrust / count << std::setw(14)
              << 1000.0 * mean.motor_torque_mean / count << std::setw(9) << 1000.0 * mean.motor_torque_rms / count
              << std::setw(9) << 1000.0 * mean.motor_torque_peak << std::setw(13)
              << mean.electrical_power_mean / count << "\n";
  }
  std::cout << "written: " << path << "\n";
  if (trace_frequency > 0.0) {
    std::cout << "written: " << trace_path << "\n";
  }
  return 0;
}

// ------------------------------------------------------------------------------------------- free flight

int commandFly(const Configs& configs, const Arguments& arguments) {
  const double duration = arguments.number("duration", 30.0);
  const std::string out_dir = arguments.text("out-dir", ".");
  const double roll_stick = arguments.number("roll-stick", 0.0);
  const double roll_from = arguments.number("roll-from", 1e9);
  const double roll_to = arguments.number("roll-to", 1e9);
  const double pitch_stick = arguments.number("pitch-stick", 0.0);
  const double pitch_from = arguments.number("pitch-from", 1e9);
  const double pitch_to = arguments.number("pitch-to", 1e9);
  // The pitch stick as the flapping controller hears it: climb (+) and descent (-) while the height is held.
  const double climb_stick = arguments.number("climb-stick", 0.0);
  const double climb_from = arguments.number("climb-from", 1e9);
  const double climb_to = arguments.number("climb-to", 1e9);
  const double height_step = arguments.number("height-step", 0.0);
  const double height_step_time = arguments.number("height-step-time", 1e9);
  const double manual_frequency = arguments.number("frequency", -1.0);
  const double motor_off_time = arguments.number("motor-off-time", 1e9);  // from then on: frequency 0, a glide
  const double head_stick = arguments.number("head-stick", 0.0);
  const double head_from = arguments.number("head-from", 1e9);
  const double head_to = arguments.number("head-to", 1e9);

  FlightSimConfig sim_config;
  sim_config.aero = configs.aero;
  sim_config.aero.wingbeat_csv = out_dir + "/flight_wingbeats.csv";
  sim_config.flapping = configs.flapping;
  sim_config.flapping.torque_trace_csv = out_dir + "/flight_torque_trace.csv";
  sim_config.flapping.drive_wingbeat_csv = out_dir + "/flight_drive_wingbeats.csv";
  sim_config.pitch = configs.pitch;
  sim_config.roll = configs.roll;
  sim_config.dt = arguments.number("dt", 0.001);

  FlightSim sim(sim_config);
  sim.start();
  const double start_height = configs.aero.start_position.z;

  const std::string history_path = out_dir + "/flight_history.csv";
  std::ofstream history = openCsv(history_path);
  history << "time_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,roll_right_deg,pitch_up_deg,heading_deg,airspeed_mps,"
             "angle_of_attack_deg,lift_N,thrust_N,frequency_setpoint_hz,crank_speed_hz,elevator_command_deg,"
             "differential_command_deg,left_wing_deg,right_wing_deg,left_tail_deg,right_tail_deg,motor_torque_Nm,"
             "motor_current_A,electrical_power_W,height_setpoint_m,sideslip_deg,head_deg,left_wing_twist_deg,"
             "left_wing_camber_percent\n";

  const long steps = static_cast<long>(std::llround(duration / sim_config.dt));
  const long log_every = std::max(1L, static_cast<long>(std::llround(0.01 / sim_config.dt)));
  double tail_sum_time = 0.0;
  double sum_height_error = 0.0;
  double sum_pitch = 0.0;
  double sum_roll = 0.0;
  double sum_speed = 0.0;
  double sum_frequency = 0.0;
  double sum_power = 0.0;
  bool crashed = false;
  double held_height = start_height;  // the height the controller holds: start, step, moved by the climb stick
  bool height_step_done = false;
  for (long k = 0; k < steps; ++k) {
    const double time = sim.time();
    if (!height_step_done && time >= height_step_time) {
      held_height += height_step;
      height_step_done = true;
    }
    PilotCommand command;
    command.height_hold = manual_frequency < 0.0 && time < motor_off_time;
    command.frequency = time < motor_off_time ? std::max(manual_frequency, 0.0) : 0.0;
    command.height_setpoint = held_height;
    command.roll_stick = (time >= roll_from && time < roll_to) ? roll_stick : 0.0;
    command.pitch_stick = (time >= pitch_from && time < pitch_to) ? pitch_stick : 0.0;
    command.climb_stick = (time >= climb_from && time < climb_to) ? climb_stick : 0.0;
    command.head_stick = (time >= head_from && time < head_to) ? head_stick : 0.0;
    const FlightSample& sample = sim.step(command);
    if (command.height_hold) {
      held_height = sample.flapping.height_setpoint;  // unchanged unless the climb stick moved it
    }

    if (k % log_every == 0) {
      const Attitude& attitude = sample.aero.attitude;
      history << sample.time << ',' << sample.body.position.x << ',' << sample.body.position.y << ','
              << sample.body.position.z << ',' << sample.body.linear_velocity.x << ','
              << sample.body.linear_velocity.y << ',' << sample.body.linear_velocity.z << ','
              << radToDeg(attitude.roll_right) << ',' << radToDeg(attitude.pitch_up) << ','
              << radToDeg(attitude.heading) << ',' << sample.aero.forces.airspeed << ','
              << radToDeg(sample.aero.angle_of_attack) << ',' << sample.aero.forces.lift << ','
              << sample.aero.forces.thrust << ',' << sample.flapping.frequency_setpoint << ','
              << sample.flapping.sample.crank_speed / kTwoPi << ',' << radToDeg(sample.pitch.deflection_command)
              << ',' << radToDeg(sample.roll.deflection_command) << ',' << radToDeg(sample.up_angle[kLeftWing]) << ','
              << radToDeg(sample.up_angle[kRightWing]) << ',' << radToDeg(sample.up_angle[kLeftTail]) << ','
              << radToDeg(sample.up_angle[kRightTail]) << ',' << sample.flapping.sample.motor_torque << ','
              << sample.flapping.sample.current << ',' << sample.flapping.sample.electrical_power << ','
              << command.height_setpoint << ',' << radToDeg(sample.aero.sideslip) << ','
              << radToDeg(sample.aero.head_deflection) << ',' << radToDeg(sample.aero.wing_twist[0]) << ','
              << 100.0 * sample.aero.wing_camber[0] << "\n";
    }
    if (time >= duration - 5.0) {
      tail_sum_time += sim_config.dt;
      sum_height_error += (sample.body.position.z - command.height_setpoint) * sim_config.dt;
      sum_pitch += sample.aero.attitude.pitch_up * sim_config.dt;
      sum_roll += sample.aero.attitude.roll_right * sim_config.dt;
      sum_speed += sample.aero.forces.airspeed * sim_config.dt;
      sum_frequency += sample.flapping.sample.crank_speed / kTwoPi * sim_config.dt;
      sum_power += sample.flapping.sample.electrical_power * sim_config.dt;
    }
    if (sample.body.position.z < 0.0 || !isFinite(sample.body.position)) {
      crashed = true;
      std::cout << "flight ended at t = " << time << " s: " << (sample.body.position.z < 0.0 ? "ground" : "not finite")
                << "\n";
      break;
    }
  }

  std::cout << std::fixed << std::setprecision(3);
  if (tail_sum_time > 0.0) {
    std::cout << "mean over the last " << tail_sum_time << " s:\n";
    std::cout << "  height_error_m = " << sum_height_error / tail_sum_time << "\n";
    std::cout << "  pitch_up_deg = " << radToDeg(sum_pitch / tail_sum_time) << "\n";
    std::cout << "  roll_right_deg = " << radToDeg(sum_roll / tail_sum_time) << "\n";
    std::cout << "  airspeed_mps = " << sum_speed / tail_sum_time << "\n";
    std::cout << "  flap_frequency_hz = " << sum_frequency / tail_sum_time << "\n";
    std::cout << "  electrical_power_W = " << sum_power / tail_sum_time << "\n";
  }
  std::cout << "wingbeats logged: " << sim.wingbeats().size() << "\n";
  std::cout << "written: " << history_path << "\n";
  std::cout << "written: " << sim_config.aero.wingbeat_csv << "\n";
  std::cout << "written: " << sim_config.flapping.torque_trace_csv << "\n";
  std::cout << "written: " << sim_config.flapping.drive_wingbeat_csv << "\n";
  return crashed ? 2 : 0;
}

// ------------------------------------------------------------------------------------------- calibration

/// Minimises `objective` with the Nelder-Mead simplex method.
std::vector<double> nelderMead(const std::function<double(const std::vector<double>&)>& objective,
                               std::vector<double> start, const std::vector<double>& steps, int max_evaluations,
                               double* best_value) {
  const std::size_t n = start.size();
  std::vector<std::vector<double>> simplex(n + 1, start);
  std::vector<double> values(n + 1, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    simplex[i + 1][i] += steps[i];
  }
  int evaluations = 0;
  for (std::size_t i = 0; i <= n; ++i) {
    values[i] = objective(simplex[i]);
    ++evaluations;
  }
  const auto order = [&]() {
    std::vector<std::size_t> indices(n + 1);
    for (std::size_t i = 0; i <= n; ++i) {
      indices[i] = i;
    }
    std::sort(indices.begin(), indices.end(), [&](std::size_t a, std::size_t b) { return values[a] < values[b]; });
    std::vector<std::vector<double>> sorted_simplex(n + 1);
    std::vector<double> sorted_values(n + 1);
    for (std::size_t i = 0; i <= n; ++i) {
      sorted_simplex[i] = simplex[indices[i]];
      sorted_values[i] = values[indices[i]];
    }
    simplex = sorted_simplex;
    values = sorted_values;
  };
  const auto combine = [&](const std::vector<double>& centre, const std::vector<double>& point, double factor) {
    std::vector<double> result(n);
    for (std::size_t i = 0; i < n; ++i) {
      result[i] = centre[i] + factor * (point[i] - centre[i]);
    }
    return result;
  };

  while (evaluations < max_evaluations) {
    order();
    std::vector<double> centre(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
      for (std::size_t j = 0; j < n; ++j) {
        centre[j] += simplex[i][j] / static_cast<double>(n);
      }
    }
    const std::vector<double> reflected = combine(centre, simplex[n], -1.0);
    const double reflected_value = objective(reflected);
    ++evaluations;
    if (reflected_value < values[0]) {
      const std::vector<double> expanded = combine(centre, simplex[n], -2.0);
      const double expanded_value = objective(expanded);
      ++evaluations;
      if (expanded_value < reflected_value) {
        simplex[n] = expanded;
        values[n] = expanded_value;
      } else {
        simplex[n] = reflected;
        values[n] = reflected_value;
      }
    } else if (reflected_value < values[n - 1]) {
      simplex[n] = reflected;
      values[n] = reflected_value;
    } else {
      const std::vector<double> contracted = combine(centre, simplex[n], 0.5);
      const double contracted_value = objective(contracted);
      ++evaluations;
      if (contracted_value < values[n]) {
        simplex[n] = contracted;
        values[n] = contracted_value;
      } else {
        for (std::size_t i = 1; i <= n; ++i) {
          simplex[i] = combine(simplex[0], simplex[i], 0.5);
          values[i] = objective(simplex[i]);
          ++evaluations;
        }
      }
    }
  }
  order();
  if (best_value != nullptr) {
    *best_value = values[0];
  }
  return simplex[0];
}

int commandCalibrate(const Configs& configs, const Arguments& arguments) {
  const int max_evaluations = static_cast<int>(arguments.number("evaluations", 120));
  const std::string path = arguments.text("out", "calibration.csv");

  // Free parameters and their plausible ranges:
  //   body pitch attitude [deg], passive twist gain [s], parasitic drag area of the fuselage [m^2]
  const std::array<double, 3> lower = {2.0, 0.0, 0.001};
  const std::array<double, 3> upper = {14.0, 0.10, 0.030};

  const auto configure = [&](const std::vector<double>& x, AeroConfig& aero, PrescribedCondition& condition) {
    aero = configs.aero;
    aero.aero.wing_twist.rate_gain = clampValue(x[1], lower[1], upper[1]);
    aero.aero.body_drag.drag_area.x = clampValue(x[2], lower[2], upper[2]);
    condition = PrescribedCondition{};
    condition.amplitude = arguments.number("amplitude", kBird2FlapAmplitude);
    condition.pitch_up = degToRad(clampValue(x[0], lower[0], upper[0]));
    condition.steps_per_cycle = 200;
    condition.settle_cycles = 1;
    condition.average_cycles = 1;
    PrescribedCondition glide = condition;
    glide.frequency = 0.0;
    glide.speed = 8.0;
    condition.elevator = trimElevator(aero, glide);
  };

  const auto objective = [&](const std::vector<double>& x) {
    AeroConfig aero;
    PrescribedCondition condition;
    configure(x, aero, condition);
    double cost = 0.0;
    for (int frequency = 1; frequency <= 8; ++frequency) {
      const EquilibriumPoint point = equilibriumAt(aero, condition, frequency);
      const double error = point.averages.lift - kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)];
      cost += error * error;
    }
    // Soft walls keep the search inside the plausible ranges.
    for (std::size_t i = 0; i < 3; ++i) {
      const double range = upper[i] - lower[i];
      const double outside = std::max(0.0, lower[i] - x[i]) + std::max(0.0, x[i] - upper[i]);
      cost += 1e4 * (outside / range) * (outside / range);
    }
    return cost;
  };

  const std::vector<double> start = {radToDeg(configs.pitch.trim_setpoint), configs.aero.aero.wing_twist.rate_gain,
                                     configs.aero.aero.body_drag.drag_area.x};
  const std::vector<double> steps = {2.0, 0.01, 0.002};
  double best_cost = 0.0;
  const std::vector<double> best = nelderMead(objective, start, steps, max_evaluations, &best_cost);

  AeroConfig aero;
  PrescribedCondition condition;
  configure(best, aero, condition);
  std::cout << std::fixed << std::setprecision(5);
  std::cout << "fitted to the old lift table at the self-propelled speed (least squares, 1-8 Hz):\n";
  std::cout << "  pitch_deg = " << radToDeg(condition.pitch_up) << "\n";
  std::cout << "  wing_twist_rate_gain = " << aero.aero.wing_twist.rate_gain << "\n";
  std::cout << "  body_drag_area_x = " << aero.aero.body_drag.drag_area.x << "\n";
  std::cout << "  elevator_deg = " << radToDeg(condition.elevator) << "\n";
  std::cout << "  rms_error_N = " << std::sqrt(best_cost / 8.0) << "\n";

  std::ofstream csv = openCsv(path);
  writeLiftRowHeader(csv, true);
  condition.steps_per_cycle = 400;
  condition.settle_cycles = 2;
  condition.average_cycles = 2;
  for (int frequency = 1; frequency <= 8; ++frequency) {
    const EquilibriumPoint point = equilibriumAt(aero, condition, frequency);
    writeLiftRow(csv, frequency, point.speed, true, point.averages);
    std::cout << "  f = " << frequency << " Hz: speed " << point.speed << " m/s, lift " << point.averages.lift
              << " N, old table " << kLegacyLiftTable[static_cast<std::size_t>(frequency - 1)] << " N\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

// ------------------------------------------------------------------------------- turning: tail and head

struct TurnResult {
  double heading_rate{0.0};  ///< mean rate of turn, positive = to the right [rad/s]
  double roll{0.0};          ///< mean bank, right wing down positive [rad]
  double sideslip{0.0};      ///< mean sideslip, positive = moving to the left [rad]
  double height_change{0.0}; ///< [m]
  bool finite{true};
};

TurnResult flyTurn(const Configs& configs, double head_max_deflection, double roll_stick, double head_stick,
                   double settle, double duration) {
  FlightSimConfig sim_config;
  sim_config.aero = configs.aero;
  sim_config.aero.wingbeat_csv.clear();
  sim_config.aero.aero.keel.head_max_deflection = head_max_deflection;
  sim_config.aero.start_position = Vec3{0.0, 0.0, 40.0};
  sim_config.flapping = configs.flapping;
  sim_config.flapping.torque_trace_csv.clear();
  sim_config.flapping.drive_wingbeat_csv.clear();
  sim_config.pitch = configs.pitch;
  sim_config.roll = configs.roll;

  FlightSim sim(sim_config);
  sim.start();
  PilotCommand command;
  command.height_hold = true;
  command.height_setpoint = 40.0;
  sim.run(command, settle);

  command.roll_stick = roll_stick;
  command.head_stick = head_stick;
  TurnResult result;
  const double start_height = sim.state().position.z;
  double previous_heading = attitudeFromOrientation(sim.state().orientation).heading;
  double heading_change = 0.0;
  const long steps = static_cast<long>(std::llround(duration / sim_config.dt));
  for (long k = 0; k < steps; ++k) {
    const FlightSample& sample = sim.step(command);
    heading_change += wrapPi(sample.aero.attitude.heading - previous_heading);
    previous_heading = sample.aero.attitude.heading;
    result.roll += sample.aero.attitude.roll_right;
    result.sideslip += sample.aero.sideslip;
    result.finite = result.finite && isFinite(sample.body.position);
  }
  result.heading_rate = -heading_change / duration;  // heading is positive to the left
  result.roll /= static_cast<double>(steps);
  result.sideslip /= static_cast<double>(steps);
  result.height_change = sim.state().position.z - start_height;
  return result;
}

int commandManeuver(const Configs& configs, const Arguments& arguments) {
  const double settle = arguments.number("settle", 15.0);
  const double duration = arguments.number("duration", 12.0);
  const double head = degToRad(arguments.number("head-deg", 20.0));
  const std::string path = arguments.text("out", "maneuver.csv");

  struct Case {
    const char* name;
    double head_max;
    double roll_stick;
    double head_stick;
  };
  // Stick +1 = to the right.  With a movable head the roll stick also turns the head (head_roll_mix).
  const Case cases[] = {
      {"tail only (head fixed as built)", 0.0, 1.0, 0.0},
      {"head only (wings held level)", head, 0.0, 1.0},
      {"tail and head together", head, 1.0, 0.0},
  };

  std::ofstream csv = openCsv(path);
  csv << "case,head_max_deg,roll_stick,head_stick,turn_rate_deg_per_s,mean_roll_deg,mean_sideslip_deg,height_change_m\n";
  std::cout << "Turns to the right after " << settle << " s of level flight, command held for " << duration << " s\n";
  std::cout << std::fixed << std::setprecision(2);
  for (const Case& entry : cases) {
    const TurnResult result = flyTurn(configs, entry.head_max, entry.roll_stick, entry.head_stick, settle, duration);
    csv << entry.name << ',' << radToDeg(entry.head_max) << ',' << entry.roll_stick << ',' << entry.head_stick << ','
        << radToDeg(result.heading_rate) << ',' << radToDeg(result.roll) << ',' << radToDeg(result.sideslip) << ','
        << result.height_change << "\n";
    std::cout << "  " << std::left << std::setw(36) << entry.name << std::right << " turn rate " << std::setw(7)
              << radToDeg(result.heading_rate) << " deg/s, bank " << std::setw(6) << radToDeg(result.roll)
              << " deg, sideslip " << std::setw(6) << radToDeg(result.sideslip) << " deg, height change "
              << std::setw(6) << result.height_change << " m" << (result.finite ? "" : "   (diverged)") << "\n";
  }
  std::cout << "written: " << path << "\n";
  return 0;
}

void printUsage() {
  std::cout << "usage: ornithopter_cli <params|stability|table|equilibrium|trim|drive|fly|calibrate|maneuver> [--option value] "
               "[name=value]\n";
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const Arguments arguments = parseArguments(argc, argv);
    Configs configs = buildConfigs(arguments);
    if (arguments.command == "params") {
      return commandParams(configs);
    }
    if (arguments.command == "stability") {
      return commandStability(configs, arguments);
    }
    if (arguments.command == "table") {
      return commandTable(configs, arguments);
    }
    if (arguments.command == "equilibrium") {
      return commandEquilibrium(configs, arguments);
    }
    if (arguments.command == "trim") {
      return commandTrim(configs, arguments);
    }
    if (arguments.command == "drive") {
      return commandDrive(configs, arguments);
    }
    if (arguments.command == "fly") {
      return commandFly(configs, arguments);
    }
    if (arguments.command == "calibrate") {
      return commandCalibrate(configs, arguments);
    }
    if (arguments.command == "maneuver") {
      return commandManeuver(configs, arguments);
    }
    printUsage();
    return 1;
  } catch (const std::exception& error) {
    std::cerr << "error: " << error.what() << "\n";
    printUsage();
    return 1;
  }
}
