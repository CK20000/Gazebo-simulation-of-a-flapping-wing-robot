// The Windows stand-in for Gazebo: the bird2 multibody model driven by the same plugin logic
// classes that the Gazebo wrappers call, plus analysis helpers built on it.
//
//   FlightSim                    free flight (or wind-tunnel mount) with motor, crank, controllers
//   averagePrescribedFlapping()  wings moved as the old controller did (angle = A sin(2 pi f t));
//                                cycle-averaged forces for the comparison with the old lift table
//   selfPropelledSpeed()         speed at which the cycle-averaged thrust balances the drag
//   levelFlightTrim()            attitude, frequency and elevator of steady level flight at one speed
//   staticStability()            neutral point and static margin in a glide
#pragma once

#include <array>
#include <vector>

#include "ornithopter/multibody.hpp"
#include "ornithopter/plugin_logic.hpp"

namespace ornithopter {

struct FlightSimConfig {
  AeroConfig aero{};
  FlappingConfig flapping{};
  TailAxisConfig pitch{makePitchConfig()};
  TailAxisConfig roll{makeRollConfig()};
  double dt{0.001};         ///< simulation step [s]
  bool fixed_base{false};   ///< true: the body is held at constant velocity (wind-tunnel mount)
};

/// What the pilot / GUI commands.
struct PilotCommand {
  double frequency{0.0};          ///< manual flapping frequency [Hz]
  bool height_hold{false};
  double height_setpoint{0.0};    ///< [m]
  double pitch_stick{0.0};        ///< -1 .. +1
  /// -1 .. +1, the pitch stick as the flapping controller hears it: with height hold, back (+) climbs
  /// and forward (-) descends.  In Gazebo both controllers listen to the same topic; here the two are
  /// separate so that a study can move the pitch axis alone.  The caller has to take
  /// FlightSample::flapping.height_setpoint over into height_setpoint after every step.
  double climb_stick{0.0};
  double roll_stick{0.0};         ///< -1 .. +1
  double head_stick{0.0};         ///< -1 .. +1, +1 = head to the right (only when the head can move)
  bool use_pitch_setpoint{false};
  double pitch_setpoint{0.0};     ///< [rad], nose up positive
  bool use_roll_setpoint{false};
  double roll_setpoint{0.0};      ///< [rad], right wing down positive
  bool tail_direct{false};        ///< true: no attitude feedback, tail held at the deflections below
  double elevator{0.0};           ///< both tail halves, trailing edge up positive [rad]
  double differential{0.0};       ///< right half up / left half down positive [rad]
};

struct FlightSample {
  double time{0.0};
  LinkState body{};
  std::array<double, kSurfaceCount> up_angle{};
  std::array<double, kSurfaceCount> up_rate{};
  AeroOutput aero{};
  FlappingOutput flapping{};
  TailAxisOutput pitch{};
  TailAxisOutput roll{};
};

class FlightSim {
 public:
  explicit FlightSim(const FlightSimConfig& config = FlightSimConfig());

  /// Places the body link (frame origin) and gives the whole bird one velocity; joints at zero.
  void setBodyState(const Vec3& position, const Quat& orientation, const Vec3& velocity);

  /// What the "start" command does: start pose from the aero configuration, then the launch assist.
  void start();

  /// Advances one step.
  const FlightSample& step(const PilotCommand& command);

  /// Advances `duration` seconds with a constant command.
  const FlightSample& run(const PilotCommand& command, double duration);

  double time() const { return time_; }
  const TreeState& state() const { return state_; }
  TreeState& mutableState() { return state_; }
  const TreeDynamics& dynamics() const { return dynamics_; }
  const FlightSample& sample() const { return sample_; }
  const FlightSimConfig& config() const { return config_; }
  AeroLogic& aero() { return aero_; }
  FlappingLogic& flapping() { return flapping_; }

  /// One record per wingbeat of the drive: lift, thrust and motor torque (what goes into the CSV).
  const std::vector<WingbeatRecord>& wingbeats() const { return wingbeats_; }
  void clearWingbeats() { wingbeats_.clear(); }

 private:
  FlightSimConfig config_;
  AeroLogic aero_;
  FlappingLogic flapping_;
  TailAxisLogic pitch_;
  TailAxisLogic roll_;
  TreeDynamics dynamics_;
  TreeState state_;
  double time_{0.0};
  bool start_pending_{false};
  FlightSample sample_{};
  std::vector<WingbeatRecord> wingbeats_;
};

// ------------------------------------------------------------------------------------------ analysis

/// Flight condition for prescribed flapping: body in steady straight flight, wings moved kinematically.
struct PrescribedCondition {
  double frequency{4.0};           ///< [Hz]; 0 = wings held at zero (glide)
  double amplitude{kBird2FlapAmplitude};  ///< [rad]
  double speed{4.0};               ///< flight speed along the flight path [m/s]
  double pitch_up{0.0};            ///< body attitude [rad]
  double flight_path_angle{0.0};   ///< climb angle of the velocity vector [rad]
  double sideslip{0.0};            ///< positive: the bird moves towards its left through the air [rad]
  double elevator{0.0};            ///< both tail halves, trailing edge up positive [rad]
  int settle_cycles{2};            ///< wingbeats discarded before averaging
  int average_cycles{2};           ///< wingbeats averaged
  int steps_per_cycle{400};
};

struct FlapAverages {
  double lift{0.0};                ///< total, normal to the flight path [N]
  double thrust{0.0};              ///< total, along the flight path (negative = net drag) [N]
  double wing_lift{0.0};
  double wing_thrust{0.0};
  double pitch_moment_nose_up{0.0}; ///< about the bird's centre of mass [N m]
  double roll_moment_right{0.0};   ///< about the centre of mass, right wing down positive [N m]
  double yaw_moment_left{0.0};     ///< about the centre of mass, nose to the left positive [N m]
  double side_force_left{0.0};     ///< along body y (left) [N]
  double aero_power{0.0};          ///< mean power the two wings deliver to the air [W]
  double hinge_moment_peak{0.0};   ///< largest aerodynamic moment about one wing hinge [N m]
  double lift_min{0.0};            ///< smallest and largest instantaneous total lift in the averaged cycles
  double lift_max{0.0};
};

/// Cycle-averaged aerodynamic forces for prescribed sinusoidal flapping (no motor, no body response).
FlapAverages averagePrescribedFlapping(const AeroConfig& config, const PrescribedCondition& condition);

/// Speed in [speed_min, speed_max] at which the cycle-averaged net thrust is zero with the body held
/// at the attitude of `condition` (highest such speed).  Returns a negative number when there is none.
double selfPropelledSpeed(const AeroConfig& config, PrescribedCondition condition, double speed_min = 0.5,
                          double speed_max = 25.0);

/// Steady level flight at one speed: body attitude, flapping frequency and elevator at which the
/// cycle-averaged lift carries the weight, the cycle-averaged thrust balances the drag and the
/// cycle-averaged pitching moment vanishes.  Wings flap as prescribed (no motor, no body response),
/// so this is the operating point a controller has to find, and a table of it over speed is the
/// power curve of the bird.
struct LevelTrimOptions {
  double amplitude{kBird2FlapAmplitude};  ///< [rad]
  double frequency_min{0.5};              ///< [Hz]
  double frequency_max{10.0};             ///< [Hz] (what the drive can deliver)
  double pitch_min{-0.10};                ///< [rad]
  double pitch_max{0.28};                 ///< [rad]
  double elevator_limit{0.35};            ///< [rad]
  double pitch_guess{0.10};               ///< start of the search [rad]
  double frequency_guess{6.5};            ///< [Hz]
  double elevator_guess{0.0};             ///< [rad]
  int steps_per_cycle{200};
  int settle_cycles{1};
  int average_cycles{1};
  int max_iterations{14};
};

struct LevelTrim {
  bool found{false};
  double speed{0.0};          ///< [m/s]
  double pitch_up{0.0};       ///< [rad]
  double frequency{0.0};      ///< [Hz]
  double elevator{0.0};       ///< trailing edge up positive [rad]
  FlapAverages averages{};    ///< at the returned point
  double lift_error{0.0};     ///< mean lift - weight at the returned point [N]
  double thrust_error{0.0};   ///< mean net thrust at the returned point [N] (negative: drag wins)
  double moment_error{0.0};   ///< mean pitching moment at the returned point, nose up positive [N m]
  bool frequency_limited{false};  ///< the search ended on frequency_max
  bool pitch_limited{false};      ///< the search ended on pitch_max
  bool elevator_limited{false};   ///< the search ended on the elevator limit
  int evaluations{0};
};

LevelTrim levelFlightTrim(const AeroConfig& config, double speed, const LevelTrimOptions& options = LevelTrimOptions());

struct StaticStability {
  double lift_slope{0.0};            ///< dL/dalpha [N/rad]
  double moment_slope_nose_up{0.0};  ///< dM/dalpha about the centre of mass, nose up positive [N m/rad]
  double neutral_point_x{0.0};       ///< body x of the neutral point [m]
  double centre_of_mass_x{0.0};      ///< body x of the centre of mass [m]
  double static_margin{0.0};         ///< (x_cm - x_np) / mean aerodynamic chord, positive = stable
};

/// Glide (wings at rest) stability derivatives by finite differences around `pitch_up`.
StaticStability staticStability(const AeroConfig& config, double speed, double pitch_up);

/// Lateral behaviour in a glide.  Sideslip is positive when the bird moves towards its left.
struct LateralStability {
  double side_force_slope{0.0};    ///< dY/dbeta, Y along body y (left) [N/rad]; negative = resists the slip
  double yaw_moment_slope{0.0};    ///< dN/dbeta about the centre of mass, nose-left positive [N m/rad];
                                   ///< positive = the nose turns into the slip (weathercock stable)
  double roll_moment_slope{0.0};   ///< dL/dbeta, right-wing-down positive [N m/rad]; positive = dihedral effect
  double yaw_moment_per_head{0.0}; ///< dN/d(head yaw), both nose-left positive [N m/rad]
  double side_area{0.0};           ///< side-view area of the fuselage plate [m^2]
  double head_area{0.0};           ///< part of it ahead of the head hinge [m^2]
  double side_area_centre_x{0.0};  ///< body x of the centroid of the side area [m]
  double centre_of_mass_x{0.0};    ///< [m]
};

LateralStability lateralStability(const AeroConfig& config, double speed, double pitch_up);

/// The sideslip derivatives of a flapping bird: cycle averages around `condition` (its sideslip is
/// ignored).  Thrust that grows with the angle of attack of a wing makes the windward wing of a
/// dihedral pair pull harder, so flapping usually lowers the weathercock stability of the glide.
/// Only the three slopes of the result are filled.
LateralStability lateralStabilityFlapping(const AeroConfig& config, PrescribedCondition condition);

}  // namespace ornithopter
