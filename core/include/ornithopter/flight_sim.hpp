// The stand-alone stand-in for Gazebo: the multibody tree of an airframe driven by the same logic
// classes the Gazebo system calls, plus analysis helpers built on it.
//
//   FlightSim                    free flight (or wind-tunnel mount) with motor, mechanism, controllers
//   averagePrescribedFlapping()  wings moved kinematically (mechanism or sinusoid), body held on its
//                                path: cycle-averaged forces, moments and aerodynamic power
//   selfPropelledSpeed()         speed at which the cycle-averaged thrust balances the drag
//   levelFlightTrim()            attitude, frequency and elevator of steady level flight at one speed
//   staticStability()            neutral point and static margin in a glide
//   lateralStability...()        sideslip derivatives in the glide and while flapping
#pragma once

#include <vector>

#include "ornithopter/aero_logic.hpp"
#include "ornithopter/airframe.hpp"
#include "ornithopter/control_logic.hpp"
#include "ornithopter/drive_logic.hpp"
#include "ornithopter/multibody.hpp"

namespace ornithopter {

/// The airframe as a multibody tree (same link order).
TreeModel makeTreeModel(const Airframe& airframe);

struct FlightSimConfig {
  double dt{0.001};         ///< simulation step [s]
  bool fixed_base{false};   ///< true: the body is held at constant velocity (wind-tunnel mount)
};

/// What the pilot / panel commands.
struct PilotCommand {
  double frequency{0.0};          ///< manual flapping frequency [Hz]
  bool height_hold{false};
  double height_setpoint{0.0};    ///< [m]
  double pitch_stick{0.0};        ///< -1 .. +1 (attitude loop)
  double climb_stick{0.0};        ///< -1 .. +1, the pitch stick as the height controller hears it
  double roll_stick{0.0};         ///< -1 .. +1, +1 = right wing down
  double yaw_stick{0.0};          ///< -1 .. +1, +1 = nose left
  double head_stick{0.0};         ///< -1 .. +1, +1 = head to the right (only when the head can move)
  bool use_pitch_setpoint{false};
  double pitch_setpoint{0.0};     ///< [rad]
  bool use_roll_setpoint{false};
  double roll_setpoint{0.0};      ///< [rad]
  bool direct{false};             ///< true: no attitude feedback, the controls follow the three values below
  double elevator{0.0};           ///< [rad]
  double roll{0.0};               ///< [rad]
  double rudder{0.0};             ///< [rad]
};

struct FlightSample {
  double time{0.0};
  LinkState body{};
  AeroOutput aero{};
  DriveOutput drive{};
  ControlOutput control{};
};

class FlightSim {
 public:
  explicit FlightSim(const Airframe& airframe, const FlightSimConfig& config = FlightSimConfig());

  /// Places the body link (frame origin) and gives the whole bird one velocity; joints at zero.
  void setBodyState(const Vec3& position, const Quat& orientation, const Vec3& velocity);
  /// What the "start" command does: start pose of the airframe, then the launch assist.
  void start();

  const FlightSample& step(const PilotCommand& command);
  const FlightSample& run(const PilotCommand& command, double duration);

  double time() const { return time_; }
  const TreeState& state() const { return state_; }
  TreeState& mutableState() { return state_; }
  const TreeDynamics& dynamics() const { return dynamics_; }
  const FlightSample& sample() const { return sample_; }
  const Airframe& airframe() const { return airframe_; }
  AeroLogic& aero() { return aero_; }
  DriveLogic& drive() { return drive_; }
  const FlightSimConfig& config() const { return config_; }

  /// One record per wingbeat of the drive: lift, thrust and motor torque (what goes into the CSV).
  const std::vector<WingbeatRecord>& wingbeats() const { return wingbeats_; }
  void clearWingbeats() { wingbeats_.clear(); }

 private:
  Airframe airframe_;
  FlightSimConfig config_;
  AeroLogic aero_;
  DriveLogic drive_;
  ControlLogic control_;
  TreeDynamics dynamics_;
  TreeState state_;
  double time_{0.0};
  bool start_pending_{false};
  FlightSample sample_{};
  std::vector<WingbeatRecord> wingbeats_;
};

// ------------------------------------------------------------------------------------------ analysis

/// Body in steady straight flight, wings moved kinematically, control surfaces held.
struct PrescribedCondition {
  double frequency{4.0};           ///< [Hz]; 0 = wings held (glide)
  bool use_mechanism{true};        ///< wing motion from the drive's mechanism; false: a sinusoid
  double amplitude{0.35};          ///< sinusoid: half stroke [rad]
  double mid_stroke{0.0};          ///< sinusoid: middle of the stroke [rad]
  double glide_wing_angle{0.0};    ///< wing angle while not flapping [rad]
  double speed{8.0};               ///< along the flight path [m/s]
  double pitch_up{0.0};            ///< flight-frame attitude [rad]
  double flight_path_angle{0.0};   ///< climb angle of the velocity [rad]
  double sideslip{0.0};            ///< positive: moving towards the left through the air [rad]
  double elevator{0.0};            ///< pitch command into the mixer [rad]
  double roll{0.0};                ///< roll command into the mixer [rad]
  double rudder{0.0};              ///< yaw command into the mixer [rad]
  int settle_cycles{2};
  int average_cycles{2};
  int steps_per_cycle{400};
};

struct FlapAverages {
  double lift{0.0};                ///< total, normal to the flight path [N]
  double thrust{0.0};              ///< total, along the flight path [N]
  double wing_lift{0.0};
  double wing_thrust{0.0};
  double pitch_moment_nose_up{0.0};///< about the centre of mass [N m]
  double roll_moment_right{0.0};
  double yaw_moment_left{0.0};
  double side_force_left{0.0};
  double aero_power{0.0};          ///< mean power the driven wings deliver to the air [W]
  double inertial_power_peak{0.0}; ///< largest |power| to accelerate the wings (rigid wings) [W]
  double hinge_moment_peak{0.0};   ///< largest aerodynamic moment about one driven hinge [N m]
  double lift_min{0.0};
  double lift_max{0.0};
};

FlapAverages averagePrescribedFlapping(const Airframe& airframe, const PrescribedCondition& condition);

double selfPropelledSpeed(const Airframe& airframe, PrescribedCondition condition, double speed_min = 0.5,
                          double speed_max = 25.0);

struct LevelTrimOptions {
  bool use_mechanism{true};
  double amplitude{0.35};
  double mid_stroke{0.0};
  double frequency_min{0.5};
  double frequency_max{10.0};
  double pitch_min{-0.10};
  double pitch_max{0.28};
  double elevator_limit{0.35};
  double pitch_guess{0.10};
  double frequency_guess{6.5};
  double elevator_guess{0.0};
  int steps_per_cycle{200};
  int settle_cycles{1};
  int average_cycles{1};
  int max_iterations{14};
};

struct LevelTrim {
  bool found{false};
  double speed{0.0};
  double pitch_up{0.0};
  double frequency{0.0};
  double elevator{0.0};
  FlapAverages averages{};
  double lift_error{0.0};
  double thrust_error{0.0};
  double moment_error{0.0};
  bool frequency_limited{false};
  bool pitch_limited{false};
  bool elevator_limited{false};
  int evaluations{0};
};

LevelTrim levelFlightTrim(const Airframe& airframe, double speed, const LevelTrimOptions& options = LevelTrimOptions());

struct StaticStability {
  double lift_slope{0.0};
  double moment_slope_nose_up{0.0};
  double neutral_point_x{0.0};      ///< flight-frame x of the neutral point, from the body origin [m]
  double centre_of_mass_x{0.0};
  double static_margin{0.0};        ///< (x_cm - x_np) / mean wing chord, positive = stable
};

StaticStability staticStability(const Airframe& airframe, double speed, double pitch_up);

struct LateralStability {
  double side_force_slope{0.0};
  double yaw_moment_slope{0.0};     ///< positive = weathercock stable
  double roll_moment_slope{0.0};    ///< positive = dihedral effect
  double yaw_moment_per_head{0.0};
  double side_area{0.0};
  double side_area_centre_x{0.0};
  double centre_of_mass_x{0.0};
};

LateralStability lateralStability(const Airframe& airframe, double speed, double pitch_up);
LateralStability lateralStabilityFlapping(const Airframe& airframe, PrescribedCondition condition);

}  // namespace ornithopter
