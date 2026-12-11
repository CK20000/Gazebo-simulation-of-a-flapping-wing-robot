// Everything the four simulator plugins do, without any simulator or ROS type.
//
//   AeroLogic      (lift_drag_plugin)     blade-element aerodynamics of wings and tail, body drag,
//                                         launch assist, flight telemetry, wingbeat averages + CSV
//   FlappingLogic  (flapping_controller)  motor + crank drive of the wings, height controller,
//                                         motor-torque logging
//   TailAxisLogic  (pitching_controller,  attitude controller for one axis and the tail servo
//                   rolling_controller)   component that belongs to it
//
// A plugin only (1) copies link/joint states into the *Input struct, (2) calls update() and
// (3) applies the wrenches / joint torques of the *Output struct.  The Windows test simulation
// (flight_sim.hpp) drives the very same classes.
#pragma once

#include <array>
#include <fstream>
#include <string>

#include "ornithopter/bird2.hpp"
#include "ornithopter/control.hpp"
#include "ornithopter/drive.hpp"
#include "ornithopter/link_state.hpp"
#include "ornithopter/params.hpp"
#include "ornithopter/wingbeat_log.hpp"

namespace ornithopter {

// ====================================================================================== aerodynamics

struct AeroConfig {
  Bird2AeroOptions aero{};
  double air_density{1.23};               ///< [kg/m^3] (value of the original plugin)
  Vec3 wind{};                            ///< steady wind, world axes [m/s]
  double acceleration_filter_time{0.004}; ///< low-pass on the link accelerations used for added mass [s]
  double head_roll_mix{1.0};              ///< part of the roll stick that also turns the head (when the head can move)

  Vec3 start_position{0.0, 0.0, 2.0};     ///< where the "start" command puts the bird [m]
  double start_pitch_up{0.098};           ///< attitude at the start [rad] (level-flight trim at the launch speed)
  double start_heading{0.0};              ///< [rad]
  double launch_speed{10.5};              ///< speed reached by the launch assist [m/s] (cruise speed)
  double launch_duration{1.0};            ///< [s] (long enough for the drive to reach its frequency)
  double launch_gain{15.0};               ///< velocity-error gain of the launch assist [1/s]
  double launch_max_acceleration{40.0};   ///< [m/s^2]

  double flap_zero_hysteresis{0.02};      ///< wingbeat detection: the flap angle must have been below -this [rad]
  double idle_cycle_time{1.0};            ///< averaging period used while the wings do not flap [s]
  std::string wingbeat_csv{};             ///< file for the per-wingbeat CSV; empty = no file
};

/// Binds every tunable of AeroConfig to its SDF / command-line name.
void describeAeroParams(AeroConfig& config, ParamBinder& binder);

struct AeroInput {
  double time{0.0};
  double dt{0.001};
  LinkState body{};
  std::array<LinkState, kSurfaceCount> surfaces{};
  bool start_requested{false};  ///< true for the one update in which the "start" command arrived
  double head_stick{0.0};       ///< head command -1 .. +1, +1 = head turned to the right (topic /bird2/head)
  double roll_stick{0.0};       ///< roll stick -1 .. +1 (topic /bird2/direction); mixed into the head command
};

struct AeroOutput {
  Wrench body{};                                 ///< force at the body link origin + torque about it, world axes
  std::array<Wrench, kSurfaceCount> surfaces{};  ///< same for every moving link (about its own origin)
  bool launch_active{false};
  Vec3 launch_acceleration{};                    ///< apply mass * this to every link while launch_active

  ForceSample forces{};                          ///< instantaneous lift, thrust, airspeed ...
  Vec3 total_force{};                            ///< all aerodynamic forces, world axes [N]
  Vec3 total_moment_body{};                      ///< their moment about the bird's centre of mass, body axes [N m]
  Vec3 velocity{};                               ///< body link velocity, world axes [m/s]
  Vec3 acceleration{};                           ///< filtered body link acceleration, world axes [m/s^2]
  double height{0.0};                            ///< body link z [m]
  Attitude attitude{};
  double angle_of_attack{0.0};                   ///< of the body x axis to the relative wind [rad]
  double downwash_angle{0.0};                    ///< wing downwash at the tail [rad]
  std::array<double, kSurfaceCount> up_angle{};  ///< flap / deflection angle of each surface, up positive [rad]
  std::array<double, kSurfaceCount> up_rate{};   ///< [rad/s]
  double sideslip{0.0};                          ///< positive = the bird moves towards its left through the air [rad]
  double head_deflection{0.0};                   ///< head yaw, positive = turned to the left [rad]
  std::array<double, 2> wing_twist{};            ///< aeroelastic tip twist of the left / right wing, nose up positive [rad]
  std::array<double, 2> wing_camber{};           ///< mean camber / chord of the left / right wing skin

  bool wingbeat_completed{false};                ///< a wingbeat (detected from the flap angle) ended in this update
  WingbeatRecord wingbeat{};
};

class AeroLogic {
 public:
  explicit AeroLogic(const AeroConfig& config = AeroConfig());

  AeroOutput update(const AeroInput& input);

  /// Forgets filters, averages and the launch assist (for a world reset).  The CSV file stays open.
  void reset();

  /// Pose of the body link for the "start" command.
  Pose startPose() const;

  /// Joins the motor torque of one wingbeat (reported by the flapping drive) with lift and thrust
  /// averaged over exactly that wingbeat; the row goes to the CSV file when one is open.
  WingbeatRecord recordDriveWingbeat(const WingbeatDriveSummary& summary);

  /// Opens the per-wingbeat CSV (also done by the constructor when config.wingbeat_csv is set).
  bool openWingbeatCsv(const std::string& path);

  const AeroConfig& config() const { return config_; }
  const Bird2Model& model() const { return model_; }

 private:
  struct MotionFilter {
    bool initialised{false};
    Vec3 previous_linear{};
    Vec3 previous_angular{};
    Vec3 linear_acceleration{};
    Vec3 angular_acceleration{};
  };
  void differentiate(const LinkState& link, double dt, MotionFilter& filter) const;

  AeroConfig config_;
  Bird2Model model_;
  Vec3 centre_of_mass_body_{};
  MotionFilter body_filter_{};
  std::array<MotionFilter, kSurfaceCount> surface_filters_{};
  std::array<SurfaceState, kSurfaceCount> surface_states_{};  // camber and twist of the compliant wings
  LowPassFilter head_servo_{};
  LowPassFilter wing_lift_coefficient_{};
  LowPassFilter flap_activity_{0.5};
  double launch_time_left_{0.0};
  bool flap_armed_{false};
  long wingbeat_index_{0};
  RunningAverage cycle_average_{};
  TimeWindowAverager window_{3.0};
  double last_drive_summary_time_{-1e9};
  WingbeatCsvWriter csv_{};
};

// ================================================================================== flapping drive

struct HeightControlParams {
  double kp{1.5};                ///< [Hz per m] of height error
  double ki{0.15};               ///< [Hz per m s]
  double kd{2.0};                ///< [Hz per m/s] of climb rate (damping)
  double correction_min{-5.0};   ///< bounds of the frequency correction [Hz]
  double correction_max{3.0};
  double integral_limit{3.0};    ///< bound of the integral part [Hz]
  double trim_frequency{7.8};    ///< frequency around which the controller works [Hz] (level flight at cruise speed)
  double rate_filter_time{0.15}; ///< low-pass on height and climb rate (wingbeat ripple) [s]
  /// Flying by sight: while the height is held, the pitch stick commands a climb rate.  The height to
  /// hold follows the bird as long as the stick is deflected; when it is let go the bird holds where it
  /// comes to rest.  (The stick alone cannot do it: it changes the attitude by a few degrees, the speed
  /// hold turns that into speed, and the height controller cancels the rest.  Climbing takes power.)
  double climb_rate_up{0.8};     ///< [m/s] climb at full back stick, about what full power gives; 0 = the stick does not move the height
  double climb_rate_down{0.8};   ///< [m/s] descent at full forward stick; 0 = no descent by stick
  double climb_feedforward{2.5}; ///< [Hz per m/s] flapping frequency that goes with a climb rate (in Gazebo 8.5 Hz
                                 ///< climbs 0.23 m/s and 10 Hz 0.72 m/s; level flight is 7.94 Hz)
  double climb_slew{1.5};        ///< [m/s^2] how fast the commanded climb rate follows the stick (pull and let go); 0 = at once
  double capture_lead_time{0.5}; ///< [s] command back at zero: height to hold = height now + climb rate x this
  double descent_floor{1.0};     ///< [m] a descent by stick levels out at this height (the commanded rate fades
                                 ///< over the last metre or so); 0 = the stick may fly the bird into the ground
};

struct FlappingConfig {
  FlapDriveParams drive{};
  double flap_amplitude{kBird2FlapAmplitude}; ///< half stroke of the wings [rad]
  double rocker_length{0.016};                ///< lever on the wing spar [m]
  double hinge_distance{0.03365};             ///< crank shaft to wing hinge [m]; with the lever and the
                                              ///< amplitude it fixes crank radius (5 mm) and pushrod length
  HeightControlParams height{};
  bool ground_cutoff{true};                   ///< stop the motor close to the ground (as the original did)
  double ground_cutoff_height{0.1};           ///< [m]
  bool hold_height_after_start{true};         ///< after "start" keep the start height until the pilot gives a frequency
  std::string torque_trace_csv{};             ///< motor torque inside each wingbeat; empty = no file
  int torque_trace_decimation{5};             ///< write every n-th simulation step
  std::string drive_wingbeat_csv{};           ///< one row of motor data per wingbeat; empty = no file
};

void describeFlappingParams(FlappingConfig& config, ParamBinder& binder);

struct FlappingInput {
  double time{0.0};
  double dt{0.001};
  double height{0.0};             ///< body link z [m]
  double vertical_speed{0.0};     ///< body link climb rate [m/s]
  WingState left{};
  WingState right{};
  double frequency_command{0.0};  ///< manual flapping frequency [Hz] (topic /bird2/frequency)
  bool height_hold{false};        ///< true: the height controller sets the frequency
  double height_setpoint{0.0};    ///< [m]
  double climb_stick{0.0};        ///< pitch stick -1 .. +1 (topic /bird2/position): with height hold,
                                  ///< back (+) climbs and forward (-) descends; ignored without it
};

struct FlappingOutput {
  double left_up_torque{0.0};     ///< torque for the left wing joint, tip-up positive [N m]
  double right_up_torque{0.0};    ///< torque for the right wing joint, tip-up positive [N m]
  double frequency_setpoint{0.0}; ///< frequency asked of the drive [Hz]
  /// Height the controller holds [m]: the input, or - moved by the stick - the height of the bird.
  /// Whoever keeps the setpoint has to take this value over for the next step (FlappingCommandState::
  /// onHeightMoved does it for the plugins), or the bird returns to the old height when the stick is let go.
  double height_setpoint{0.0};
  double climb_rate_command{0.0}; ///< [m/s] climb rate the stick commands in this step (0 = stick centred)
  bool motor_enabled{false};
  DriveSample sample{};
  bool wingbeat_completed{false};
  WingbeatDriveSummary wingbeat{};
};

class FlappingLogic {
 public:
  explicit FlappingLogic(const FlappingConfig& config = FlappingConfig());

  FlappingOutput update(const FlappingInput& input);
  void reset();

  const FlappingConfig& config() const { return config_; }
  const FlapDrive& drive() const { return drive_; }

 private:
  static FlapDriveParams resolveDrive(const FlappingConfig& config);

  FlappingConfig config_;
  FlapDrive drive_;
  Pid height_pid_;
  LowPassFilter height_filter_;
  LowPassFilter climb_filter_;
  RateLimiter climb_command_;  ///< climb rate commanded by the stick, following it at climb_slew
  bool stick_active_{false};   ///< a climb rate was commanded in the previous step
  TorqueTraceCsvWriter trace_csv_{};
  std::ofstream drive_csv_{};
};

/// Remembers what the pilot asked for last - a flapping frequency, a height to hold, or "start" -
/// and turns it into the inputs of FlappingLogic.  The newest command wins.
class FlappingCommandState {
 public:
  explicit FlappingCommandState(bool hold_height_after_start = true, double capture_delay = 0.05)
      : hold_height_after_start_(hold_height_after_start), capture_delay_(capture_delay) {}

  /// Manual flapping frequency [Hz]; ends a height hold.
  void onFrequency(double frequency_hz);
  /// Hold this height [m] with the height controller.
  void onHeightSetpoint(double height_m);
  /// The height controller moved the height it holds (pitch stick, FlappingOutput::height_setpoint):
  /// remembered while the height is held; the mode does not change.  Call it after every update.
  void onHeightMoved(double height_m);
  /// "Start" at simulation time `time`: shortly afterwards (once the bird sits at its start pose)
  /// the height it has then is held, until the pilot commands a frequency.
  void onStart(double time);

  /// Fills frequency_command, height_hold and height_setpoint of `input`.
  void apply(double time, double height, FlappingInput& input);

  bool heightHold() const { return height_hold_; }

 private:
  bool hold_height_after_start_;
  double capture_delay_;
  double frequency_command_{0.0};
  bool height_hold_{false};
  double height_setpoint_{0.0};
  bool capture_pending_{false};
  double capture_time_{0.0};
};

// ============================================================================ pitch / roll with the tail

enum class TailAxis { kPitch, kRoll };

struct TailServoParams {
  double stiffness{4.0};     ///< position-servo stiffness at the tail hinge [N m / rad]
  double damping{0.03};      ///< [N m s / rad]
  double slew_rate{6.0};     ///< how fast the servo follows a new command [rad/s]
  double torque_limit{0.8};  ///< [N m]
};

struct TailAxisConfig {
  double kp{0.0};            ///< tail deflection per unit attitude error [rad/rad]
  double ki{0.0};            ///< [1/s]
  double kd{0.0};            ///< tail deflection per unit attitude rate [s]
  double max_deflection{0.3};  ///< authority of this axis on the tail [rad] (pitch + roll <= 0.52 rad joint limit)
  double integral_limit{0.2};  ///< bound of the integral part [rad]
  double trim_setpoint{0.0}; ///< attitude held with the stick centred [rad]
  double trim_deflection{0.0}; ///< tail deflection the controller works around [rad] (elevator of level flight)
  double stick_range{0.3};   ///< attitude change at full stick [rad]
  double stick_sign{1.0};    ///< +1: stick +1 means nose up (pitch) / right wing down (roll); -1 reverses
  double filter_time{0.08};  ///< low-pass on the measured attitude and rate (wingbeat ripple) [s]
  /// Pitch axis only: the nose is lowered when the bird flies slower than the reference and raised when
  /// it flies faster, so the tail holds the airspeed and the flapping frequency decides between climb
  /// and descent.  Without it nothing protects the speed: a stick held back slows the bird into the
  /// stall, and after a height step the extra thrust becomes speed instead of climb.
  double speed_reference{0.0};   ///< speed to hold [m/s]; 0 = attitude hold only
  double speed_gain{0.0};        ///< change of the attitude setpoint per m/s of speed error [rad s/m]
  double speed_range{0.12};      ///< bound of that change [rad]
  double speed_filter_time{0.4}; ///< lag of that change [s]
  Vec3 wind{};                   ///< steady wind, world axes [m/s]: the speed that is held is the airspeed
  TailServoParams servo{};
};

/// Defaults for the pitch axis (elevator = both tail halves together).
TailAxisConfig makePitchConfig();
/// Defaults for the roll axis (tail halves in opposite directions).
TailAxisConfig makeRollConfig();

void describeTailAxisParams(TailAxisConfig& config, ParamBinder& binder);

struct TailAxisInput {
  double time{0.0};
  double dt{0.001};
  Quat body_orientation{};
  Vec3 body_angular_velocity{};  ///< world axes
  Vec3 body_linear_velocity{};   ///< world axes [m/s] (pitch axis: speed hold)
  double left_up_angle{0.0};     ///< left tail half, trailing-edge-up positive [rad]
  double left_up_rate{0.0};
  double right_up_angle{0.0};
  double right_up_rate{0.0};
  double stick{0.0};             ///< legacy command -1 .. +1 (topics /bird2/position, /bird2/direction)
  bool use_setpoint{false};      ///< true: `setpoint` replaces the stick
  double setpoint{0.0};          ///< attitude setpoint [rad] (pitch up / roll right positive)
  bool direct{false};            ///< true: no attitude feedback, the tail goes to `direct_deflection`
  double direct_deflection{0.0}; ///< tail deflection on this axis [rad]
};

struct TailAxisOutput {
  double left_up_torque{0.0};        ///< torque for the left tail joint, trailing-edge-up positive [N m]
  double right_up_torque{0.0};       ///< same for the right tail joint
  double setpoint{0.0};              ///< attitude setpoint in use [rad]
  double measured{0.0};              ///< filtered attitude on this axis [rad]
  double measured_rate{0.0};         ///< filtered attitude rate [rad/s]
  double deflection_command{0.0};    ///< tail deflection asked by the controller [rad]
  double deflection{0.0};            ///< present deflection on this axis [rad]
};

class TailAxisLogic {
 public:
  TailAxisLogic(TailAxis axis, const TailAxisConfig& config);

  TailAxisOutput update(const TailAxisInput& input);
  void reset();

  TailAxis axis() const { return axis_; }
  const TailAxisConfig& config() const { return config_; }

 private:
  TailAxis axis_;
  TailAxisConfig config_;
  Pid pid_;
  LowPassFilter attitude_filter_;
  LowPassFilter rate_filter_;
  LowPassFilter speed_correction_;
  RateLimiter servo_command_;
};

}  // namespace ornithopter
