// Flapping drive: battery -> speed controller -> DC motor -> gearbox -> crank -> pushrods -> wing levers.
//
// The crank is a state of this model (angle and speed).  Each driven wing is tied to the crank by its
// pushrod, modelled as a stiff spring-damper between the wing angle the mechanism demands and the
// actual wing angle; the torque it puts on the wing joint is returned to the simulator.  Its reaction
// loads the crank, so the motor feels wing inertia, hinge springs and aerodynamic hinge moments.
//
// Optional parts:
//   hinge springs   a torsion spring or elastic band at every driven hinge (elastic energy storage:
//                   it takes up the wing's kinetic energy at the stroke reversals)
//   battery         LiPo pack with internal resistance and state of charge (voltage sag)
//   prescribed      no motor: the crank turns at exactly the commanded frequency (servo or idealised
//                   drive); the mechanism and the pushrods are the same
#pragma once

#include <string>
#include <vector>

#include "ornithopter/control.hpp"
#include "ornithopter/mechanism.hpp"

namespace ornithopter {

struct MotorParams {
  double supply_voltage{11.1};      ///< battery voltage without a battery model [V] (3S LiPo)
  double torque_constant{0.0055};   ///< [N m / A]; equals the back-EMF constant [V s / rad] (about 1740 rpm/V)
  double winding_resistance{0.30};  ///< [ohm]
  double no_load_current{0.4};      ///< [A]; friction torque = torque_constant * no_load_current
  double rotor_inertia{2.5e-6};     ///< [kg m^2]
  double gear_ratio{20.0};          ///< motor revolutions per crank revolution
  double gear_efficiency{0.85};
  double current_limit{12.0};       ///< speed-controller current limit [A]
  bool allow_regeneration{false};   ///< false: the controller cannot brake (current >= 0)
};

struct MotorOutput {
  double current{0.0};           ///< [A]
  double motor_torque{0.0};      ///< electromagnetic torque at the motor shaft [N m]
  double crank_torque{0.0};      ///< torque delivered to the crank after friction and gearbox [N m]
  double electrical_power{0.0};  ///< [W]
};

/// Steady-state DC motor (inductance neglected) seen from the crank shaft.
MotorOutput evaluateMotor(const MotorParams& params, double voltage, double crank_speed);

/// LiPo pack.  Open-circuit voltage per cell falls from full to empty along a typical discharge
/// curve (flat in the middle); the terminal voltage sags by current x internal resistance.
struct BatteryParams {
  bool enabled{false};              ///< false: the motor sees motor.supply_voltage, always
  int cells{3};
  double capacity_mah{1000.0};
  double internal_resistance{0.045};  ///< whole pack [ohm]
  double initial_charge{1.0};       ///< state of charge at the start, 0 .. 1
  double cutoff_cell_voltage{3.3};  ///< the speed controller stops below this terminal voltage per cell [V]
};

/// Open-circuit voltage of one LiPo cell at a state of charge (0 .. 1) [V].
double lipoCellVoltage(double state_of_charge);

struct LinkageParams {
  double coupling_stiffness{150.0};      ///< pushrod + lever stiffness at the wing hinge [N m / rad]
  double coupling_damping{0.6};          ///< [N m s / rad]
  /// Stiffness and damping against a *difference* between the wing angles (one wing up, the other
  /// down) beyond what the mechanism demands.  That motion works against the roll inertia of the
  /// fuselage alone: with the full pushrod stiffness it is a fast mode that a 1 ms step cannot
  /// integrate (v2, docs/physics_model.md).
  double differential_stiffness{20.0};   ///< [N m / rad]
  double differential_damping{0.02};     ///< [N m s / rad]
  double coupling_torque_limit{6.0};     ///< bound on the pushrod torque on one wing [N m]
  double crank_inertia{2.0e-5};          ///< crank(s) + output gears [kg m^2]
  double crank_viscous_friction{2.0e-4}; ///< [N m s / rad]
  double spring_stiffness{0.0};          ///< hinge spring of every driven wing [N m / rad]; 0 = none
  double spring_rest_angle{0.0};         ///< wing angle at which the spring is relaxed [rad]
};

struct SpeedControlParams {
  double kp{0.30};              ///< [V per rad/s] of crank-speed error
  double ki{3.0};               ///< [V per rad]
  double frequency_slew{6.0};   ///< how fast the flapping frequency may be changed [Hz/s]
  double max_frequency{10.0};   ///< [Hz]
  double min_frequency{0.2};    ///< commands below this switch the motor off [Hz]
};

/// One wing joint driven by the mechanism.
struct DrivenWing {
  int side{0};       ///< 0: left four-bar, 1: right four-bar
  double gain{1.0};  ///< wing angle = gain * mechanism angle (-1 for a wing that moves against its side, e.g. X-wings)
};

struct FlapDriveParams {
  bool prescribed{false};           ///< true: ideal crank speed, no motor model
  FourBarGeometry four_bar{};       ///< left four-bar; the right one is its mirror image (dual/single crank)
  PlaneCrankGeometry plane_crank{}; ///< left linkage of the plane_crank layout
  MechanismLayout layout{MechanismLayout::kDualCrank};
  MotorParams motor{};
  BatteryParams battery{};
  LinkageParams linkage{};
  SpeedControlParams speed{};
  std::vector<DrivenWing> wings{{0, 1.0}, {1, 1.0}};
};

/// The mechanism the parameters describe (four-bars or plane crank, by layout).
FlapMechanism makeFlapMechanism(const FlapDriveParams& params);

/// Flap angle and rate of one wing, "tip up" positive.
struct WingState {
  double up_angle{0.0};
  double up_rate{0.0};
};

/// Instantaneous values after an update.
struct DriveSample {
  double time{0.0};
  double crank_angle{0.0};          ///< [rad], keeps counting revolutions
  double crank_speed{0.0};          ///< [rad/s]
  double phase{0.0};                ///< position inside the wingbeat, 0..1
  double target_frequency{0.0};     ///< slew-limited frequency command [Hz]
  double wing_angle_demand{0.0};    ///< wing angle asked by the linkage (first wing) [rad]
  double wing_rate_demand{0.0};     ///< [rad/s]
  double voltage{0.0};              ///< motor voltage [V]
  double current{0.0};              ///< motor current [A]
  double motor_torque{0.0};         ///< motor shaft torque [N m]
  double crank_torque{0.0};         ///< torque at the crank [N m]
  double electrical_power{0.0};     ///< [W]
  double mechanical_power{0.0};     ///< crank torque * crank speed [W]
  double battery_voltage{0.0};      ///< terminal voltage [V]
  double battery_current{0.0};      ///< [A]
  double state_of_charge{1.0};      ///< 0 .. 1
  double pushrod_force{0.0};        ///< largest pushrod force of the wings now [N]
  std::vector<double> up_torque;    ///< torque on every driven wing joint, tip-up positive [N m] (pushrod + spring)
  double left_up_torque{0.0};       ///< first wing (v2 naming) [N m]
  double right_up_torque{0.0};      ///< second wing [N m]
  // Per driven wing, for the strength checks of the linkage (tools/linkage_loads.py):
  std::vector<double> wing_angle;      ///< flap angle of the wing, tip up positive [rad]
  std::vector<double> wing_demand;     ///< angle the linkage asks of the wing [rad]
  std::vector<double> pushrod_torque;  ///< hinge torque the pushrod applies, tip up positive [N m]
  std::vector<double> pushrod_axial;   ///< axial pushrod force [N]; + = compression, i.e. the rod pushes the wing
                                       ///< up (true for every linkage whose rod drives the lever from below)
  std::vector<double> lever_arm;       ///< effective lever arm of the rod about the hinge [m]
  std::vector<double> spring_torque;   ///< hinge spring torque on the wing, tip up positive [N m]
  long wingbeat_index{0};           ///< completed crank revolutions
};

/// Motor torque over one complete wingbeat (one crank revolution).
struct WingbeatDriveSummary {
  long index{0};
  double time_end{0.0};
  double period{0.0};
  double frequency{0.0};
  double motor_torque_mean{0.0};
  double motor_torque_rms{0.0};
  double motor_torque_peak{0.0};
  double crank_torque_mean{0.0};
  double crank_torque_peak{0.0};
  double mechanical_power_mean{0.0};
  double electrical_power_mean{0.0};
  double voltage_mean{0.0};
  double current_mean{0.0};
  double current_rms{0.0};
  double pushrod_force_peak{0.0};
  double state_of_charge{1.0};
};

class FlapDrive {
 public:
  explicit FlapDrive(const FlapDriveParams& params);

  /// Stops the crank and re-synchronises it with the wings at the next update.
  void reset();

  /// Advances the drive by dt.  `frequency_command` in Hz; `enabled` false switches the motor off.
  /// `wings` holds one state per entry of params.wings.
  const DriveSample& update(double time, double dt, double frequency_command, bool enabled,
                            const std::vector<WingState>& wings);
  /// Two-wing form (v2).
  const DriveSample& update(double time, double dt, double frequency_command, bool enabled, const WingState& left,
                            const WingState& right);

  /// True for the update in which a crank revolution was completed.
  bool wingbeatCompleted() const { return wingbeat_completed_; }
  const WingbeatDriveSummary& lastWingbeat() const { return last_wingbeat_; }

  const DriveSample& sample() const { return sample_; }
  const FlapMechanism& mechanism() const { return mechanism_; }
  const FlapDriveParams& params() const { return params_; }
  double stateOfCharge() const { return state_of_charge_; }

  /// Inertia of rotor, gears and crank referred to the crank shaft [kg m^2].
  double reflectedInertia() const;
  /// Wing angle the mechanism demands of wing `index` at crank angle psi.
  double demandedAngle(std::size_t index, double crank_angle) const;
  double demandedRatio(std::size_t index, double crank_angle) const;

 private:
  struct Accumulator {
    double duration{0.0};
    double motor_torque{0.0};
    double motor_torque_squared{0.0};
    double motor_torque_peak{0.0};
    double crank_torque{0.0};
    double crank_torque_peak{0.0};
    double mechanical_energy{0.0};
    double electrical_energy{0.0};
    double voltage{0.0};
    double current{0.0};
    double current_squared{0.0};
    double pushrod_force_peak{0.0};
  };

  FlapDriveParams params_;
  FlapMechanism mechanism_;
  RateLimiter frequency_limiter_;
  double speed_integral_{0.0};
  double crank_angle_{0.0};
  double crank_speed_{0.0};
  bool synchronised_{false};
  long revolutions_{0};
  bool wingbeat_completed_{false};
  double state_of_charge_{1.0};
  double last_battery_current_{0.0};
  Accumulator accumulator_{};
  DriveSample sample_{};
  WingbeatDriveSummary last_wingbeat_{};
};

}  // namespace ornithopter
