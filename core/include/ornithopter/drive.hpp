// Flapping drive: battery -> DC motor -> gearbox -> crank -> pushrods -> wing levers.
//
// The crank is a state of this model (angle and speed).  Each wing is tied to the crank by its
// pushrod, modelled as a stiff spring-damper between the wing angle demanded by the crank-rocker
// kinematics and the actual wing angle.  The torque that the pushrod puts on a wing is returned
// to the simulator (it replaces the old SetPosition call); its reaction loads the crank, so the
// motor feels wing inertia and aerodynamic hinge moments.
#pragma once

#include "ornithopter/control.hpp"
#include "ornithopter/crank_rocker.hpp"

namespace ornithopter {

struct MotorParams {
  double supply_voltage{11.1};      ///< battery voltage [V] (3S LiPo)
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

struct LinkageParams {
  CrankRockerGeometry geometry{};
  double coupling_stiffness{150.0};      ///< pushrod + lever stiffness at the wing hinge [N m / rad]
  double coupling_damping{0.6};          ///< [N m s / rad]
  /// Stiffness and damping against a *difference* between the two wing angles (one wing up, the
  /// other down).  That motion works against the roll inertia of the fuselage alone, which is about
  /// 50 times smaller than the inertia of the wings: with the full pushrod stiffness it would be a
  /// 370 Hz mode that a 1 ms simulation step cannot integrate (the free-flying bird diverges).
  /// These values keep the mode at about 130 Hz, well damped; the largest asymmetric load in
  /// flight changes the wing difference by less than 0.3 deg.
  double differential_stiffness{20.0};   ///< [N m / rad]
  double differential_damping{0.02};     ///< [N m s / rad]
  double coupling_torque_limit{6.0};     ///< bound on the pushrod torque on one wing [N m]
  double crank_inertia{2.0e-5};          ///< crank + output gear [kg m^2]
  double crank_viscous_friction{2.0e-4}; ///< [N m s / rad]
};

struct SpeedControlParams {
  double kp{0.30};              ///< [V per rad/s] of crank-speed error
  double ki{3.0};               ///< [V per rad]
  double frequency_slew{6.0};   ///< how fast the flapping frequency may be changed [Hz/s]
  double max_frequency{10.0};   ///< [Hz]
  double min_frequency{0.2};    ///< commands below this switch the motor off [Hz]
};

struct FlapDriveParams {
  MotorParams motor{};
  LinkageParams linkage{};
  SpeedControlParams speed{};
};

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
  double wing_angle_demand{0.0};    ///< wing angle asked by the linkage [rad]
  double wing_rate_demand{0.0};     ///< [rad/s]
  double voltage{0.0};              ///< [V]
  double current{0.0};              ///< [A]
  double motor_torque{0.0};         ///< motor shaft torque [N m]
  double crank_torque{0.0};         ///< torque at the crank [N m]
  double electrical_power{0.0};     ///< [W]
  double mechanical_power{0.0};     ///< crank torque * crank speed [W]
  double left_up_torque{0.0};       ///< pushrod torque on the left wing, tip-up positive [N m]
  double right_up_torque{0.0};      ///< pushrod torque on the right wing, tip-up positive [N m]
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
};

class FlapDrive {
 public:
  explicit FlapDrive(const FlapDriveParams& params);

  /// Stops the crank and re-synchronises it with the wings at the next update.
  void reset();

  /// Advances the drive by dt.  `frequency_command` in Hz; `enabled` false switches the motor off.
  const DriveSample& update(double time, double dt, double frequency_command, bool enabled, const WingState& left,
                            const WingState& right);

  /// True for the update in which a crank revolution was completed.
  bool wingbeatCompleted() const { return wingbeat_completed_; }
  const WingbeatDriveSummary& lastWingbeat() const { return last_wingbeat_; }

  const DriveSample& sample() const { return sample_; }
  const CrankRocker& mechanism() const { return mechanism_; }
  const FlapDriveParams& params() const { return params_; }

  /// Inertia of rotor, gears and crank referred to the crank shaft [kg m^2].
  double reflectedInertia() const;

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
  };

  FlapDriveParams params_;
  CrankRocker mechanism_;
  RateLimiter frequency_limiter_;
  double speed_integral_{0.0};
  double crank_angle_{0.0};
  double crank_speed_{0.0};
  bool synchronised_{false};
  long revolutions_{0};
  bool wingbeat_completed_{false};
  Accumulator accumulator_{};
  DriveSample sample_{};
  WingbeatDriveSummary last_wingbeat_{};
};

}  // namespace ornithopter
