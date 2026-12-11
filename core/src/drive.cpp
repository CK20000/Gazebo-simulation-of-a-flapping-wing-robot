#include "ornithopter/drive.hpp"

#include <algorithm>
#include <cmath>

namespace ornithopter {

MotorOutput evaluateMotor(const MotorParams& params, double voltage, double crank_speed) {
  MotorOutput output;
  const double motor_speed = params.gear_ratio * crank_speed;
  const double resistance = std::max(params.winding_resistance, 1e-6);

  double current = (voltage - params.torque_constant * motor_speed) / resistance;
  if (!params.allow_regeneration) {
    current = std::max(current, 0.0);
  }
  current = clampValue(current, -params.current_limit, params.current_limit);

  // Bearing/brush friction of the motor, smooth through zero speed.
  const double friction = params.torque_constant * params.no_load_current * std::tanh(motor_speed / 5.0);
  const double electromagnetic = params.torque_constant * current;
  const double shaft = electromagnetic - friction;
  const double efficiency = clampValue(params.gear_efficiency, 0.05, 1.0);
  const double gearbox = shaft >= 0.0 ? efficiency : 1.0 / efficiency;  // losses always oppose the power flow

  output.current = current;
  output.motor_torque = electromagnetic;
  output.crank_torque = params.gear_ratio * gearbox * shaft;
  output.electrical_power = voltage * current;
  return output;
}

FlapDrive::FlapDrive(const FlapDriveParams& params)
    : params_(params), mechanism_(params.linkage.geometry), frequency_limiter_(params.speed.frequency_slew, 0.0) {}

void FlapDrive::reset() {
  frequency_limiter_.reset(0.0);
  speed_integral_ = 0.0;
  crank_speed_ = 0.0;
  synchronised_ = false;
  wingbeat_completed_ = false;
  accumulator_ = Accumulator{};
  sample_ = DriveSample{};
}

double FlapDrive::reflectedInertia() const {
  return params_.linkage.crank_inertia +
         params_.motor.gear_ratio * params_.motor.gear_ratio * params_.motor.rotor_inertia;
}

const DriveSample& FlapDrive::update(double time, double dt, double frequency_command, bool enabled,
                                     const WingState& left, const WingState& right) {
  wingbeat_completed_ = false;
  if (!synchronised_) {
    // Start with the crank where the linkage matches the present wing position: no start-up jerk.
    const double base = mechanism_.crankAngleNear(0.5 * (left.up_angle + right.up_angle));
    crank_angle_ = base + kTwoPi * static_cast<double>(revolutions_);
    synchronised_ = true;
  }
  if (dt <= 0.0) {
    return sample_;
  }

  // --- frequency command -> crank speed reference -------------------------------------------------------
  double wanted = enabled && std::isfinite(frequency_command) ? frequency_command : 0.0;
  wanted = clampValue(wanted, 0.0, params_.speed.max_frequency);
  if (wanted < params_.speed.min_frequency) {
    wanted = 0.0;
  }
  if (!enabled) {
    frequency_limiter_.reset(0.0);  // "motor off" cuts the power at once, it does not ramp down
  }
  const double target_frequency = frequency_limiter_.update(wanted, dt);
  const double speed_reference = kTwoPi * target_frequency;

  // --- speed controller: back-EMF feed-forward + PI on crank speed -> motor voltage ---------------------
  double voltage = 0.0;
  if (target_frequency > 0.0) {
    const double speed_error = speed_reference - crank_speed_;
    const double feed_forward = params_.motor.torque_constant * params_.motor.gear_ratio * speed_reference;
    const double unsaturated = feed_forward + params_.speed.kp * speed_error + speed_integral_;
    const bool pushing_high = unsaturated >= params_.motor.supply_voltage && speed_error > 0.0;
    const bool pushing_low = unsaturated <= 0.0 && speed_error < 0.0;
    if (!pushing_high && !pushing_low) {
      speed_integral_ = clampValue(speed_integral_ + params_.speed.ki * speed_error * dt,
                                   -params_.motor.supply_voltage, params_.motor.supply_voltage);
    }
    voltage = clampValue(feed_forward + params_.speed.kp * speed_error + speed_integral_, 0.0,
                         params_.motor.supply_voltage);
  } else {
    speed_integral_ = 0.0;
  }
  const MotorOutput motor = evaluateMotor(params_.motor, voltage, crank_speed_);

  // --- linkage: what the crank asks of the wings, and the pushrod torques --------------------------------
  const double ratio = mechanism_.ratio(crank_angle_);
  const double angle_demand = mechanism_.rockerAngle(crank_angle_);
  const double rate_demand = ratio * crank_speed_;
  const LinkageParams& linkage = params_.linkage;
  // The mean of the two wing angles follows the crank through the stiff pushrods.  A difference
  // between the wings is held by the softer differential coupling (see LinkageParams).
  const double mean_angle = 0.5 * (left.up_angle + right.up_angle);
  const double mean_rate = 0.5 * (left.up_rate + right.up_rate);
  const double half_difference = 0.5 * (left.up_angle - right.up_angle);
  const double half_difference_rate = 0.5 * (left.up_rate - right.up_rate);
  const double common_torque = linkage.coupling_stiffness * (angle_demand - mean_angle) +
                               linkage.coupling_damping * (rate_demand - mean_rate);
  const double differential_torque =
      -(linkage.differential_stiffness * half_difference + linkage.differential_damping * half_difference_rate);
  const double left_torque = clampValue(common_torque + differential_torque, -linkage.coupling_torque_limit,
                                        linkage.coupling_torque_limit);
  const double right_torque = clampValue(common_torque - differential_torque, -linkage.coupling_torque_limit,
                                         linkage.coupling_torque_limit);

  // --- crank dynamics (semi-implicit Euler, same step as the simulator) -----------------------------------
  const double load_torque = ratio * (left_torque + right_torque);  // reaction of both pushrods on the crank
  const double crank_acceleration =
      (motor.crank_torque - linkage.crank_viscous_friction * crank_speed_ - load_torque) / reflectedInertia();
  crank_speed_ += crank_acceleration * dt;
  crank_angle_ += crank_speed_ * dt;

  // --- wingbeat bookkeeping ---------------------------------------------------------------------------------
  accumulator_.duration += dt;
  accumulator_.motor_torque += motor.motor_torque * dt;
  accumulator_.motor_torque_squared += motor.motor_torque * motor.motor_torque * dt;
  accumulator_.motor_torque_peak = std::max(accumulator_.motor_torque_peak, std::fabs(motor.motor_torque));
  accumulator_.crank_torque += motor.crank_torque * dt;
  accumulator_.crank_torque_peak = std::max(accumulator_.crank_torque_peak, std::fabs(motor.crank_torque));
  accumulator_.mechanical_energy += motor.crank_torque * crank_speed_ * dt;
  accumulator_.electrical_energy += motor.electrical_power * dt;
  accumulator_.voltage += voltage * dt;
  accumulator_.current += motor.current * dt;

  const long revolutions = static_cast<long>(std::floor(crank_angle_ / kTwoPi));
  if (revolutions > revolutions_ && accumulator_.duration > 0.0) {
    const double duration = accumulator_.duration;
    last_wingbeat_.index = revolutions;
    last_wingbeat_.time_end = time + dt;
    last_wingbeat_.period = duration;
    last_wingbeat_.frequency = 1.0 / duration;
    last_wingbeat_.motor_torque_mean = accumulator_.motor_torque / duration;
    last_wingbeat_.motor_torque_rms = std::sqrt(accumulator_.motor_torque_squared / duration);
    last_wingbeat_.motor_torque_peak = accumulator_.motor_torque_peak;
    last_wingbeat_.crank_torque_mean = accumulator_.crank_torque / duration;
    last_wingbeat_.crank_torque_peak = accumulator_.crank_torque_peak;
    last_wingbeat_.mechanical_power_mean = accumulator_.mechanical_energy / duration;
    last_wingbeat_.electrical_power_mean = accumulator_.electrical_energy / duration;
    last_wingbeat_.voltage_mean = accumulator_.voltage / duration;
    last_wingbeat_.current_mean = accumulator_.current / duration;
    accumulator_ = Accumulator{};
    wingbeat_completed_ = true;
  }
  revolutions_ = std::max(revolutions_, revolutions);

  // --- sample ------------------------------------------------------------------------------------------------
  const double turns = crank_angle_ / kTwoPi;
  sample_.time = time + dt;
  sample_.crank_angle = crank_angle_;
  sample_.crank_speed = crank_speed_;
  sample_.phase = turns - std::floor(turns);
  sample_.target_frequency = target_frequency;
  sample_.wing_angle_demand = angle_demand;
  sample_.wing_rate_demand = rate_demand;
  sample_.voltage = voltage;
  sample_.current = motor.current;
  sample_.motor_torque = motor.motor_torque;
  sample_.crank_torque = motor.crank_torque;
  sample_.electrical_power = motor.electrical_power;
  sample_.mechanical_power = motor.crank_torque * crank_speed_;
  sample_.left_up_torque = left_torque;
  sample_.right_up_torque = right_torque;
  sample_.wingbeat_index = revolutions_;
  return sample_;
}

}  // namespace ornithopter
