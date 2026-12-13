#include "ornithopter/drive.hpp"

#include <algorithm>
#include <array>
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

double lipoCellVoltage(double state_of_charge) {
  // Resting voltage of a LiPo cell against state of charge (typical published curve).
  static const std::array<double, 13> charge = {0.0, 0.05, 0.10, 0.15, 0.20, 0.30, 0.40,
                                                0.50, 0.60, 0.70, 0.80, 0.90, 1.00};
  static const std::array<double, 13> volts = {3.27, 3.61, 3.69, 3.71, 3.73, 3.77, 3.79,
                                               3.82, 3.87, 3.92, 3.99, 4.06, 4.20};
  const double soc = clampValue(state_of_charge, 0.0, 1.0);
  for (std::size_t k = 1; k < charge.size(); ++k) {
    if (soc <= charge[k]) {
      const double weight = (soc - charge[k - 1]) / (charge[k] - charge[k - 1]);
      return volts[k - 1] + weight * (volts[k] - volts[k - 1]);
    }
  }
  return volts.back();
}

FlapMechanism makeFlapMechanism(const FlapDriveParams& params) {
  if (params.layout == MechanismLayout::kPlaneCrank) {
    return FlapMechanism(params.plane_crank);
  }
  return FlapMechanism(params.four_bar, params.layout);
}

FlapDrive::FlapDrive(const FlapDriveParams& params)
    : params_(params),
      mechanism_(makeFlapMechanism(params)),
      frequency_limiter_(params.speed.frequency_slew, 0.0),
      state_of_charge_(clampValue(params.battery.initial_charge, 0.0, 1.0)) {
  if (params_.wings.empty()) {
    params_.wings = {DrivenWing{0, 1.0}, DrivenWing{1, 1.0}};
  }
}

void FlapDrive::reset() {
  frequency_limiter_.reset(0.0);
  speed_integral_ = 0.0;
  crank_speed_ = 0.0;
  synchronised_ = false;
  wingbeat_completed_ = false;
  accumulator_ = Accumulator{};
  sample_ = DriveSample{};
  last_battery_current_ = 0.0;
}

double FlapDrive::reflectedInertia() const {
  return params_.linkage.crank_inertia +
         params_.motor.gear_ratio * params_.motor.gear_ratio * params_.motor.rotor_inertia;
}

double FlapDrive::demandedAngle(std::size_t index, double crank_angle) const {
  const DrivenWing& wing = params_.wings[index];
  return wing.gain * mechanism_.wingAngle(wing.side, crank_angle);
}

double FlapDrive::demandedRatio(std::size_t index, double crank_angle) const {
  const DrivenWing& wing = params_.wings[index];
  return wing.gain * mechanism_.ratio(wing.side, crank_angle);
}

const DriveSample& FlapDrive::update(double time, double dt, double frequency_command, bool enabled,
                                     const WingState& left, const WingState& right) {
  return update(time, dt, frequency_command, enabled, std::vector<WingState>{left, right});
}

const DriveSample& FlapDrive::update(double time, double dt, double frequency_command, bool enabled,
                                     const std::vector<WingState>& wings) {
  wingbeat_completed_ = false;
  const std::size_t count = params_.wings.size();
  std::vector<WingState> states(count);
  for (std::size_t i = 0; i < count && i < wings.size(); ++i) {
    states[i] = wings[i];
  }
  if (!synchronised_) {
    // Start with the crank where the linkage matches the present wing position: no start-up jerk.
    double mean_angle = 0.0;
    double mean_gain = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
      mean_angle += states[i].up_angle * params_.wings[i].gain;
      mean_gain += std::fabs(params_.wings[i].gain);
    }
    mean_angle /= std::max(mean_gain, 1e-9);
    const double base = mechanism_.crankAngleNear(mean_angle);
    crank_angle_ = base + kTwoPi * static_cast<double>(revolutions_);
    synchronised_ = true;
  }
  if (dt <= 0.0) {
    return sample_;
  }

  // --- battery: what the speed controller has to work with --------------------------------------------
  const BatteryParams& battery = params_.battery;
  double supply = params_.motor.supply_voltage;
  if (battery.enabled) {
    const double open_circuit = lipoCellVoltage(state_of_charge_) * std::max(battery.cells, 1);
    supply = std::max(open_circuit - last_battery_current_ * battery.internal_resistance, 0.0);
    if (supply < battery.cutoff_cell_voltage * std::max(battery.cells, 1) || state_of_charge_ <= 0.0) {
      enabled = false;  // low-voltage cut-off of the speed controller
    }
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

  // --- linkage: what the crank asks of the wings, and the pushrod torques --------------------------------
  const LinkageParams& linkage = params_.linkage;
  std::vector<double> demand(count, 0.0);
  std::vector<double> demand_rate(count, 0.0);
  std::vector<double> ratio(count, 0.0);
  std::vector<double> error(count, 0.0);
  std::vector<double> error_rate(count, 0.0);
  double common_error = 0.0;
  double common_error_rate = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    ratio[i] = demandedRatio(i, crank_angle_);
    demand[i] = demandedAngle(i, crank_angle_);
    demand_rate[i] = ratio[i] * crank_speed_;
    error[i] = demand[i] - states[i].up_angle;
    error_rate[i] = demand_rate[i] - states[i].up_rate;
    common_error += error[i];
    common_error_rate += error_rate[i];
  }
  common_error /= static_cast<double>(count);
  common_error_rate /= static_cast<double>(count);
  // The common part of the errors is held by the stiff pushrods, the rest by the softer differential
  // coupling (see LinkageParams).  With two wings this is exactly the split of v2.
  std::vector<double> pushrod_torque(count, 0.0);
  std::vector<double> pushrod_axial(count, 0.0);
  std::vector<double> lever_arms(count, 0.0);
  double load_torque = 0.0;
  double pushrod_force = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    const double common = linkage.coupling_stiffness * common_error + linkage.coupling_damping * common_error_rate;
    const double differential = linkage.differential_stiffness * (error[i] - common_error) +
                                linkage.differential_damping * (error_rate[i] - common_error_rate);
    pushrod_torque[i] = clampValue(common + differential, -linkage.coupling_torque_limit, linkage.coupling_torque_limit);
    load_torque += ratio[i] * pushrod_torque[i];
    const double lever_arm = std::max(mechanism_.pushrodLeverArm(params_.wings[i].side, crank_angle_), 1e-6);
    lever_arms[i] = lever_arm;
    pushrod_axial[i] = pushrod_torque[i] / lever_arm;
    pushrod_force = std::max(pushrod_force, std::fabs(pushrod_torque[i]) / lever_arm);
  }

  // --- motor and speed controller -------------------------------------------------------------------------
  MotorOutput motor;
  double voltage = 0.0;
  if (params_.prescribed) {
    // Ideal drive: the crank runs at the commanded speed whatever the load.
    crank_speed_ = speed_reference;
    motor.crank_torque = load_torque + linkage.crank_viscous_friction * crank_speed_;
    motor.electrical_power = motor.crank_torque * crank_speed_;
    motor.motor_torque = motor.crank_torque / std::max(params_.motor.gear_ratio, 1e-9);
    crank_angle_ += crank_speed_ * dt;
  } else {
    if (target_frequency > 0.0) {
      const double speed_error = speed_reference - crank_speed_;
      const double feed_forward = params_.motor.torque_constant * params_.motor.gear_ratio * speed_reference;
      const double unsaturated = feed_forward + params_.speed.kp * speed_error + speed_integral_;
      const bool pushing_high = unsaturated >= supply && speed_error > 0.0;
      const bool pushing_low = unsaturated <= 0.0 && speed_error < 0.0;
      if (!pushing_high && !pushing_low) {
        speed_integral_ = clampValue(speed_integral_ + params_.speed.ki * speed_error * dt, -supply, supply);
      }
      voltage = clampValue(feed_forward + params_.speed.kp * speed_error + speed_integral_, 0.0, supply);
    } else {
      speed_integral_ = 0.0;
    }
    motor = evaluateMotor(params_.motor, voltage, crank_speed_);

    // --- crank dynamics (semi-implicit Euler, same step as the simulator) -------------------------------
    const double crank_acceleration =
        (motor.crank_torque - linkage.crank_viscous_friction * crank_speed_ - load_torque) / reflectedInertia();
    crank_speed_ += crank_acceleration * dt;
    crank_angle_ += crank_speed_ * dt;
  }

  // --- battery bookkeeping ----------------------------------------------------------------------------------
  double battery_current = 0.0;
  if (battery.enabled) {
    battery_current = supply > 0.1 ? std::max(motor.electrical_power, 0.0) / supply : 0.0;
    last_battery_current_ = battery_current;
    const double capacity = std::max(battery.capacity_mah, 1e-6) * 3.6;  // [A s]
    state_of_charge_ = std::max(state_of_charge_ - battery_current * dt / capacity, 0.0);
  }

  // --- hinge springs: elastic energy storage at the stroke reversals -----------------------------------
  std::vector<double> joint_torque(count, 0.0);
  std::vector<double> spring_torque(count, 0.0);
  for (std::size_t i = 0; i < count; ++i) {
    const double rest = params_.wings[i].gain * linkage.spring_rest_angle;
    spring_torque[i] = -linkage.spring_stiffness * (states[i].up_angle - rest);
    joint_torque[i] = pushrod_torque[i] + spring_torque[i];
  }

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
  accumulator_.current_squared += motor.current * motor.current * dt;
  accumulator_.pushrod_force_peak = std::max(accumulator_.pushrod_force_peak, pushrod_force);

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
    last_wingbeat_.current_rms = std::sqrt(accumulator_.current_squared / duration);
    last_wingbeat_.pushrod_force_peak = accumulator_.pushrod_force_peak;
    last_wingbeat_.state_of_charge = state_of_charge_;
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
  sample_.wing_angle_demand = count > 0 ? demand[0] : 0.0;
  sample_.wing_rate_demand = count > 0 ? demand_rate[0] : 0.0;
  sample_.voltage = voltage;
  sample_.current = motor.current;
  sample_.motor_torque = motor.motor_torque;
  sample_.crank_torque = motor.crank_torque;
  sample_.electrical_power = motor.electrical_power;
  sample_.mechanical_power = motor.crank_torque * crank_speed_;
  sample_.battery_voltage = supply;
  sample_.battery_current = battery_current;
  sample_.state_of_charge = state_of_charge_;
  sample_.pushrod_force = pushrod_force;
  sample_.up_torque = joint_torque;
  sample_.left_up_torque = count > 0 ? joint_torque[0] : 0.0;
  sample_.right_up_torque = count > 1 ? joint_torque[1] : 0.0;
  sample_.wing_angle.resize(count);
  for (std::size_t i = 0; i < count; ++i) {
    sample_.wing_angle[i] = states[i].up_angle;
  }
  sample_.wing_demand = demand;
  sample_.pushrod_torque = pushrod_torque;
  sample_.pushrod_axial = pushrod_axial;
  sample_.lever_arm = lever_arms;
  sample_.spring_torque = spring_torque;
  sample_.wingbeat_index = revolutions_;
  return sample_;
}

}  // namespace ornithopter
