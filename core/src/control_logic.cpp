#include "ornithopter/control_logic.hpp"

#include <algorithm>
#include <cmath>

namespace ornithopter {

namespace {

PidGains axisGains(const AxisControlConfig& axis) {
  PidGains gains;
  gains.kp = axis.kp;
  gains.ki = axis.ki;
  gains.kd = axis.kd;
  gains.output_min = -std::fabs(axis.max_deflection);
  gains.output_max = std::fabs(axis.max_deflection);
  gains.integral_limit = std::fabs(axis.integral_limit);
  return gains;
}

double mixedTrim(const ControlSurfaceSpec& control, const ControllerSpec& controller) {
  return control.trim + control.pitch_gain * controller.pitch.trim_deflection +
         control.roll_gain * controller.roll.trim_deflection;
}

}  // namespace

ControlLogic::ControlLogic(const Airframe& airframe)
    : airframe_(airframe),
      pitch_filter_(airframe.controller.pitch.filter_time),
      pitch_rate_filter_(airframe.controller.pitch.filter_time),
      roll_filter_(airframe.controller.roll.filter_time),
      roll_rate_filter_(airframe.controller.roll.filter_time),
      yaw_rate_filter_(airframe.controller.yaw.filter_time),
      speed_correction_(airframe.controller.pitch.speed_filter_time) {
  pitch_pid_.setGains(axisGains(airframe_.controller.pitch));
  roll_pid_.setGains(axisGains(airframe_.controller.roll));
  for (const ControlSurfaceSpec& control : airframe_.controls) {
    servo_targets_.emplace_back(control.servo.slew_rate, mixedTrim(control, airframe_.controller));
  }
}

void ControlLogic::reset() {
  pitch_pid_.reset();
  roll_pid_.reset();
  pitch_filter_.reset();
  pitch_rate_filter_.reset();
  roll_filter_.reset();
  roll_rate_filter_.reset();
  yaw_rate_filter_.reset();
  speed_correction_.reset();
  for (std::size_t k = 0; k < servo_targets_.size(); ++k) {
    servo_targets_[k].reset(mixedTrim(airframe_.controls[k], airframe_.controller));
  }
}

ControlOutput ControlLogic::update(const ControlInput& input) {
  ControlOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;
  const ControllerSpec& controller = airframe_.controller;
  const Quat flight = input.body_orientation * airframe_.flight_frame;
  const Attitude attitude = attitudeFromOrientation(flight);
  const Vec3 rates = flight.inverseRotate(input.body_angular_velocity);  // flight-frame axes

  // ---- pitch: attitude with airspeed hold --------------------------------------------------------------
  const AxisControlConfig& pitch = controller.pitch;
  output.pitch.measured = pitch_filter_.update(attitude.pitch_up, dt);
  output.pitch.measured_rate = pitch_rate_filter_.update(-rates.y, dt);  // nose up = negative about +y (left)
  double pitch_setpoint = input.use_pitch_setpoint
                              ? input.pitch_setpoint
                              : pitch.trim_setpoint + pitch.stick_sign * normaliseStickCommand(input.pitch_stick) *
                                                          pitch.stick_range;
  double speed_target = 0.0;
  if (pitch.speed_reference > 0.0 && !input.use_pitch_setpoint && !input.direct) {
    const double forward_speed = dot(input.body_linear_velocity - input.air_velocity, flight.rotate(Vec3{1.0, 0.0, 0.0}));
    if (forward_speed > 0.5 * pitch.speed_reference) {
      const double range = std::fabs(pitch.speed_range);
      speed_target = clampValue(pitch.speed_gain * (forward_speed - pitch.speed_reference), -range, range);
    }
  }
  pitch_setpoint += speed_correction_.update(speed_target, dt);
  output.pitch.setpoint = pitch_setpoint;

  // ---- roll ---------------------------------------------------------------------------------------------------
  const AxisControlConfig& roll = controller.roll;
  output.roll.measured = roll_filter_.update(attitude.roll_right, dt);
  output.roll.measured_rate = roll_rate_filter_.update(rates.x, dt);
  const double roll_setpoint =
      input.use_roll_setpoint ? input.roll_setpoint
                              : roll.trim_setpoint + roll.stick_sign * normaliseStickCommand(input.roll_stick) * roll.stick_range;
  output.roll.setpoint = roll_setpoint;

  // ---- yaw ----------------------------------------------------------------------------------------------------
  const YawControlConfig& yaw = controller.yaw;
  output.yaw.measured = attitude.heading;
  output.yaw.measured_rate = yaw_rate_filter_.update(rates.z, dt);  // nose left positive

  if (input.direct) {
    pitch_pid_.reset();
    roll_pid_.reset();
    output.pitch.command = clampValue(input.elevator, -std::fabs(pitch.max_deflection), std::fabs(pitch.max_deflection));
    output.roll.command = clampValue(input.roll, -std::fabs(roll.max_deflection), std::fabs(roll.max_deflection));
    output.yaw.command = clampValue(input.rudder, -std::fabs(yaw.max_deflection), std::fabs(yaw.max_deflection));
  } else {
    const double pitch_limit = std::fabs(pitch.max_deflection);
    output.pitch.command =
        clampValue(pitch.trim_deflection +
                       pitch_pid_.update(wrapPi(pitch_setpoint - output.pitch.measured), output.pitch.measured_rate, dt),
                   -pitch_limit, pitch_limit);
    const double roll_limit = std::fabs(roll.max_deflection);
    output.roll.command =
        clampValue(roll.trim_deflection +
                       roll_pid_.update(wrapPi(roll_setpoint - output.roll.measured), output.roll.measured_rate, dt),
                   -roll_limit, roll_limit);
    const double yaw_limit = std::fabs(yaw.max_deflection);
    output.yaw.command = clampValue(-yaw.damper_gain * output.yaw.measured_rate +
                                        yaw.stick_range * normaliseStickCommand(input.yaw_stick) +
                                        yaw.roll_coordination * output.roll.command,
                                    -yaw_limit, yaw_limit);
  }

  // ---- mixer and servos -----------------------------------------------------------------------------------------
  const std::size_t count = airframe_.controls.size();
  output.joint_torque.assign(count, 0.0);
  output.deflection.assign(count, 0.0);
  output.deflection_target.assign(count, 0.0);
  for (std::size_t k = 0; k < count; ++k) {
    const ControlSurfaceSpec& control = airframe_.controls[k];
    const int dof = airframe_.links[static_cast<std::size_t>(control.link)].dof;
    double angle = 0.0;
    double rate = 0.0;
    if (dof >= 0 && static_cast<std::size_t>(dof) < input.joint_angle.size()) {
      angle = control.up_sign * input.joint_angle[static_cast<std::size_t>(dof)];
      rate = control.up_sign * input.joint_rate[static_cast<std::size_t>(dof)];
    }
    const double target = clampValue(control.trim + control.pitch_gain * output.pitch.command +
                                          control.roll_gain * output.roll.command + control.yaw_gain * output.yaw.command,
                                      -std::fabs(control.limit), std::fabs(control.limit));
    const double servo_target = servo_targets_[k].update(target, dt);
    const ServoParams& servo = control.servo;
    // Explicit position servo as in v2 while it is stable for the step; for a light surface
    // ((c dt + k dt^2) / I > 1) the implicit form of "stable PD control" (Tan, Liu, Turk 2011), which
    // evaluates the spring at the predicted position and divides by the implicit damping factor.
    const double inertia = airframe_.links[static_cast<std::size_t>(control.link)].axis_inertia;
    const double beta = (servo.damping * dt + servo.stiffness * dt * dt) / std::max(inertia, 1e-12);
    double unlimited = servo.stiffness * (servo_target - angle) - servo.damping * rate;
    if (beta > 1.0) {
      unlimited = (servo.stiffness * (servo_target - angle - dt * rate) - servo.damping * rate) / (1.0 + beta);
    }
    const double torque = clampValue(unlimited, -servo.torque_limit, servo.torque_limit);
    output.joint_torque[k] = control.up_sign * torque;
    output.deflection[k] = angle;
    output.deflection_target[k] = target;
  }
  return output;
}

}  // namespace ornithopter
