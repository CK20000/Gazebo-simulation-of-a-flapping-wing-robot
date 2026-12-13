// Attitude control of an airframe with its servo-driven joints, without any simulator or ROS type.
//
//   pitch loop   attitude with airspeed hold (v2)        -> elevator command
//   roll loop    bank angle (v2)                         -> roll command
//   yaw loop     yaw damper + stick + turn coordination  -> rudder command
//   mixer        deflection of every control joint = trim + pitch_gain * elevator + roll_gain * roll
//                + yaw_gain * rudder, limited to the joint's travel
//   servos       slew-rate limited position servo per joint: the output is a joint torque
//
// The attitude of the bird changes only through the aerodynamics of the deflected surfaces; nothing
// here applies a torque to the body.
#pragma once

#include <vector>

#include "ornithopter/airframe.hpp"
#include "ornithopter/control.hpp"

namespace ornithopter {

struct ControlInput {
  double time{0.0};
  double dt{0.001};
  Quat body_orientation{};          ///< body link -> world
  Vec3 body_angular_velocity{};     ///< world axes
  Vec3 body_linear_velocity{};      ///< world axes [m/s]
  Vec3 air_velocity{};              ///< wind at the bird, world [m/s] (the speed hold uses the airspeed)
  std::vector<double> joint_angle;  ///< per joint coordinate of the airframe [rad]
  std::vector<double> joint_rate;
  double pitch_stick{0.0};          ///< -1 .. +1, +1 = nose up
  double roll_stick{0.0};           ///< -1 .. +1, +1 = right wing down
  double yaw_stick{0.0};            ///< -1 .. +1, +1 = nose to the left
  bool use_pitch_setpoint{false};
  double pitch_setpoint{0.0};       ///< [rad]
  bool use_roll_setpoint{false};
  double roll_setpoint{0.0};        ///< [rad]
  bool direct{false};               ///< true: no attitude feedback, the commands below go to the mixer
  double elevator{0.0};             ///< [rad], trailing edges up positive
  double roll{0.0};                 ///< [rad], right wing down positive
  double rudder{0.0};               ///< [rad], nose left positive
};

struct AxisState {
  double setpoint{0.0};
  double measured{0.0};
  double measured_rate{0.0};
  double command{0.0};              ///< output of the loop [rad]
};

struct ControlOutput {
  std::vector<double> joint_torque;      ///< per control (airframe.controls), joint coordinates [N m]
  std::vector<double> deflection;        ///< present deflection of every control [rad]
  std::vector<double> deflection_target; ///< mixed target before the servo [rad]
  AxisState pitch{};
  AxisState roll{};
  AxisState yaw{};
};

class ControlLogic {
 public:
  explicit ControlLogic(const Airframe& airframe);

  ControlOutput update(const ControlInput& input);
  void reset();

  const Airframe& airframe() const { return airframe_; }

 private:
  Airframe airframe_;
  Pid pitch_pid_;
  Pid roll_pid_;
  LowPassFilter pitch_filter_;
  LowPassFilter pitch_rate_filter_;
  LowPassFilter roll_filter_;
  LowPassFilter roll_rate_filter_;
  LowPassFilter yaw_rate_filter_;
  LowPassFilter speed_correction_;
  std::vector<RateLimiter> servo_targets_;
};

}  // namespace ornithopter
