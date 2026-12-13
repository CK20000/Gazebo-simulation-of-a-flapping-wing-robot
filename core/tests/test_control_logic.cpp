#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/aero_logic.hpp"
#include "ornithopter/control_logic.hpp"
#include "ornithopter/drive_logic.hpp"
#include "test_support.hpp"

using namespace ornithopter;

TEST_CASE(control, mixer_signs_and_servo_torques) {
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  ControlLogic control(airframe);
  ControlInput input;
  input.joint_angle.assign(airframe.dofCount(), 0.0);
  input.joint_rate.assign(airframe.dofCount(), 0.0);
  input.direct = true;
  input.elevator = 0.1;
  input.roll = 0.05;
  ControlOutput output;
  for (int k = 0; k < 200; ++k) {  // let the slew-rate limiter reach the target
    output = control.update(input);
  }
  // bird2: left tail = elevator - roll, right tail = elevator + roll (trailing edge up positive).
  CHECK_NEAR(output.deflection_target[0], 0.05, 1e-12);
  CHECK_NEAR(output.deflection_target[1], 0.15, 1e-12);
  // The tail joints have up_sign -1: a positive deflection needs a negative joint torque.
  CHECK(output.joint_torque[0] < 0.0);
  CHECK(output.joint_torque[1] < 0.0);
  CHECK(std::fabs(output.joint_torque[1]) > std::fabs(output.joint_torque[0]));
}

TEST_CASE(control, attitude_loops_push_the_right_way) {
  const Airframe airframe = airframeFromJson(test_support::conventionalOrnithopter());
  ControlLogic control(airframe);
  ControlInput input;
  input.joint_angle.assign(airframe.dofCount(), 0.0);
  input.joint_rate.assign(airframe.dofCount(), 0.0);
  // Nose 10 deg too low: up elevator.  Yawing to the left: right rudder from the yaw damper.
  Airframe damped = airframe;
  damped.controller.yaw.damper_gain = 0.2;
  ControlLogic yaw_control(damped);
  input.body_orientation = Quat::fromRpy(0.0, degToRad(10.0), 0.0);  // nose down
  input.body_angular_velocity = Vec3{0.0, 0.0, 1.0};                  // yawing left
  ControlOutput output;
  for (int k = 0; k < 300; ++k) {
    output = yaw_control.update(input);
  }
  CHECK(output.pitch.command > 0.0);
  CHECK(output.yaw.command < 0.0);
  // Elevator joint (up_sign +1): positive torque raises the trailing edge.
  CHECK(output.deflection_target[0] > 0.0);
  CHECK(output.joint_torque[0] > 0.0);
  // Rudder joint (up_sign -1): trailing edge to the right = negative deflection = positive joint torque.
  CHECK(output.deflection_target[1] < 0.0);
  CHECK(output.joint_torque[1] > 0.0);
}

TEST_CASE(control, height_controller_and_pilot_commands) {
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  DriveLogic drive(airframe);
  PilotCommandState pilot(true, 0.05);
  pilot.onStart(0.0);
  DriveInput input;
  input.joint_angle.assign(airframe.dofCount(), 0.0);
  input.joint_rate.assign(airframe.dofCount(), 0.0);
  input.height = 2.0;
  pilot.apply(0.1, 2.0, input);
  CHECK(input.height_hold);
  CHECK_NEAR(input.height_setpoint, 2.0, 1e-12);
  // Below the held height the frequency rises above the trim frequency.
  input.height = 1.5;
  DriveOutput output;
  for (int k = 0; k < 500; ++k) {
    input.time = k * 0.001;
    output = drive.update(input);
  }
  CHECK(output.frequency_setpoint > airframe.controller.height.trim_frequency);
  // A manual frequency ends the height hold.
  pilot.onFrequency(5.0);
  pilot.apply(1.0, 1.5, input);
  CHECK(!input.height_hold);
  CHECK_NEAR(input.frequency_command, 5.0, 1e-12);
  // Close to the ground the motor is switched off.
  input.height = 0.05;
  input.height_hold = false;
  CHECK(!drive.update(input).motor_enabled);
}

TEST_CASE(control, joints_are_measured_from_link_states) {
  const Airframe airframe = airframeFromJson(test_support::conventionalOrnithopter());
  std::vector<LinkState> links(airframe.links.size());
  const Quat body = Quat::fromRpy(0.1, -0.2, 0.3);
  links[0].orientation = body;
  links[0].angular_velocity = Vec3{0.3, 0.1, -0.2};
  std::vector<double> expected(airframe.dofCount(), 0.0);
  for (std::size_t k = 1; k < airframe.links.size(); ++k) {
    const AirframeLink& link = airframe.links[k];
    const double angle = 0.1 * static_cast<double>(k);
    expected[static_cast<std::size_t>(link.dof)] = angle;
    links[k].orientation = body * link.joint_pose.orientation * Quat::fromAxisAngle(link.axis, angle);
    links[k].angular_velocity = links[0].angular_velocity + links[k].orientation.rotate(link.axis) * (2.0 * angle);
  }
  std::vector<double> angle;
  std::vector<double> rate;
  measureJoints(airframe, links, angle, rate);
  for (std::size_t dof = 0; dof < expected.size(); ++dof) {
    CHECK_NEAR(angle[dof], expected[dof], 1e-9);
    CHECK_NEAR(rate[dof], 2.0 * expected[dof], 1e-9);
  }
}
