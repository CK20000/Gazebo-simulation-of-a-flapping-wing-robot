#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/control.hpp"
#include "ornithopter/plugin_logic.hpp"

using namespace ornithopter;

TEST_CASE(control, low_pass_filter_step_response) {
  LowPassFilter filter(0.1);
  CHECK_NEAR(filter.update(0.0, 0.001), 0.0, 0.0);  // first sample initialises
  double value = 0.0;
  for (int step = 0; step < 100; ++step) {
    value = filter.update(1.0, 0.001);
  }
  CHECK_NEAR(value, 1.0 - std::exp(-1.0), 0.01);  // 63 % after one time constant
  filter.reset();
  CHECK_NEAR(filter.update(5.0, 0.001), 5.0, 0.0);
}

TEST_CASE(control, rate_limiter) {
  RateLimiter limiter(2.0, 0.0);
  double value = 0.0;
  for (int step = 0; step < 100; ++step) {
    value = limiter.update(1.0, 0.001);
  }
  CHECK_NEAR(value, 0.2, 1e-12);  // 2 units/s for 0.1 s
  for (int step = 0; step < 1000; ++step) {
    value = limiter.update(1.0, 0.001);
  }
  CHECK_NEAR(value, 1.0, 1e-12);
  CHECK_NEAR(RateLimiter(0.0, 0.0).update(3.0, 0.001), 3.0, 0.0);  // no limit configured
}

TEST_CASE(control, pid_terms_and_anti_windup) {
  PidGains gains;
  gains.kp = 2.0;
  gains.ki = 4.0;
  gains.kd = 0.5;
  gains.output_min = -1.0;
  gains.output_max = 1.0;
  gains.integral_limit = 0.6;
  Pid pid(gains);

  // Proportional and derivative-on-measurement.
  CHECK_NEAR(pid.update(0.1, 0.0, 0.0), 0.2, 1e-12);
  CHECK_NEAR(pid.update(0.1, 0.2, 0.0), 0.2 - 0.1, 1e-12);

  // Integral accumulates.
  pid.reset();
  double output = 0.0;
  for (int step = 0; step < 100; ++step) {
    output = pid.update(0.05, 0.0, 0.001);
  }
  CHECK_NEAR(pid.integral(), 4.0 * 0.05 * 0.1, 1e-9);
  CHECK_NEAR(output, 2.0 * 0.05 + 0.02, 1e-9);

  // Saturated output: the integral must not keep growing, and never exceeds its limit.
  pid.reset();
  for (int step = 0; step < 5000; ++step) {
    output = pid.update(2.0, 0.0, 0.001);
  }
  CHECK_NEAR(output, 1.0, 0.0);
  CHECK_NEAR(pid.integral(), 0.0, 1e-12);  // kp * error alone already saturates: nothing was integrated
  for (int step = 0; step < 5000; ++step) {
    pid.update(0.2, 0.0, 0.001);
  }
  CHECK(pid.integral() <= 0.6 + 1e-12);
  // After the error changes sign the output leaves saturation at once (no wind-up to unwind).
  CHECK(pid.update(-0.2, 0.0, 0.001) < 0.5);
}

TEST_CASE(control, stick_commands_are_cleaned_without_float_equality) {
  CHECK_NEAR(normaliseStickCommand(1.0), 1.0, 0.0);
  CHECK_NEAR(normaliseStickCommand(0.9999999), 0.9999999, 0.0);
  CHECK_NEAR(normaliseStickCommand(-7.0), -1.0, 0.0);
  CHECK_NEAR(normaliseStickCommand(std::nan("")), 0.0, 0.0);
  CHECK_NEAR(normaliseStickCommand(0.3), 0.3, 0.0);
}

namespace {

TailAxisInput levelInput() {
  TailAxisInput input;
  input.dt = 0.001;
  input.body_orientation = Quat::identity();
  return input;
}

}  // namespace

TEST_CASE(control, pitch_controller_uses_the_pitch_axis_and_both_tail_halves) {
  TailAxisConfig config = makePitchConfig();
  config.filter_time = 0.0;
  config.ki = 0.0;
  config.servo.slew_rate = 0.0;  // servo follows at once: easier to check signs
  TailAxisLogic logic(TailAxis::kPitch, config);

  // Nose below the setpoint: elevator must go trailing-edge-up on both halves.
  TailAxisInput low = levelInput();
  low.use_setpoint = true;
  low.setpoint = 0.2;
  const TailAxisOutput output = logic.update(low);
  CHECK(output.deflection_command > 0.0);
  CHECK(output.left_up_torque > 0.0);
  CHECK_NEAR(output.left_up_torque, output.right_up_torque, 1e-15);
  CHECK_NEAR(output.measured, 0.0, 1e-12);

  // Measured attitude follows a real nose-up rotation (negative rotation about body +y).
  TailAxisInput pitched = levelInput();
  pitched.body_orientation = Quat::fromRpy(0.0, -0.3, 0.0);
  pitched.use_setpoint = true;
  pitched.setpoint = 0.3;
  TailAxisLogic fresh(TailAxis::kPitch, config);
  CHECK_NEAR(fresh.update(pitched).measured, 0.3, 1e-12);
  // On the setpoint the tail sits at its trim deflection (the elevator of level flight), not at zero.
  CHECK_NEAR(fresh.update(pitched).deflection_command, config.trim_deflection, 1e-12);
  CHECK(config.trim_deflection > 0.0);

  // Rates: only rotation about the body pitch axis (y) is felt, with nose-up positive.
  const Quat attitude = Quat::fromRpy(0.4, -0.2, 1.0);
  TailAxisInput rolling = levelInput();
  rolling.body_orientation = attitude;
  rolling.body_angular_velocity = attitude.rotate(Vec3{3.0, 0.0, 0.0});  // pure roll rate
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, config).update(rolling).measured_rate, 0.0, 1e-12);
  TailAxisInput yawing = rolling;
  yawing.body_angular_velocity = attitude.rotate(Vec3{0.0, 0.0, 3.0});  // about the body up axis
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, config).update(yawing).measured_rate, 0.0, 1e-12);
  TailAxisInput pitching = rolling;
  pitching.body_angular_velocity = attitude.rotate(Vec3{0.0, -2.0, 0.0});  // nose going up
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, config).update(pitching).measured_rate, 2.0, 1e-12);
}

TEST_CASE(control, pitch_axis_holds_the_speed_by_raising_and_lowering_the_nose) {
  TailAxisConfig config = makePitchConfig();
  config.filter_time = 0.0;
  config.speed_filter_time = 0.0;  // no lag: the correction can be read off one update
  config.speed_reference = 10.0;
  config.speed_gain = 0.05;
  config.speed_range = 0.12;
  const auto setpoint_at = [&](const TailAxisConfig& axis_config, TailAxis axis, const TailAxisInput& input) {
    return TailAxisLogic(axis, axis_config).update(input).setpoint;
  };

  // Slower than the reference: nose down.  Faster: nose up.  At the reference: the trim attitude.
  TailAxisInput input = levelInput();
  input.body_linear_velocity = Vec3{9.0, 0.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint - 0.05, 1e-12);
  input.body_linear_velocity = Vec3{11.0, 0.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint + 0.05, 1e-12);
  input.body_linear_velocity = Vec3{10.0, 0.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint, 1e-12);
  // The change is bounded.
  input.body_linear_velocity = Vec3{6.0, 0.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint - config.speed_range, 1e-12);
  // Not flying yet (below half the reference, as during the launch): nothing is added.
  input.body_linear_velocity = Vec3{4.0, 0.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint, 1e-12);

  // It is the speed along the nose that counts, measured against the air.
  input.body_orientation = Quat::fromRpy(0.0, 0.0, kPi / 2.0);  // heading along world +y
  input.body_linear_velocity = Vec3{0.0, 9.0, 0.0};
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint - 0.05, 1e-12);
  TailAxisConfig windy = config;
  windy.wind = Vec3{0.0, -2.0, 0.0};  // a head wind of 2 m/s: airspeed 11 m/s
  CHECK_NEAR(setpoint_at(windy, TailAxis::kPitch, input), config.trim_setpoint + 0.05, 1e-12);

  // The stick adds to it (so a stick held back makes the bird slower, not stalled); an explicit attitude
  // setpoint replaces everything.
  input = levelInput();
  input.body_linear_velocity = Vec3{9.0, 0.0, 0.0};
  input.stick = 1.0;
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint + config.stick_range - 0.05, 1e-12);
  input.stick = 0.0;
  input.use_setpoint = true;
  input.setpoint = 0.2;
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), 0.2, 1e-12);

  // The roll axis has no speed hold, and a zero reference switches it off on the pitch axis.
  input = levelInput();
  input.body_linear_velocity = Vec3{9.0, 0.0, 0.0};
  TailAxisConfig roll = makeRollConfig();
  roll.speed_reference = 10.0;
  roll.speed_gain = 0.05;
  roll.speed_filter_time = 0.0;
  CHECK_NEAR(setpoint_at(roll, TailAxis::kRoll, input), roll.trim_setpoint, 1e-12);
  config.speed_reference = 0.0;
  CHECK_NEAR(setpoint_at(config, TailAxis::kPitch, input), config.trim_setpoint, 1e-12);

  // With its lag the correction comes in gradually (no step of the tail when the launch ends).
  TailAxisConfig lagged = makePitchConfig();
  lagged.speed_reference = 10.0;
  TailAxisLogic logic(TailAxis::kPitch, lagged);
  logic.update(levelInput());  // at rest before the launch
  TailAxisInput slow = levelInput();
  slow.body_linear_velocity = Vec3{9.0, 0.0, 0.0};
  const double first = logic.update(slow).setpoint;
  double later = first;
  for (int step = 0; step < 3000; ++step) {
    later = logic.update(slow).setpoint;
  }
  CHECK_VALUE(std::fabs(first - lagged.trim_setpoint) < 0.1 * lagged.speed_gain, first);
  CHECK_NEAR(later, lagged.trim_setpoint - lagged.speed_gain, 1e-3);
}

TEST_CASE(control, roll_controller_uses_the_roll_axis_and_opposite_tail_halves) {
  TailAxisConfig config = makeRollConfig();
  config.filter_time = 0.0;
  config.ki = 0.0;
  config.servo.slew_rate = 0.0;

  // Wings level, bank to the right wanted: right half up, left half down.
  TailAxisInput level = levelInput();
  level.use_setpoint = true;
  level.setpoint = 0.2;
  const TailAxisOutput right = TailAxisLogic(TailAxis::kRoll, config).update(level);
  CHECK(right.deflection_command > 0.0);
  CHECK(right.right_up_torque > 0.0);
  CHECK_NEAR(right.left_up_torque, -right.right_up_torque, 1e-15);

  // The mirrored request gives exactly the mirrored command (symmetric roll authority).
  level.setpoint = -0.2;
  const TailAxisOutput left = TailAxisLogic(TailAxis::kRoll, config).update(level);
  CHECK_NEAR(left.deflection_command, -right.deflection_command, 1e-15);
  CHECK_NEAR(left.right_up_torque, -right.right_up_torque, 1e-15);

  // Measured bank angle and rate come from the roll axis (body x).
  const Quat attitude = Quat::fromRpy(0.25, -0.1, 0.6);
  TailAxisInput banked = levelInput();
  banked.body_orientation = attitude;
  banked.body_angular_velocity = attitude.rotate(Vec3{1.5, 0.0, 0.0});
  const TailAxisOutput measured = TailAxisLogic(TailAxis::kRoll, config).update(banked);
  CHECK_NEAR(measured.measured, 0.25, 1e-12);
  CHECK_NEAR(measured.measured_rate, 1.5, 1e-12);
  banked.body_angular_velocity = attitude.rotate(Vec3{0.0, 2.0, 0.0});  // pure pitch rate
  CHECK_NEAR(TailAxisLogic(TailAxis::kRoll, config).update(banked).measured_rate, 0.0, 1e-12);
}

TEST_CASE(control, tail_servo_drives_the_surface_to_the_command) {
  TailAxisConfig config = makePitchConfig();
  TailAxisLogic logic(TailAxis::kPitch, config);
  // Direct mode: no attitude feedback, the tail goes to the requested deflection.
  double angle = 0.0;
  double rate = 0.0;
  const double inertia = 1.5e-4;  // tail half about its hinge, with added mass [kg m^2]
  const double dt = 0.001;
  for (int step = 0; step < 1500; ++step) {
    TailAxisInput input = levelInput();
    input.direct = true;
    input.direct_deflection = 0.2;
    input.left_up_angle = angle;
    input.left_up_rate = rate;
    input.right_up_angle = angle;
    input.right_up_rate = rate;
    const TailAxisOutput output = logic.update(input);
    CHECK(std::fabs(output.left_up_torque) <= config.servo.torque_limit + 1e-12);
    rate += output.left_up_torque / inertia * dt;
    angle += rate * dt;
  }
  CHECK_NEAR(angle, 0.2, 0.01);
  CHECK(std::fabs(rate) < 0.2);

  // Requests beyond the authority of the axis are clipped.
  TailAxisInput input = levelInput();
  input.direct = true;
  input.direct_deflection = 5.0;
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, config).update(input).deflection_command, config.max_deflection, 1e-12);
}

TEST_CASE(control, legacy_stick_maps_to_attitude_setpoints) {
  TailAxisConfig pitch = makePitchConfig();
  TailAxisInput input = levelInput();
  input.stick = 1.0;
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, pitch).update(input).setpoint, pitch.trim_setpoint + pitch.stick_range, 1e-12);
  input.stick = -1.0;
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, pitch).update(input).setpoint, pitch.trim_setpoint - pitch.stick_range, 1e-12);
  input.stick = 0.0;
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, pitch).update(input).setpoint, pitch.trim_setpoint, 1e-12);
  pitch.stick_sign = -1.0;
  input.stick = 1.0;
  CHECK_NEAR(TailAxisLogic(TailAxis::kPitch, pitch).update(input).setpoint, pitch.trim_setpoint - pitch.stick_range, 1e-12);

  // Pitch and roll together never ask for more than the tail joints allow (+/-0.52 rad).
  CHECK(makePitchConfig().max_deflection + makeRollConfig().max_deflection <= 0.52 + 1e-12);
}

TEST_CASE(control, height_controller_drives_the_flapping_frequency) {
  FlappingConfig config;
  config.height.rate_filter_time = 0.0;
  const double trim = config.height.trim_frequency;

  FlappingInput input;
  input.dt = 0.001;
  input.height = 5.0;
  input.height_hold = true;
  input.height_setpoint = 6.0;  // too low -> flap faster
  CHECK(FlappingLogic(config).update(input).frequency_setpoint > trim);
  input.height_setpoint = 4.0;  // too high -> flap slower
  CHECK(FlappingLogic(config).update(input).frequency_setpoint < trim);
  input.height_setpoint = 5.0;
  input.vertical_speed = 1.0;   // climbing through the setpoint -> damp
  CHECK(FlappingLogic(config).update(input).frequency_setpoint < trim);

  // The command always stays inside 0 .. max_frequency.
  input.vertical_speed = 0.0;
  input.height_setpoint = 500.0;
  CHECK(FlappingLogic(config).update(input).frequency_setpoint <= config.drive.speed.max_frequency + 1e-12);
  input.height_setpoint = -500.0;
  CHECK(FlappingLogic(config).update(input).frequency_setpoint >= 0.0);

  // Manual mode passes the commanded frequency through (clamped), whatever its value.
  FlappingInput manual;
  manual.dt = 0.001;
  manual.height = 5.0;
  manual.frequency_command = 3.3;
  CHECK_NEAR(FlappingLogic(config).update(manual).frequency_setpoint, 3.3, 1e-12);
  manual.frequency_command = 0.4;
  CHECK_NEAR(FlappingLogic(config).update(manual).frequency_setpoint, 0.4, 1e-12);
  manual.frequency_command = config.drive.speed.max_frequency + 1.7;
  CHECK_NEAR(FlappingLogic(config).update(manual).frequency_setpoint, config.drive.speed.max_frequency, 1e-12);
  manual.frequency_command = std::nan("");
  CHECK_NEAR(FlappingLogic(config).update(manual).frequency_setpoint, 0.0, 0.0);

  // Close to the ground the motor is switched off (the original "shutdown" rule).
  manual.frequency_command = 5.0;
  manual.height = 0.05;
  const FlappingOutput grounded = FlappingLogic(config).update(manual);
  CHECK(!grounded.motor_enabled);
  CHECK_NEAR(grounded.sample.voltage, 0.0, 0.0);
  config.ground_cutoff = false;
  CHECK(FlappingLogic(config).update(manual).motor_enabled);
}

TEST_CASE(control, newest_pilot_command_selects_manual_or_height_hold) {
  FlappingCommandState commands(true, 0.05);
  FlappingInput input;

  // Nothing commanded yet: manual mode at 0 Hz.
  commands.apply(0.0, 1.0, input);
  CHECK(!input.height_hold);
  CHECK_NEAR(input.frequency_command, 0.0, 0.0);

  // Start: the height is captured a moment later (the bird has reached its start pose by then).
  commands.onStart(10.0);
  commands.apply(10.01, 1.0, input);
  CHECK(!input.height_hold);
  commands.apply(10.06, 2.0, input);
  CHECK(input.height_hold);
  CHECK_NEAR(input.height_setpoint, 2.0, 0.0);
  commands.apply(11.0, 1.5, input);          // the setpoint stays where it was captured
  CHECK_NEAR(input.height_setpoint, 2.0, 0.0);

  // A manual frequency takes over ...
  commands.onFrequency(4.5);
  commands.apply(11.1, 1.5, input);
  CHECK(!input.height_hold);
  CHECK_NEAR(input.frequency_command, 4.5, 0.0);

  // ... and an explicit height setpoint switches back to the height controller.
  commands.onHeightSetpoint(7.0);
  commands.apply(11.2, 1.5, input);
  CHECK(input.height_hold);
  CHECK_NEAR(input.height_setpoint, 7.0, 0.0);

  // Not-a-number commands are ignored / treated as zero.
  commands.onHeightSetpoint(std::nan(""));
  commands.apply(11.3, 1.5, input);
  CHECK_NEAR(input.height_setpoint, 7.0, 0.0);
  commands.onFrequency(std::nan(""));
  commands.apply(11.4, 1.5, input);
  CHECK_NEAR(input.frequency_command, 0.0, 0.0);

  // With the option switched off the start command does not engage the height hold.
  FlappingCommandState plain(false);
  FlappingInput other;
  plain.onStart(0.0);
  plain.apply(1.0, 3.0, other);
  CHECK(!other.height_hold);
}

TEST_CASE(control, pitch_stick_commands_climb_and_descent_while_the_height_is_held) {
  FlappingConfig config;
  config.height.rate_filter_time = 0.0;
  config.height.climb_slew = 0.0;  // the commanded rate follows the stick at once (the slew is tested below)
  const double trim = config.height.trim_frequency;
  const double damping = config.height.kd;
  const double feedforward = config.height.climb_feedforward;
  const double rate_up = config.height.climb_rate_up;
  const double rate_down = config.height.climb_rate_down;
  const double lead = config.height.capture_lead_time;
  REQUIRE(rate_up > 0.0 && rate_down > 0.0);

  FlappingInput input;
  input.dt = 0.001;
  input.height = 5.0;
  input.height_hold = true;
  input.height_setpoint = 5.0;

  // Stick centred: nothing changes, the height to hold is passed through.
  const FlappingOutput level = FlappingLogic(config).update(input);
  CHECK_NEAR(level.frequency_setpoint, trim, 1e-12);
  CHECK_NEAR(level.height_setpoint, 5.0, 0.0);
  CHECK_NEAR(level.climb_rate_command, 0.0, 0.0);

  // A quarter of the stick back: a quarter of the climb rate.  The bird does not climb yet, so the
  // frequency is raised for the rate (feed-forward) and for the missing climb (damping term).
  input.climb_stick = 0.25;
  const double command = 0.25 * rate_up;
  const FlappingOutput pulling = FlappingLogic(config).update(input);
  CHECK_NEAR(pulling.climb_rate_command, command, 1e-12);
  CHECK_NEAR(pulling.frequency_setpoint, trim + (damping + feedforward) * command, 1e-9);
  CHECK_NEAR(pulling.height_setpoint, 5.0, 0.0);
  // Climbing at the commanded rate: only the feed-forward is left.
  input.vertical_speed = command;
  CHECK_NEAR(FlappingLogic(config).update(input).frequency_setpoint, trim + feedforward * command, 1e-9);

  // Full stick asks for more than the drive has: the frequency stops at its ceiling.
  input.vertical_speed = 0.0;
  input.climb_stick = 1.0;
  CHECK_NEAR(FlappingLogic(config).update(input).frequency_setpoint, config.drive.speed.max_frequency, 1e-12);

  // Stick forward: descent, slower flapping.
  input.climb_stick = -0.5;
  const FlappingOutput pushing = FlappingLogic(config).update(input);
  CHECK_NEAR(pushing.climb_rate_command, -0.5 * rate_down, 1e-12);
  CHECK_NEAR(pushing.frequency_setpoint, trim - (damping + feedforward) * 0.5 * rate_down, 1e-9);

  // Close to its floor a descent fades out (height above the floor / 1.5 s), and at the floor it ends.
  REQUIRE(config.height.descent_floor > 0.0);
  input.climb_stick = -1.0;
  input.height = config.height.descent_floor + 0.3;
  input.height_setpoint = input.height;
  CHECK_NEAR(FlappingLogic(config).update(input).climb_rate_command, -0.3 / 1.5, 1e-12);
  input.height = config.height.descent_floor - 0.2;
  input.height_setpoint = input.height;
  CHECK_NEAR(FlappingLogic(config).update(input).climb_rate_command, 0.0, 0.0);
  FlappingConfig no_floor = config;
  no_floor.height.descent_floor = 0.0;
  CHECK_NEAR(FlappingLogic(no_floor).update(input).climb_rate_command, -rate_down, 1e-12);
  input.height = 5.0;
  input.height_setpoint = 5.0;

  // While the stick is deflected the height to hold follows the bird ...
  FlappingLogic logic(config);
  input.climb_stick = 1.0;
  input.height = 6.0;
  input.vertical_speed = 0.8;
  CHECK_NEAR(logic.update(input).height_setpoint, 6.0, 0.0);
  input.height = 7.0;
  CHECK_NEAR(logic.update(input).height_setpoint, 7.0, 0.0);
  // ... and when it is let go the bird holds where it comes to rest: a little further along its climb.
  input.climb_stick = 0.0;
  const FlappingOutput released = logic.update(input);
  CHECK_NEAR(released.height_setpoint, 7.0 + 0.8 * lead, 1e-12);
  CHECK_NEAR(released.climb_rate_command, 0.0, 0.0);
  // From the next step on the height of the caller stands (it has taken the returned one over).
  input.height_setpoint = released.height_setpoint;
  CHECK_NEAR(logic.update(input).height_setpoint, released.height_setpoint, 0.0);

  // Without height hold the stick does not touch the flapping frequency ...
  FlappingInput manual;
  manual.dt = 0.001;
  manual.height = 5.0;
  manual.frequency_command = 6.0;
  manual.climb_stick = 1.0;
  const FlappingOutput by_hand = FlappingLogic(config).update(manual);
  CHECK_NEAR(by_hand.frequency_setpoint, 6.0, 1e-12);
  CHECK_NEAR(by_hand.climb_rate_command, 0.0, 0.0);

  // ... and with the climb rates set to zero it does not move the height either.
  config.height.climb_rate_up = 0.0;
  config.height.climb_rate_down = 0.0;
  input.height_setpoint = 5.0;
  input.height = 5.0;
  input.vertical_speed = 0.0;
  for (double stick : {1.0, -1.0}) {
    input.climb_stick = stick;
    const FlappingOutput off = FlappingLogic(config).update(input);
    CHECK_NEAR(off.frequency_setpoint, trim, 1e-12);
    CHECK_NEAR(off.height_setpoint, 5.0, 0.0);
    CHECK_NEAR(off.climb_rate_command, 0.0, 0.0);
  }
}

TEST_CASE(control, commanded_climb_rate_follows_the_stick_at_its_slew_rate) {
  FlappingConfig config;
  config.height.rate_filter_time = 0.0;
  config.height.climb_rate_up = 1.0;
  config.height.climb_slew = 2.0;  // m/s^2: 0.002 m/s per millisecond step
  FlappingLogic logic(config);

  FlappingInput input;
  input.dt = 0.001;
  input.height = 5.0;
  input.height_hold = true;
  input.height_setpoint = 5.0;

  // Pulled: the commanded rate builds up and reaches the full rate after half a second.
  input.climb_stick = 1.0;
  CHECK_NEAR(logic.update(input).climb_rate_command, 0.002, 1e-12);
  for (int step = 0; step < 600; ++step) {
    logic.update(input);
  }
  CHECK_NEAR(logic.update(input).climb_rate_command, 1.0, 1e-12);

  // Let go: the rate runs out at the same slew, and the height to hold keeps following the bird ...
  input.climb_stick = 0.0;
  input.height = 8.0;
  input.vertical_speed = 0.4;
  FlappingOutput output = logic.update(input);
  CHECK_NEAR(output.climb_rate_command, 0.998, 1e-9);
  CHECK_NEAR(output.height_setpoint, 8.0, 0.0);
  int updates = 1;
  while (std::fabs(output.climb_rate_command) > 1e-9 && updates < 2000) {
    output = logic.update(input);
    ++updates;
  }
  CHECK_VALUE(updates > 400 && updates < 600, updates);
  // ... until the command is back at zero: then the bird is caught a little further along its climb.
  CHECK_NEAR(output.height_setpoint, 8.0 + 0.4 * config.height.capture_lead_time, 1e-12);

  // Switching the height hold off forgets a running command.
  input.climb_stick = 1.0;
  logic.update(input);
  CHECK(std::fabs(logic.update(input).climb_rate_command) > 0.0);
  input.height_hold = false;
  CHECK_NEAR(logic.update(input).climb_rate_command, 0.0, 0.0);
  input.height_hold = true;
  CHECK_NEAR(logic.update(input).climb_rate_command, 0.002, 1e-12);
}

TEST_CASE(control, command_state_takes_over_the_height_moved_by_the_stick) {
  FlappingCommandState commands(true, 0.05);
  FlappingInput input;

  commands.onHeightMoved(3.0);  // nothing is held yet: ignored
  commands.apply(0.0, 1.0, input);
  CHECK(!input.height_hold);

  commands.onHeightSetpoint(7.0);
  commands.onHeightMoved(9.5);  // the stick moved the height that is held
  commands.apply(0.1, 1.0, input);
  CHECK(input.height_hold);
  CHECK_NEAR(input.height_setpoint, 9.5, 0.0);
  commands.onHeightMoved(std::nan(""));
  commands.apply(0.2, 1.0, input);
  CHECK_NEAR(input.height_setpoint, 9.5, 0.0);

  commands.onHeightSetpoint(4.0);  // an explicit height from the pilot always wins
  commands.apply(0.3, 1.0, input);
  CHECK_NEAR(input.height_setpoint, 4.0, 0.0);

  commands.onFrequency(4.5);
  commands.onHeightMoved(2.0);  // flapping by hand: ignored, the mode does not change
  commands.apply(0.4, 1.0, input);
  CHECK(!input.height_hold);
  CHECK_NEAR(input.frequency_command, 4.5, 0.0);
}
