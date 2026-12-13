#include "mini_test.hpp"

#include <algorithm>

#include "ornithopter/crank_rocker.hpp"
#include "ornithopter/drive.hpp"
#include "ornithopter/math.hpp"

using namespace ornithopter;

// ------------------------------------------------------------------------------------------ crank-rocker

TEST_CASE(crank_rocker, design_gives_the_requested_symmetric_stroke) {
  const CrankRockerGeometry geometry = CrankRocker::designSymmetric(0.35, 0.005, 0.016);
  const CrankRocker mechanism(geometry);
  CHECK_NEAR(mechanism.amplitude(), 0.35, 1e-9);

  double lowest = 1e9;
  double highest = -1e9;
  for (int k = 0; k < 7200; ++k) {
    const double angle = mechanism.rockerAngle(kTwoPi * k / 7200.0);
    lowest = std::min(lowest, angle);
    highest = std::max(highest, angle);
  }
  CHECK_NEAR(highest, 0.35, 1e-5);
  CHECK_NEAR(lowest, -0.35, 1e-5);
  CHECK_VALUE(radToDeg(mechanism.minTransmissionAngle()) > 40.0, radToDeg(mechanism.minTransmissionAngle()));
  // The default geometry of the library is this design.
  const CrankRockerGeometry defaults;
  CHECK_NEAR(defaults.coupler_length, geometry.coupler_length, 2e-6);
  CHECK_NEAR(defaults.ground_length, geometry.ground_length, 2e-6);
}

TEST_CASE(crank_rocker, ratio_is_the_derivative_of_the_rocker_angle) {
  const CrankRocker mechanism(CrankRocker::designSymmetric(0.35, 0.005, 0.016));
  const double step = 1e-6;
  double integral = 0.0;
  const int samples = 720;
  for (int k = 0; k < samples; ++k) {
    const double crank = kTwoPi * (k + 0.5) / samples;
    const double numeric = (mechanism.rockerAngle(crank + step) - mechanism.rockerAngle(crank - step)) / (2.0 * step);
    CHECK_NEAR(mechanism.ratio(crank), numeric, 1e-6);
    const double numeric_derivative = (mechanism.ratio(crank + 1e-4) - mechanism.ratio(crank - 1e-4)) / 2e-4;
    CHECK_NEAR(mechanism.ratioDerivative(crank), numeric_derivative, 1e-9);
    integral += mechanism.ratio(crank) * kTwoPi / samples;
  }
  CHECK_NEAR(integral, 0.0, 1e-6);  // the rocker returns to where it started after one revolution
  CHECK(std::fabs(mechanism.ratio(1.0)) < 0.5);  // the linkage gears the motion down
}

TEST_CASE(crank_rocker, motion_is_continuous_and_periodic) {
  const CrankRocker mechanism(CrankRocker::designSymmetric(0.35, 0.005, 0.016));
  CHECK_NEAR(mechanism.rockerAngle(0.0), mechanism.rockerAngle(kTwoPi), 1e-12);
  CHECK_NEAR(mechanism.rockerAngle(-1e-7), mechanism.rockerAngle(1e-7), 1e-6);
  CHECK_NEAR(mechanism.rockerAngle(1.3), mechanism.rockerAngle(1.3 + 5.0 * kTwoPi), 1e-9);
  // Nearly sinusoidal: up and down strokes take about half a revolution each.
  int rising = 0;
  for (int k = 0; k < 3600; ++k) {
    if (mechanism.ratio(kTwoPi * k / 3600.0) > 0.0) {
      ++rising;
    }
  }
  CHECK_VALUE(rising > 1600 && rising < 2000, rising);
}

TEST_CASE(crank_rocker, crank_angle_lookup_and_bad_geometry) {
  const CrankRocker mechanism(CrankRocker::designSymmetric(0.35, 0.005, 0.016));
  for (double wanted : {-0.3, -0.1, 0.0, 0.2, 0.34}) {
    CHECK_NEAR(mechanism.rockerAngle(mechanism.crankAngleNear(wanted)), wanted, 0.005);
  }
  CrankRockerGeometry impossible;
  impossible.crank_radius = 0.05;  // longer than the lever: cannot rotate fully
  CHECK_THROWS(CrankRocker(impossible));
  CHECK_THROWS(CrankRocker::designSymmetric(0.35, 0.01, 0.016));  // lever swing shorter than the crank
  CHECK_THROWS(CrankRocker::designSymmetric(-0.1, 0.005, 0.016));
}

// ------------------------------------------------------------------------------------------------- motor

TEST_CASE(flap_drive, motor_model_limits) {
  MotorParams motor;
  motor.current_limit = 1000.0;
  // Stall: current = V/R, no friction at zero speed.
  const MotorOutput stall = evaluateMotor(motor, motor.supply_voltage, 0.0);
  CHECK_NEAR(stall.current, motor.supply_voltage / motor.winding_resistance, 1e-9);
  CHECK_NEAR(stall.crank_torque,
             motor.gear_ratio * motor.gear_efficiency * motor.torque_constant * stall.current, 1e-9);

  // Above the no-load speed the back-EMF exceeds the supply: no current without regeneration.
  const double no_load_crank_speed = motor.supply_voltage / (motor.torque_constant * motor.gear_ratio);
  const MotorOutput overspeed = evaluateMotor(motor, motor.supply_voltage, 1.2 * no_load_crank_speed);
  CHECK_NEAR(overspeed.current, 0.0, 1e-12);
  CHECK(overspeed.crank_torque < 0.0);  // only friction is left, and it brakes

  motor.allow_regeneration = true;
  CHECK(evaluateMotor(motor, motor.supply_voltage, 1.2 * no_load_crank_speed).current < 0.0);

  motor.current_limit = 5.0;
  CHECK_NEAR(evaluateMotor(motor, motor.supply_voltage, 0.0).current, 5.0, 1e-12);
  CHECK_NEAR(evaluateMotor(motor, 0.0, 0.0).crank_torque, 0.0, 1e-12);
}

// ------------------------------------------------------------------------------------------- flap drive

namespace {

// Two test wings: plain inertias with viscous damping, integrated like a simulator would.
struct TestWings {
  double inertia{0.0020};
  double damping{0.02};
  WingState left{};
  WingState right{};

  void step(const DriveSample& sample, double dt) {
    advance(left, sample.left_up_torque, dt);
    advance(right, sample.right_up_torque, dt);
  }

  void advance(WingState& wing, double torque, double dt) const {
    const double acceleration = (torque - damping * wing.up_rate) / inertia;
    wing.up_rate += acceleration * dt;
    wing.up_angle += wing.up_rate * dt;
  }
};

}  // namespace

TEST_CASE(flap_drive, reaches_the_commanded_frequency_and_stroke) {
  for (double frequency : {2.0, 4.0, 6.0}) {
    FlapDrive drive{FlapDriveParams{}};
    TestWings wings;
    const double dt = 0.001;
    double time = 0.0;
    double highest = -1.0;
    double lowest = 1.0;
    double tracking_error = 0.0;
    std::vector<WingbeatDriveSummary> beats;
    for (int step = 0; step < 6000; ++step) {
      const DriveSample& sample = drive.update(time, dt, frequency, true, wings.left, wings.right);
      wings.step(sample, dt);
      time += dt;
      if (drive.wingbeatCompleted() && time > 3.0) {
        beats.push_back(drive.lastWingbeat());
      }
      if (time > 3.0) {
        highest = std::max(highest, wings.left.up_angle);
        lowest = std::min(lowest, wings.left.up_angle);
        tracking_error = std::max(tracking_error, std::fabs(sample.wing_angle_demand - wings.left.up_angle));
      }
    }
    REQUIRE(beats.size() >= 4);
    double mean_frequency = 0.0;
    for (const WingbeatDriveSummary& beat : beats) {
      mean_frequency += beat.frequency / static_cast<double>(beats.size());
      CHECK(beat.motor_torque_mean > 0.0);
      CHECK(beat.motor_torque_rms >= beat.motor_torque_mean - 1e-12);
      CHECK(beat.motor_torque_peak >= beat.motor_torque_rms - 1e-12);
      CHECK(beat.electrical_power_mean >= beat.mechanical_power_mean - 1e-9);
    }
    CHECK_NEAR(mean_frequency, frequency, 0.03 * frequency);
    CHECK_NEAR(highest, 0.35, 0.03);
    CHECK_NEAR(lowest, -0.35, 0.03);
    CHECK_VALUE(tracking_error < 0.03, tracking_error);
    // Both wings are driven identically.
    CHECK_NEAR(wings.left.up_angle, wings.right.up_angle, 1e-12);
  }
}

TEST_CASE(flap_drive, starts_without_a_jerk_and_respects_limits) {
  FlapDriveParams params;
  FlapDrive drive{params};
  TestWings wings;
  const DriveSample& first = drive.update(0.0, 0.001, 5.0, true, wings.left, wings.right);
  CHECK(std::fabs(first.left_up_torque) < 0.05);  // crank synchronised with wings at rest
  CHECK(first.voltage >= 0.0 && first.voltage <= params.motor.supply_voltage);

  // Wings held far away from where the linkage wants them: the pushrod torque saturates.
  WingState stuck;
  stuck.up_angle = 0.4;
  double time = 0.001;
  double largest = 0.0;
  for (int step = 0; step < 500; ++step) {
    const DriveSample& sample = drive.update(time, 0.001, 5.0, true, stuck, stuck);
    largest = std::max(largest, std::fabs(sample.left_up_torque));
    CHECK(sample.voltage >= 0.0 && sample.voltage <= params.motor.supply_voltage + 1e-12);
    CHECK(sample.current <= params.motor.current_limit + 1e-12);
    time += 0.001;
  }
  CHECK(largest <= params.linkage.coupling_torque_limit + 1e-12);
}

TEST_CASE(flap_drive, motor_off_lets_the_wings_come_to_rest) {
  FlapDrive drive{FlapDriveParams{}};
  TestWings wings;
  const double dt = 0.001;
  double time = 0.0;
  for (int step = 0; step < 3000; ++step) {
    wings.step(drive.update(time, dt, 5.0, true, wings.left, wings.right), dt);
    time += dt;
  }
  CHECK(drive.sample().crank_speed > kTwoPi * 4.0);
  for (int step = 0; step < 6000; ++step) {
    const DriveSample& sample = drive.update(time, dt, 5.0, false, wings.left, wings.right);
    CHECK_NEAR(sample.voltage, 0.0, 0.0);
    wings.step(sample, dt);
    time += dt;
  }
  CHECK_VALUE(std::fabs(drive.sample().crank_speed) < 1.0, drive.sample().crank_speed);
  CHECK(std::fabs(wings.left.up_rate) < 0.5);

  // Commands below the minimum frequency also mean "off".
  FlapDrive idle{FlapDriveParams{}};
  TestWings idle_wings;
  const DriveSample& sample = idle.update(0.0, dt, 0.05, true, idle_wings.left, idle_wings.right);
  CHECK_NEAR(sample.voltage, 0.0, 0.0);
  CHECK_NEAR(sample.target_frequency, 0.0, 0.0);
}

TEST_CASE(flap_drive, frequency_changes_are_rate_limited_and_bounded) {
  FlapDriveParams params;
  FlapDrive drive{params};
  TestWings wings;
  const double dt = 0.001;
  double time = 0.0;
  for (int step = 0; step < 500; ++step) {
    wings.step(drive.update(time, dt, 50.0, true, wings.left, wings.right), dt);
    time += dt;
  }
  // After 0.5 s the target has moved by slew * time, and never beyond the maximum.
  CHECK_NEAR(drive.sample().target_frequency, params.speed.frequency_slew * 0.5, 1e-6);
  for (int step = 0; step < 3000; ++step) {
    wings.step(drive.update(time, dt, 50.0, true, wings.left, wings.right), dt);
    time += dt;
  }
  CHECK_NEAR(drive.sample().target_frequency, params.speed.max_frequency, 1e-9);
  // Not-a-number commands are treated as zero.
  FlapDrive other{params};
  const DriveSample& sample = other.update(0.0, dt, std::nan(""), true, WingState{}, WingState{});
  CHECK_NEAR(sample.target_frequency, 0.0, 0.0);
}

TEST_CASE(crank_rocker, design_for_hinge_supports_every_amplitude) {
  // The default lengths reproduce the 5 mm crank of the original +/-0.35 rad stroke.
  const CrankRockerGeometry standard = CrankRocker::designForHinge(0.35, 0.016, 0.03365);
  CHECK_NEAR(standard.crank_radius, 0.005, 2e-6);
  CHECK_NEAR(standard.coupler_length, 0.036923, 2e-6);

  // Any stroke can be built on the same hinge distance: a smaller stroke takes a smaller crank.
  double previous_radius = 0.0;
  for (double amplitude : {0.05, 0.20, 0.30, 0.35, 0.45, 0.80, 1.20}) {
    const CrankRockerGeometry geometry = CrankRocker::designForHinge(amplitude, 0.016, 0.03365);
    const CrankRocker mechanism(geometry);  // throws when it is not a crank-rocker
    CHECK_NEAR(mechanism.amplitude(), amplitude, 1e-9);
    CHECK(geometry.crank_radius > previous_radius);
    previous_radius = geometry.crank_radius;
    double highest = -10.0;
    double lowest = 10.0;
    for (int k = 0; k < 720; ++k) {
      const double angle = mechanism.rockerAngle(kTwoPi * k / 720.0);
      highest = std::max(highest, angle);
      lowest = std::min(lowest, angle);
    }
    CHECK_NEAR(highest, amplitude, 1e-4);
    CHECK_NEAR(lowest, -amplitude, 1e-4);
  }
  CHECK_THROWS(CrankRocker::designForHinge(0.0, 0.016, 0.03365));
  CHECK_THROWS(CrankRocker::designForHinge(1.6, 0.016, 0.03365));
  CHECK_THROWS(CrankRocker::designForHinge(0.35, 0.016, -1.0));
}

namespace {

// Wings on a fuselage that is free to roll: the fuselage has about 1/50 of the roll inertia of
// the wing pair, as on bird2.  Returns the largest difference between the two wing angles.
double largestWingDifference(const FlapDriveParams& params, double duration) {
  const double body_inertia = 5.8e-5;
  const double wing_inertia = 1.39e-3;
  const double dt = 0.001;
  FlapDrive drive{params};
  double body_angle = 0.0;
  double body_rate = 0.0;
  double left_angle = 0.01;  // absolute roll angles; the left wing starts 0.01 rad off
  double left_rate = 0.0;
  double right_angle = 0.0;
  double right_rate = 0.0;
  double largest = 0.0;
  double time = 0.0;
  while (time < duration) {
    // "Up" is a positive rotation about the roll axis for the left wing, a negative one for the right.
    const WingState left{left_angle - body_angle, left_rate - body_rate};
    const WingState right{-(right_angle - body_angle), -(right_rate - body_rate)};
    const DriveSample& sample = drive.update(time, dt, 4.0, true, left, right);
    left_rate += sample.left_up_torque / wing_inertia * dt;
    right_rate += -sample.right_up_torque / wing_inertia * dt;
    body_rate += (-sample.left_up_torque + sample.right_up_torque) / body_inertia * dt;
    left_angle += left_rate * dt;
    right_angle += right_rate * dt;
    body_angle += body_rate * dt;
    time += dt;
    const double difference = std::fabs(left.up_angle - right.up_angle);
    if (!std::isfinite(difference)) {
      return 1e9;
    }
    largest = std::max(largest, difference);
    if (largest > 10.0) {
      break;
    }
  }
  return largest;
}

}  // namespace

TEST_CASE(flap_drive, differential_coupling_is_stable_on_a_light_fuselage) {
  // Default coupling: the initial 0.01 rad difference dies out, the wings flap together.
  const double settled = largestWingDifference(FlapDriveParams{}, 2.0);
  CHECK_VALUE(settled < 0.011, settled);

  // The full pushrod stiffness and damping on the difference - what a plain spring per wing
  // would do - cannot be integrated with a 1 ms step: this is why the coupling is split.
  FlapDriveParams stiff;
  stiff.linkage.differential_stiffness = stiff.linkage.coupling_stiffness;
  stiff.linkage.differential_damping = stiff.linkage.coupling_damping;
  const double diverged = largestWingDifference(stiff, 0.5);
  CHECK_VALUE(diverged > 0.1, diverged);  // ten times the initial difference instead of dying out
}
