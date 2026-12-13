#include "mini_test.hpp"

#include <algorithm>
#include <cmath>

#include "ornithopter/drive.hpp"

using namespace ornithopter;

namespace {

/// Two wings of inertia `inertia` each on a fixed body, driven by the drive; returns the motor torque
/// rms and the mean electrical power over the last second.
struct BenchResult {
  double torque_rms{0.0};
  double power{0.0};
  double frequency{0.0};
  double pushrod_peak{0.0};
};

BenchResult bench(const FlapDriveParams& params, double frequency, double inertia, double aero_damping) {
  FlapDrive drive(params);
  const double dt = 0.0005;
  WingState left;
  WingState right;
  BenchResult result;
  double squared = 0.0;
  double count = 0.0;
  double crank_turns_start = 0.0;
  for (int k = 0; k < 8000; ++k) {
    const double time = k * dt;
    const DriveSample& sample = drive.update(time, dt, frequency, true, left, right);
    // Wing equation: inertia * acceleration = pushrod + spring torque - aerodynamic damping.
    for (int side = 0; side < 2; ++side) {
      WingState& wing = side == 0 ? left : right;
      const double torque = sample.up_torque[static_cast<std::size_t>(side)] - aero_damping * wing.up_rate;
      wing.up_rate += torque / inertia * dt;
      wing.up_angle += wing.up_rate * dt;
    }
    if (time >= 3.0) {
      if (count == 0.0) {
        crank_turns_start = sample.crank_angle / kTwoPi;
      }
      squared += sample.motor_torque * sample.motor_torque;
      result.power += sample.electrical_power;
      result.pushrod_peak = std::max(result.pushrod_peak, sample.pushrod_force);
      count += 1.0;
      result.frequency = count > 1.0 ? (sample.crank_angle / kTwoPi - crank_turns_start) / ((count - 1.0) * dt) : 0.0;
    }
  }
  result.torque_rms = std::sqrt(squared / count);
  result.power /= count;
  return result;
}

}  // namespace

TEST_CASE(drive, hinge_springs_take_up_the_wing_inertia) {
  // A heavy wing flapped fast: most of the motor torque is inertial.  A spring tuned near resonance
  // (k = I w^2) carries it, so the torque rms and the electrical power drop.
  FlapDriveParams params;
  params.four_bar = designSymmetricFourBar(0.5, 0.016, 0.034);
  const double inertia = 2.0e-3;
  const double frequency = 6.0;
  const BenchResult plain = bench(params, frequency, inertia, 0.02);
  FlapDriveParams sprung = params;
  sprung.linkage.spring_stiffness = inertia * std::pow(kTwoPi * frequency, 2.0);
  const BenchResult with_spring = bench(sprung, frequency, inertia, 0.02);
  CHECK_NEAR(plain.frequency, frequency, 0.05);
  CHECK_NEAR(with_spring.frequency, frequency, 0.05);
  // The flywheel effect of the geared motor already smooths the plain case, so the motor torque drops
  // less than the pushrod load does.
  CHECK_VALUE(with_spring.torque_rms < 0.85 * plain.torque_rms, with_spring.torque_rms / plain.torque_rms);
  CHECK_VALUE(with_spring.power < plain.power, with_spring.power / plain.power);
  CHECK_VALUE(with_spring.pushrod_peak < 0.75 * plain.pushrod_peak, with_spring.pushrod_peak / plain.pushrod_peak);
}

TEST_CASE(drive, prescribed_drive_runs_at_the_commanded_frequency) {
  FlapDriveParams params;
  params.prescribed = true;
  params.speed.frequency_slew = 100.0;
  const BenchResult result = bench(params, 4.5, 1.0e-3, 0.01);
  CHECK_NEAR(result.frequency, 4.5, 1e-6);
  CHECK(result.power > 0.0);  // the work the wings take
}

TEST_CASE(drive, battery_sags_and_discharges) {
  CHECK_NEAR(lipoCellVoltage(1.0), 4.2, 1e-12);
  CHECK_NEAR(lipoCellVoltage(0.0), 3.27, 1e-12);
  CHECK(lipoCellVoltage(0.5) > lipoCellVoltage(0.4));
  FlapDriveParams params;
  params.battery.enabled = true;
  params.battery.cells = 3;
  params.battery.capacity_mah = 20.0;  // tiny pack: it visibly drains in the test
  params.battery.internal_resistance = 0.2;
  FlapDrive drive(params);
  WingState wing;
  double first_voltage = 0.0;
  double last_voltage = 0.0;
  double last_charge = 1.0;
  const double dt = 0.001;
  for (int k = 0; k < 6000; ++k) {
    const DriveSample& sample = drive.update(k * dt, dt, 6.0, true, wing, wing);
    // Wings follow the demand ideally (no dynamics): the drive feels only its own losses.
    wing.up_angle = sample.wing_angle_demand;
    wing.up_rate = sample.wing_rate_demand;
    if (k == 50) {
      first_voltage = sample.battery_voltage;
    }
    last_voltage = sample.battery_voltage;
    last_charge = sample.state_of_charge;
  }
  CHECK(first_voltage < 12.6);           // sag under load
  CHECK(last_charge < 0.999);            // charge was used
  CHECK(last_voltage <= first_voltage);  // and the voltage falls with it
}

TEST_CASE(drive, four_wings_follow_their_sides) {
  FlapDriveParams params;
  params.wings = {DrivenWing{0, 1.0}, DrivenWing{1, 1.0}, DrivenWing{0, -1.0}, DrivenWing{1, -1.0}};
  FlapDrive drive(params);
  std::vector<WingState> wings(4);
  const double dt = 0.0005;
  double largest_error = 0.0;
  for (int k = 0; k < 6000; ++k) {
    const DriveSample& sample = drive.update(k * dt, dt, 4.0, true, wings);
    for (std::size_t i = 0; i < 4; ++i) {
      wings[i].up_rate += (sample.up_torque[i] - 0.01 * wings[i].up_rate) / 1.0e-3 * dt;
      wings[i].up_angle += wings[i].up_rate * dt;
      if (k > 4000) {
        largest_error = std::max(largest_error, std::fabs(wings[i].up_angle - drive.demandedAngle(i, sample.crank_angle)));
      }
    }
  }
  CHECK_VALUE(largest_error < 0.03, largest_error);
  // The second pair moves against the first (an X-wing pair).
  CHECK(wings[0].up_angle * wings[2].up_angle <= 0.0 || std::fabs(wings[0].up_angle) < 0.05);
}
