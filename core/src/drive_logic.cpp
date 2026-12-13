#include "ornithopter/drive_logic.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>

namespace ornithopter {

namespace {
/// Pitch stick deflections up to this count as "centred" for the climb command.
const double kClimbStickDeadband = 0.05;
/// A descent by stick fades out above its floor: commanded rate = height above the floor / this time [s].
const double kDescentFlareTime = 1.5;

FlapDriveParams driveParams(const Airframe& airframe) {
  if (airframe.drive.present) {
    return airframe.drive.params;
  }
  FlapDriveParams params;  // an idle drive keeps the class usable for gliders
  params.wings.clear();
  return params;
}
}  // namespace

DriveLogic::DriveLogic(const Airframe& airframe)
    : airframe_(airframe),
      present_(airframe.drive.present && !airframe.drive.joints.empty()),
      drive_(driveParams(airframe)),
      height_filter_(airframe.controller.height.rate_filter_time),
      climb_filter_(airframe.controller.height.rate_filter_time),
      climb_command_(airframe.controller.height.climb_slew, 0.0) {
  const HeightControlParams& height = airframe_.controller.height;
  PidGains gains;
  gains.kp = height.kp;
  gains.ki = height.ki;
  gains.kd = height.kd;
  gains.output_min = height.correction_min;
  // The drive cannot flap faster than max_frequency: the controller has to know that ceiling, or its
  // integral part keeps growing during a long climb at the limit and the bird overshoots.
  gains.output_max = std::min(height.correction_max,
                              std::max(0.0, airframe_.drive.params.speed.max_frequency - height.trim_frequency));
  gains.integral_limit = height.integral_limit;
  height_pid_.setGains(gains);
  if (!airframe_.logs.torque_trace_csv.empty()) {
    trace_csv_.open(airframe_.logs.torque_trace_csv, airframe_.logs.torque_trace_decimation);
  }
  if (!airframe_.logs.drive_wingbeat_csv.empty()) {
    drive_csv_.open(airframe_.logs.drive_wingbeat_csv, std::ios::out | std::ios::trunc);
    if (drive_csv_.is_open()) {
      drive_csv_.imbue(std::locale::classic());
      drive_csv_ << "time_s,wingbeat,frequency_hz,motor_torque_mean_Nm,motor_torque_rms_Nm,motor_torque_peak_Nm,"
                    "crank_torque_mean_Nm,crank_torque_peak_Nm,mechanical_power_W,electrical_power_W,voltage_V,"
                    "current_A,current_rms_A,pushrod_force_peak_N,state_of_charge\n";
    }
  }
}

bool DriveLogic::openTorqueTrace(const std::string& path, int decimation) { return trace_csv_.open(path, decimation); }

void DriveLogic::reset() {
  drive_.reset();
  height_pid_.reset();
  height_filter_.reset();
  climb_filter_.reset();
  climb_command_.reset(0.0);
  stick_active_ = false;
}

DriveOutput DriveLogic::update(const DriveInput& input) {
  DriveOutput output;
  const double dt = input.dt > 0.0 ? input.dt : 1e-3;
  const HeightControlParams& config = airframe_.controller.height;
  const double max_frequency = airframe_.drive.params.speed.max_frequency;

  const double height = height_filter_.update(input.height, dt);
  const double climb_rate = climb_filter_.update(input.vertical_speed, dt);

  double frequency = std::isfinite(input.frequency_command) ? input.frequency_command : 0.0;
  double held_height = input.height_setpoint;
  double climb_command = 0.0;
  if (input.height_hold) {
    // Pitch stick: a climb rate instead of a height (v2, docs/physics_model.md).
    const double stick = normaliseStickCommand(input.climb_stick);
    const double full_rate = stick > 0.0 ? config.climb_rate_up : config.climb_rate_down;
    double wanted_rate = std::fabs(stick) > kClimbStickDeadband ? stick * std::max(full_rate, 0.0) : 0.0;
    if (wanted_rate < 0.0 && config.descent_floor > 0.0) {
      const double room = std::max(height - config.descent_floor, 0.0);
      wanted_rate = std::max(wanted_rate, -room / kDescentFlareTime);
    }
    climb_command = climb_command_.update(wanted_rate, dt);
    const bool stick_active = std::fabs(climb_command) > 1e-9;
    if (stick_active) {
      held_height = height;
    } else if (stick_active_) {
      held_height = height + climb_rate * config.capture_lead_time;
    }
    stick_active_ = stick_active;
    const double correction = height_pid_.update(held_height - height, climb_rate - climb_command, dt) +
                              config.climb_feedforward * climb_command;
    frequency = config.trim_frequency + correction;
  } else {
    height_pid_.reset();
    climb_command_.reset(0.0);
    stick_active_ = false;
  }
  frequency = clampValue(frequency, 0.0, max_frequency);

  const bool enabled = !(airframe_.controller.ground_cutoff && input.height < airframe_.controller.ground_cutoff_height);
  output.frequency_setpoint = frequency;
  output.height_setpoint = held_height;
  output.climb_rate_command = climb_command;
  output.motor_enabled = enabled;
  if (!present_) {
    return output;
  }

  const std::vector<DrivenJointSpec>& joints = airframe_.drive.joints;
  std::vector<WingState> wings(joints.size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    const int dof = airframe_.links[static_cast<std::size_t>(joints[i].link)].dof;
    if (dof >= 0 && static_cast<std::size_t>(dof) < input.joint_angle.size()) {
      wings[i].up_angle = joints[i].up_sign * input.joint_angle[static_cast<std::size_t>(dof)];
      wings[i].up_rate = joints[i].up_sign * input.joint_rate[static_cast<std::size_t>(dof)];
    }
  }
  const DriveSample& sample = drive_.update(input.time, dt, frequency, enabled, wings);
  output.sample = sample;
  output.joint_torque.assign(joints.size(), 0.0);
  for (std::size_t i = 0; i < joints.size(); ++i) {
    output.joint_torque[i] = joints[i].up_sign * sample.up_torque[i];
  }
  if (trace_csv_.isOpen()) {
    trace_csv_.write(sample, wings.empty() ? WingState{} : wings[0], wings.size() > 1 ? wings[1] : WingState{});
  }
  if (drive_.wingbeatCompleted()) {
    output.wingbeat_completed = true;
    output.wingbeat = drive_.lastWingbeat();
    if (drive_csv_.is_open()) {
      const WingbeatDriveSummary& beat = output.wingbeat;
      drive_csv_ << std::setprecision(8) << beat.time_end << ',' << beat.index << ',' << beat.frequency << ','
                 << beat.motor_torque_mean << ',' << beat.motor_torque_rms << ',' << beat.motor_torque_peak << ','
                 << beat.crank_torque_mean << ',' << beat.crank_torque_peak << ',' << beat.mechanical_power_mean
                 << ',' << beat.electrical_power_mean << ',' << beat.voltage_mean << ',' << beat.current_mean << ','
                 << beat.current_rms << ',' << beat.pushrod_force_peak << ',' << beat.state_of_charge << "\n";
      drive_csv_.flush();
    }
  }
  return output;
}

void PilotCommandState::onFrequency(double frequency_hz) {
  frequency_command_ = std::isfinite(frequency_hz) ? frequency_hz : 0.0;
  height_hold_ = false;
  capture_pending_ = false;
}

void PilotCommandState::onHeightSetpoint(double height_m) {
  if (!std::isfinite(height_m)) {
    return;
  }
  height_setpoint_ = height_m;
  height_hold_ = true;
  capture_pending_ = false;
}

void PilotCommandState::onHeightMoved(double height_m) {
  if (height_hold_ && std::isfinite(height_m)) {
    height_setpoint_ = height_m;
  }
}

void PilotCommandState::onStart(double time) {
  if (!hold_height_after_start_) {
    return;
  }
  capture_pending_ = true;
  capture_time_ = time + capture_delay_;
}

void PilotCommandState::apply(double time, double height, DriveInput& input) {
  if (capture_pending_ && time >= capture_time_) {
    capture_pending_ = false;
    height_setpoint_ = height;
    height_hold_ = true;
  }
  input.frequency_command = frequency_command_;
  input.height_hold = height_hold_;
  input.height_setpoint = height_setpoint_;
}

}  // namespace ornithopter
