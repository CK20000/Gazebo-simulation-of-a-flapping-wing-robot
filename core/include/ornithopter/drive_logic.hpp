// The flapping drive of an airframe and the height controller that sets its frequency, without any
// simulator or ROS type (v2's FlappingLogic, for any set of driven joints).
#pragma once

#include <fstream>
#include <string>
#include <vector>

#include "ornithopter/airframe.hpp"
#include "ornithopter/control.hpp"
#include "ornithopter/drive.hpp"
#include "ornithopter/wingbeat_log.hpp"

namespace ornithopter {

struct DriveInput {
  double time{0.0};
  double dt{0.001};
  double height{0.0};             ///< body link z [m]
  double vertical_speed{0.0};     ///< body link climb rate [m/s]
  std::vector<double> joint_angle;  ///< per joint coordinate of the airframe [rad]
  std::vector<double> joint_rate;   ///< [rad/s]
  double frequency_command{0.0};  ///< manual flapping frequency [Hz]
  bool height_hold{false};        ///< true: the height controller sets the frequency
  double height_setpoint{0.0};    ///< [m]
  double climb_stick{0.0};        ///< pitch stick -1 .. +1: with height hold, back (+) climbs, forward (-) descends
};

struct DriveOutput {
  std::vector<double> joint_torque;  ///< per driven joint (airframe.drive.joints), in joint coordinates [N m]
  double frequency_setpoint{0.0};    ///< frequency asked of the drive [Hz]
  double height_setpoint{0.0};       ///< height the controller holds; the caller keeps it for the next step
  double climb_rate_command{0.0};    ///< [m/s]
  bool motor_enabled{false};
  DriveSample sample{};
  bool wingbeat_completed{false};
  WingbeatDriveSummary wingbeat{};
};

class DriveLogic {
 public:
  explicit DriveLogic(const Airframe& airframe);

  DriveOutput update(const DriveInput& input);
  void reset();

  bool present() const { return present_; }
  const FlapDrive& drive() const { return drive_; }
  const Airframe& airframe() const { return airframe_; }
  bool openTorqueTrace(const std::string& path, int decimation);

 private:
  Airframe airframe_;
  bool present_{false};
  FlapDrive drive_;
  Pid height_pid_;
  LowPassFilter height_filter_;
  LowPassFilter climb_filter_;
  RateLimiter climb_command_;
  bool stick_active_{false};
  TorqueTraceCsvWriter trace_csv_{};
  std::ofstream drive_csv_{};
};

/// Remembers what the pilot asked for last - a flapping frequency, a height to hold, or "start" -
/// and turns it into the inputs of DriveLogic.  The newest command wins.
class PilotCommandState {
 public:
  explicit PilotCommandState(bool hold_height_after_start = true, double capture_delay = 0.05)
      : hold_height_after_start_(hold_height_after_start), capture_delay_(capture_delay) {}

  void onFrequency(double frequency_hz);
  void onHeightSetpoint(double height_m);
  /// The height controller moved the height it holds (pitch stick): call after every update.
  void onHeightMoved(double height_m);
  /// "Start" at simulation time `time`: shortly afterwards the height the bird has is held.
  void onStart(double time);
  /// Fills frequency_command, height_hold and height_setpoint of `input`.
  void apply(double time, double height, DriveInput& input);
  bool heightHold() const { return height_hold_; }

 private:
  bool hold_height_after_start_;
  double capture_delay_;
  double frequency_command_{0.0};
  bool height_hold_{false};
  double height_setpoint_{0.0};
  bool capture_pending_{false};
  double capture_time_{0.0};
};

}  // namespace ornithopter
