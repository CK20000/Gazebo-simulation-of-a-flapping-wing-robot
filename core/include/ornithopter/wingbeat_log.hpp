// Cycle averaging and CSV logging.
//
//   WingbeatRecord       one row per wingbeat: cycle-averaged lift, thrust and motor torque
//                        against the flapping frequency (Step 7)
//   WingbeatCsvWriter    writes those rows
//   TorqueTraceCsvWriter writes the motor torque inside each wingbeat (Step 4)
//   TimeWindowAverager   keeps recent force samples so averages can be taken over exactly the
//                        time window of a wingbeat reported by the drive
#pragma once

#include <deque>
#include <fstream>
#include <string>

#include "ornithopter/drive.hpp"

namespace ornithopter {

/// Cycle-averaged values of one wingbeat.
struct WingbeatRecord {
  long index{0};
  double time_end{0.0};               ///< simulation time at the end of the wingbeat [s]
  double period{0.0};                 ///< [s]
  double frequency{0.0};              ///< flapping frequency of this wingbeat [Hz] (0 when not flapping)
  double lift{0.0};                   ///< total aerodynamic force normal to the flight path [N]
  double thrust{0.0};                 ///< total aerodynamic force along the flight path, forward positive [N]
  double wing_lift{0.0};              ///< part of `lift` produced by the two wings [N]
  double wing_thrust{0.0};            ///< part of `thrust` produced by the two wings [N]
  double airspeed{0.0};               ///< [m/s]
  double pitch_up{0.0};               ///< [rad]
  double height{0.0};                 ///< [m]
  bool has_drive{false};              ///< the motor columns below are valid
  double motor_torque_mean{0.0};      ///< [N m] at the motor shaft
  double motor_torque_rms{0.0};
  double motor_torque_peak{0.0};
  double crank_torque_mean{0.0};      ///< [N m] at the crank
  double mechanical_power_mean{0.0};  ///< [W]
  double electrical_power_mean{0.0};  ///< [W]
};

/// Copies the motor columns of a drive summary into a record.
void applyDriveSummary(const WingbeatDriveSummary& summary, WingbeatRecord& record);

class WingbeatCsvWriter {
 public:
  WingbeatCsvWriter() = default;
  /// Opens (truncates) the file and writes the header.  Returns false when the file cannot be opened.
  bool open(const std::string& path);
  bool isOpen() const { return stream_.is_open(); }
  void write(const WingbeatRecord& record);
  void close();
  static std::string header();

 private:
  std::ofstream stream_;
};

/// One line of the motor-torque trace inside a wingbeat.
class TorqueTraceCsvWriter {
 public:
  TorqueTraceCsvWriter() = default;
  /// `decimation`: write every n-th sample (1 = every simulation step).
  bool open(const std::string& path, int decimation);
  bool isOpen() const { return stream_.is_open(); }
  void write(const DriveSample& sample, const WingState& left, const WingState& right);
  void close();
  static std::string header();

 private:
  std::ofstream stream_;
  int decimation_{1};
  long counter_{0};
};

/// Sample of the aerodynamic forces at one instant.
struct ForceSample {
  double time{0.0};
  double dt{0.0};
  double lift{0.0};
  double thrust{0.0};
  double wing_lift{0.0};
  double wing_thrust{0.0};
  double airspeed{0.0};
  double pitch_up{0.0};
  double height{0.0};
};

/// Keeps the last `horizon` seconds of samples and averages them over a time window.
class TimeWindowAverager {
 public:
  explicit TimeWindowAverager(double horizon = 3.0) : horizon_(horizon) {}

  void add(const ForceSample& sample);
  /// Time-weighted mean of the samples with time in (time_begin, time_end].
  /// Returns false when the window holds no sample.
  bool average(double time_begin, double time_end, ForceSample& mean) const;
  void clear() { samples_.clear(); }
  std::size_t size() const { return samples_.size(); }

 private:
  double horizon_;
  std::deque<ForceSample> samples_;
};

/// Running time-weighted mean of force samples between two reset() calls.
class RunningAverage {
 public:
  void add(const ForceSample& sample);
  void reset() { *this = RunningAverage{}; }
  double duration() const { return duration_; }
  /// Mean so far; `time` of the result is the time of the last sample.
  ForceSample mean() const;

 private:
  double duration_{0.0};
  ForceSample sum_{};
  double last_time_{0.0};
};

}  // namespace ornithopter
