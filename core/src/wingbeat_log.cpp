#include "ornithopter/wingbeat_log.hpp"

#include <algorithm>
#include <iomanip>
#include <locale>

namespace ornithopter {

void applyDriveSummary(const WingbeatDriveSummary& summary, WingbeatRecord& record) {
  record.has_drive = true;
  record.motor_torque_mean = summary.motor_torque_mean;
  record.motor_torque_rms = summary.motor_torque_rms;
  record.motor_torque_peak = summary.motor_torque_peak;
  record.crank_torque_mean = summary.crank_torque_mean;
  record.mechanical_power_mean = summary.mechanical_power_mean;
  record.electrical_power_mean = summary.electrical_power_mean;
}

std::string WingbeatCsvWriter::header() {
  return "time_s,wingbeat,frequency_hz,lift_N,thrust_N,wing_lift_N,wing_thrust_N,"
         "motor_torque_mean_Nm,motor_torque_rms_Nm,motor_torque_peak_Nm,crank_torque_mean_Nm,"
         "mechanical_power_W,electrical_power_W,airspeed_mps,pitch_up_deg,height_m";
}

bool WingbeatCsvWriter::open(const std::string& path) {
  close();
  stream_.open(path, std::ios::out | std::ios::trunc);
  if (!stream_.is_open()) {
    return false;
  }
  stream_.imbue(std::locale::classic());
  stream_ << header() << "\n";
  stream_.flush();
  return true;
}

void WingbeatCsvWriter::write(const WingbeatRecord& record) {
  if (!stream_.is_open()) {
    return;
  }
  stream_ << std::setprecision(8) << record.time_end << ',' << record.index << ',' << record.frequency << ','
          << record.lift << ',' << record.thrust << ',' << record.wing_lift << ',' << record.wing_thrust << ',';
  if (record.has_drive) {
    stream_ << record.motor_torque_mean << ',' << record.motor_torque_rms << ',' << record.motor_torque_peak << ','
            << record.crank_torque_mean << ',' << record.mechanical_power_mean << ','
            << record.electrical_power_mean << ',';
  } else {
    stream_ << ",,,,,,";  // motor columns unknown for this wingbeat
  }
  stream_ << record.airspeed << ',' << radToDeg(record.pitch_up) << ',' << record.height << "\n";
  stream_.flush();
}

void WingbeatCsvWriter::close() {
  if (stream_.is_open()) {
    stream_.close();
  }
}

std::string TorqueTraceCsvWriter::header() {
  return "time_s,wingbeat,phase,motor_torque_Nm,crank_torque_Nm,crank_speed_radps,voltage_V,current_A,"
         "wing_angle_demand_rad,left_wing_angle_rad,right_wing_angle_rad,left_pushrod_torque_Nm,"
         "right_pushrod_torque_Nm";
}

bool TorqueTraceCsvWriter::open(const std::string& path, int decimation) {
  close();
  decimation_ = std::max(1, decimation);
  counter_ = 0;
  stream_.open(path, std::ios::out | std::ios::trunc);
  if (!stream_.is_open()) {
    return false;
  }
  stream_.imbue(std::locale::classic());
  stream_ << header() << "\n";
  return true;
}

void TorqueTraceCsvWriter::write(const DriveSample& sample, const WingState& left, const WingState& right) {
  if (!stream_.is_open()) {
    return;
  }
  if (counter_++ % decimation_ != 0) {
    return;
  }
  stream_ << std::setprecision(8) << sample.time << ',' << sample.wingbeat_index << ',' << sample.phase << ','
          << sample.motor_torque << ',' << sample.crank_torque << ',' << sample.crank_speed << ',' << sample.voltage
          << ',' << sample.current << ',' << sample.wing_angle_demand << ',' << left.up_angle << ','
          << right.up_angle << ',' << sample.left_up_torque << ',' << sample.right_up_torque << "\n";
}

void TorqueTraceCsvWriter::close() {
  if (stream_.is_open()) {
    stream_.close();
  }
}

void TimeWindowAverager::add(const ForceSample& sample) {
  samples_.push_back(sample);
  while (!samples_.empty() && samples_.front().time < sample.time - horizon_) {
    samples_.pop_front();
  }
}

bool TimeWindowAverager::average(double time_begin, double time_end, ForceSample& mean) const {
  RunningAverage running;
  for (const ForceSample& sample : samples_) {
    if (sample.time > time_begin && sample.time <= time_end) {
      running.add(sample);
    }
  }
  if (running.duration() <= 0.0) {
    return false;
  }
  mean = running.mean();
  return true;
}

void RunningAverage::add(const ForceSample& sample) {
  const double weight = sample.dt > 0.0 ? sample.dt : 0.0;
  duration_ += weight;
  sum_.lift += sample.lift * weight;
  sum_.thrust += sample.thrust * weight;
  sum_.wing_lift += sample.wing_lift * weight;
  sum_.wing_thrust += sample.wing_thrust * weight;
  sum_.airspeed += sample.airspeed * weight;
  sum_.pitch_up += sample.pitch_up * weight;
  sum_.height += sample.height * weight;
  last_time_ = sample.time;
}

ForceSample RunningAverage::mean() const {
  ForceSample result;
  result.time = last_time_;
  result.dt = duration_;
  if (duration_ > 0.0) {
    result.lift = sum_.lift / duration_;
    result.thrust = sum_.thrust / duration_;
    result.wing_lift = sum_.wing_lift / duration_;
    result.wing_thrust = sum_.wing_thrust / duration_;
    result.airspeed = sum_.airspeed / duration_;
    result.pitch_up = sum_.pitch_up / duration_;
    result.height = sum_.height / duration_;
  }
  return result;
}

}  // namespace ornithopter
