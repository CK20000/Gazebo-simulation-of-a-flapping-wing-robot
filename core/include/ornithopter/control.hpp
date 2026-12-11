// Small control building blocks: low-pass filter, rate limiter and a PID with anti-windup.
#pragma once

#include <algorithm>
#include <cmath>

#include "ornithopter/math.hpp"

namespace ornithopter {

/// First-order low-pass filter; the first sample initialises the state.
class LowPassFilter {
 public:
  explicit LowPassFilter(double time_constant = 0.0) : time_constant_(time_constant) {}

  void setTimeConstant(double time_constant) { time_constant_ = time_constant; }

  double update(double input, double dt) {
    if (!initialised_ || time_constant_ <= 0.0) {
      value_ = input;
      initialised_ = true;
      return value_;
    }
    const double blend = dt / (time_constant_ + dt);
    value_ += blend * (input - value_);
    return value_;
  }

  void reset() {
    initialised_ = false;
    value_ = 0.0;
  }

  double value() const { return value_; }
  bool initialised() const { return initialised_; }

 private:
  double time_constant_{0.0};
  double value_{0.0};
  bool initialised_{false};
};

/// Limits how fast a commanded value may change (models actuator slew rate).
class RateLimiter {
 public:
  explicit RateLimiter(double max_rate = 0.0, double initial = 0.0) : max_rate_(max_rate), value_(initial) {}

  void setMaxRate(double max_rate) { max_rate_ = max_rate; }
  void reset(double value) { value_ = value; }

  double update(double target, double dt) {
    if (max_rate_ <= 0.0) {
      value_ = target;
      return value_;
    }
    const double max_step = max_rate_ * dt;
    value_ += clampValue(target - value_, -max_step, max_step);
    return value_;
  }

  double value() const { return value_; }

 private:
  double max_rate_{0.0};
  double value_{0.0};
};

struct PidGains {
  double kp{0.0};
  double ki{0.0};
  double kd{0.0};
  double output_min{-1.0};
  double output_max{1.0};
  double integral_limit{1.0};  ///< bound on the integral term (in output units)
};

/// PID acting on an error; the derivative term uses the measured rate (no derivative kick):
///   output = kp * error + integral(ki * error) - kd * measurement_rate
class Pid {
 public:
  Pid() = default;
  explicit Pid(const PidGains& gains) : gains_(gains) {}

  void setGains(const PidGains& gains) { gains_ = gains; }
  const PidGains& gains() const { return gains_; }

  void reset(double integral = 0.0) { integral_ = integral; }
  double integral() const { return integral_; }

  double update(double error, double measurement_rate, double dt) {
    const double proportional = gains_.kp * error;
    const double derivative = -gains_.kd * measurement_rate;
    const double unsaturated = proportional + integral_ + derivative;

    // Conditional integration: do not wind further into a saturated output.
    const bool pushing_high = unsaturated >= gains_.output_max && error > 0.0;
    const bool pushing_low = unsaturated <= gains_.output_min && error < 0.0;
    if (!pushing_high && !pushing_low && dt > 0.0) {
      integral_ = clampValue(integral_ + gains_.ki * error * dt, -gains_.integral_limit, gains_.integral_limit);
    }
    return clampValue(proportional + integral_ + derivative, gains_.output_min, gains_.output_max);
  }

 private:
  PidGains gains_{};
  double integral_{0.0};
};

/// Turns the legacy GUI commands (-1, 0, +1 sent as floats) into a clean value in [-1, 1].
/// Anything that is not finite becomes 0; no floating-point equality is involved.
inline double normaliseStickCommand(double raw) {
  if (!std::isfinite(raw)) {
    return 0.0;
  }
  return clampValue(raw, -1.0, 1.0);
}

}  // namespace ornithopter
