#include "ornithopter/atmosphere.hpp"

#include <algorithm>
#include <cmath>

namespace ornithopter {

void Atmosphere::reset() {
  turbulence_state_ = Vec3{};
  random_state_ = turbulence_.seed == 0 ? 1u : turbulence_.seed;
  spare_ready_ = false;
  velocity_ = Vec3{};
}

double Atmosphere::gaussian() {
  // xorshift32 + Box-Muller: small, portable and repeatable on every platform.
  const auto uniform = [this]() {
    std::uint32_t x = random_state_;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    random_state_ = x;
    return (static_cast<double>(x) + 1.0) / 4294967297.0;  // (0, 1)
  };
  if (spare_ready_) {
    spare_ready_ = false;
    return spare_;
  }
  const double u1 = uniform();
  const double u2 = uniform();
  const double radius = std::sqrt(-2.0 * std::log(u1));
  spare_ = radius * std::sin(kTwoPi * u2);
  spare_ready_ = true;
  return radius * std::cos(kTwoPi * u2);
}

Vec3 Atmosphere::update(double time, double dt, double height, double airspeed) {
  Vec3 air = wind_;
  if (turbulence_.enabled && dt > 0.0) {
    // Dryden, low altitude (h < 1000 ft), converted to metres:
    //   L_w = h,  L_u = L_v = h / (0.177 + 0.000823 h_ft)^1.2,  sigma_w = 0.1 W20,
    //   sigma_u / sigma_w = sigma_v / sigma_w = 1 / (0.177 + 0.000823 h_ft)^0.4
    const double h = std::max(height, std::max(turbulence_.min_height, 0.5));
    const double h_ft = h / 0.3048;
    const double factor = 0.177 + 0.000823 * h_ft;
    const double length_w = h;
    const double length_uv = h / std::pow(factor, 1.2);
    const double sigma_w = 0.1 * std::fabs(turbulence_.wind_speed_6m) * turbulence_.intensity_scale;
    const double sigma_uv = sigma_w / std::pow(factor, 0.4);
    const double speed = std::max(airspeed, 1.0);
    const auto markov = [&](double state, double sigma, double length) {
      const double a = std::exp(-speed * dt / length);
      return a * state + sigma * std::sqrt(std::max(1.0 - a * a, 0.0)) * gaussian();
    };
    turbulence_state_.x = markov(turbulence_state_.x, sigma_uv, length_uv);
    turbulence_state_.y = markov(turbulence_state_.y, sigma_uv, length_uv);
    turbulence_state_.z = markov(turbulence_state_.z, sigma_w, length_w);
    // Along and across the mean wind; along world x when there is no wind.
    Vec3 along{1.0, 0.0, 0.0};
    const Vec3 horizontal{wind_.x, wind_.y, 0.0};
    if (horizontal.norm() > 0.1) {
      along = horizontal / horizontal.norm();
    }
    const Vec3 across{-along.y, along.x, 0.0};
    air += along * turbulence_state_.x + across * turbulence_state_.y + Vec3{0.0, 0.0, turbulence_state_.z};
  }
  if (gust_.enabled && gust_.duration > 0.0 && time >= gust_.start_time && time <= gust_.start_time + gust_.duration) {
    const double phase = (time - gust_.start_time) / gust_.duration;
    air += gust_.amplitude * (0.5 * (1.0 - std::cos(kTwoPi * phase)));
  }
  velocity_ = air;
  return air;
}

}  // namespace ornithopter
