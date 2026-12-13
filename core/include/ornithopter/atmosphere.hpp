// The air the bird flies in: steady wind, turbulence and a discrete gust.
//
// Turbulence: three independent first-order Gauss-Markov processes with the variances and length
// scales of the Dryden model for low altitude (MIL-F-8785C / MIL-HDBK-1797): the gust velocity is
// frozen over the airframe (no rotational gusts) and changes as the bird flies through it.  A
// fixed seed makes every run repeatable.
//
// Discrete gust: the "1 - cos" shape of the airworthiness codes, ramping up and down again over its
// duration.
#pragma once

#include <cstdint>

#include "ornithopter/math.hpp"

namespace ornithopter {

struct TurbulenceParams {
  bool enabled{false};
  double wind_speed_6m{3.0};      ///< mean wind 6 m (20 ft) above ground, sets the intensity [m/s]
  double intensity_scale{1.0};    ///< multiplies the Dryden intensities (0.5 light .. 2 strong)
  double min_height{2.0};         ///< heights below this use the length scales of this height [m]
  std::uint32_t seed{1};
};

struct GustParams {
  bool enabled{false};
  double start_time{10.0};        ///< [s]
  double duration{0.6};           ///< [s] (rise and fall)
  Vec3 amplitude{0.0, 0.0, 2.0};  ///< peak gust velocity, world axes [m/s]
};

class Atmosphere {
 public:
  Atmosphere() = default;
  Atmosphere(const Vec3& wind, const TurbulenceParams& turbulence, const GustParams& gust)
      : wind_(wind), turbulence_(turbulence), gust_(gust), random_state_(turbulence.seed == 0 ? 1u : turbulence.seed) {}

  /// Air velocity at the bird for this step (world axes).  `height` above ground [m], `airspeed` [m/s].
  Vec3 update(double time, double dt, double height, double airspeed);

  /// Value of the last update.
  const Vec3& velocity() const { return velocity_; }
  const Vec3& steadyWind() const { return wind_; }
  void reset();

 private:
  double gaussian();

  Vec3 wind_{};
  TurbulenceParams turbulence_{};
  GustParams gust_{};
  Vec3 turbulence_state_{};   ///< along the wind (or x), across, vertical
  std::uint32_t random_state_{1};
  bool spare_ready_{false};
  double spare_{0.0};
  Vec3 velocity_{};
};

}  // namespace ornithopter
