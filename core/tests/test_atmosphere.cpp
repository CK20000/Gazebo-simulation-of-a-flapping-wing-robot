#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/atmosphere.hpp"

using namespace ornithopter;

TEST_CASE(atmosphere, steady_wind_without_turbulence) {
  Atmosphere air(Vec3{2.0, -1.0, 0.0}, TurbulenceParams{}, GustParams{});
  const Vec3 v = air.update(1.0, 0.001, 10.0, 10.0);
  CHECK_NEAR(v.x, 2.0, 1e-15);
  CHECK_NEAR(v.y, -1.0, 1e-15);
  CHECK_NEAR(v.z, 0.0, 1e-15);
}

TEST_CASE(atmosphere, turbulence_has_the_dryden_intensities_and_is_repeatable) {
  TurbulenceParams turbulence;
  turbulence.enabled = true;
  turbulence.wind_speed_6m = 6.0;  // sigma_w = 0.6 m/s
  turbulence.seed = 7;
  Atmosphere air(Vec3{}, turbulence, GustParams{});
  Atmosphere twin(Vec3{}, turbulence, GustParams{});
  const double height = 10.0;
  double sum_w = 0.0;
  double sum_ww = 0.0;
  double sum_uu = 0.0;
  double lag_product = 0.0;
  double previous_w = 0.0;
  const int samples = 400000;
  const double dt = 0.001;
  for (int k = 0; k < samples; ++k) {
    const Vec3 v = air.update(k * dt, dt, height, 10.0);
    const Vec3 copy = twin.update(k * dt, dt, height, 10.0);
    if (k < 10) {
      CHECK(v.z == copy.z);  // same seed, same numbers
    }
    sum_w += v.z;
    sum_ww += v.z * v.z;
    sum_uu += v.x * v.x;
    lag_product += v.z * previous_w;
    previous_w = v.z;
  }
  const double sigma_w = std::sqrt(sum_ww / samples);
  CHECK_NEAR(sum_w / samples, 0.0, 0.05);
  CHECK_NEAR(sigma_w, 0.6, 0.06);
  const double factor = 0.177 + 0.000823 * height / 0.3048;
  CHECK_NEAR(std::sqrt(sum_uu / samples), 0.6 / std::pow(factor, 0.4), 0.15);
  // Correlation over one step: exp(-V dt / L_w) with L_w = h.
  CHECK_NEAR(lag_product / sum_ww, std::exp(-10.0 * dt / height), 0.01);
}

TEST_CASE(atmosphere, discrete_gust_is_one_minus_cosine) {
  GustParams gust;
  gust.enabled = true;
  gust.start_time = 1.0;
  gust.duration = 0.5;
  gust.amplitude = Vec3{0.0, 0.0, 3.0};
  Atmosphere air(Vec3{}, TurbulenceParams{}, gust);
  CHECK_NEAR(air.update(0.99, 0.001, 5.0, 10.0).z, 0.0, 1e-12);
  CHECK_NEAR(air.update(1.25, 0.001, 5.0, 10.0).z, 3.0, 1e-9);
  CHECK_NEAR(air.update(1.125, 0.001, 5.0, 10.0).z, 1.5, 1e-9);
  CHECK_NEAR(air.update(1.6, 0.001, 5.0, 10.0).z, 0.0, 1e-12);
}
