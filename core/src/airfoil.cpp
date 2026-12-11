#include "ornithopter/airfoil.hpp"

#include <algorithm>
#include <cmath>

#include "ornithopter/math.hpp"

namespace ornithopter {

AirfoilCoefficients evaluateAirfoil(const AirfoilParams& params, double alpha) {
  // Angle measured from the zero-lift direction, wrapped so that reversed flow is handled too.
  const double effective = wrapPi(alpha - params.alpha_zero_lift);
  const double magnitude = std::fabs(effective);

  const double blend_width = std::max(params.stall_blend, 1e-6);
  const double separation = 0.5 * (1.0 + std::tanh((magnitude - params.alpha_stall) / blend_width));

  // Attached flow.  Potential flow gives a lift normal to the wind: a normal force on the chord
  // plus a suction force at the leading edge.  The part of the suction a thin plate does not
  // reach is taken out again (it acted forward along the chord, at the geometric angle of attack).
  const double potential_lift = params.lift_slope * effective;
  const double geometric = wrapPi(alpha);
  const double lost_suction =
      (1.0 - clampValue(params.suction_efficiency, 0.0, 1.0)) * potential_lift * std::sin(geometric);
  const double cl_attached = potential_lift - lost_suction * std::sin(geometric);
  const double cd_attached =
      params.cd0 + params.induced_drag_factor * potential_lift * potential_lift + lost_suction * std::cos(geometric);

  // Fully separated flat plate: the resultant is normal to the chord.
  const double sin_alpha = std::sin(effective);
  const double cos_alpha = std::cos(effective);
  const double cn = params.cn_separated * sin_alpha;
  const double cl_separated = cn * cos_alpha;
  const double cd_separated = params.cd0 + cn * sin_alpha;  // cn*sin = cn_separated*sin^2 >= 0

  AirfoilCoefficients result;
  result.separation = separation;
  result.cl = (1.0 - separation) * cl_attached + separation * cl_separated;
  result.cd = std::max(0.0, (1.0 - separation) * cd_attached + separation * cd_separated);
  result.cp = params.cp_attached + separation * (params.cp_separated - params.cp_attached) * std::fabs(sin_alpha);
  return result;
}

double finiteWingLiftSlope(double aspect_ratio, double two_d_slope) {
  if (aspect_ratio <= 0.0) {
    return 0.0;
  }
  // Helmbold: a = a0 * AR / (a0/pi + sqrt((a0/pi)^2 + AR^2)), -> pi*AR/2 for slender wings.
  const double ratio = two_d_slope / kPi;
  return two_d_slope * aspect_ratio / (ratio + std::sqrt(ratio * ratio + aspect_ratio * aspect_ratio));
}

}  // namespace ornithopter
