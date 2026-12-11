// Section lift/drag polar valid for every angle of attack (-180..180 deg).
//
// Attached flow: finite-wing lift slope and a parabolic drag polar.
// Separated flow: flat-plate normal-force model, CN = cn_separated * sin(alpha).
// A tanh blend around the stall angle joins the two, so the coefficients are smooth
// and periodic in alpha (a flapping strip can see any inflow direction).
#pragma once

namespace ornithopter {

struct AirfoilParams {
  double lift_slope{5.1};            ///< dCL/dalpha of the attached flow [1/rad] (already finite-wing corrected)
  double alpha_zero_lift{0.0};       ///< angle of attack of zero lift [rad] (negative for a cambered section)
  double alpha_stall{0.2443};        ///< stall angle measured from alpha_zero_lift [rad] (14 deg)
  double stall_blend{0.0698};        ///< half-width of the attached/separated blend [rad] (4 deg)
  double cd0{0.02};                  ///< zero-lift drag coefficient
  double induced_drag_factor{0.046}; ///< k in CD = cd0 + k*CL^2 for attached flow, about 1/(pi*e*AR)
  double cn_separated{1.8};          ///< normal-force coefficient of the fully separated plate at 90 deg
  /// Leading-edge suction kept in attached flow.  1: the resultant is pure lift, normal to the
  /// relative wind (round-nosed section).  0: the resultant is normal to the chord (thin sharp
  /// plate), which costs drag CL * tan(alpha) and removes the forward tilt of the lift of a
  /// plunging wing.  DeLaurier's ornithopter model calls this the leading-edge suction efficiency.
  double suction_efficiency{1.0};
  double cp_attached{0.25};          ///< centre of pressure, fraction of chord behind the leading edge
  double cp_separated{0.5};          ///< centre of pressure of the plate normal to the flow
};

struct AirfoilCoefficients {
  double cl{0.0};          ///< lift coefficient (force normal to the relative wind)
  double cd{0.0};          ///< drag coefficient (force along the relative wind), never negative
  double cp{0.25};         ///< centre of pressure, fraction of chord behind the leading edge
  double separation{0.0};  ///< 0 = fully attached, 1 = fully separated
};

/// Coefficients at angle of attack `alpha` [rad]; any value is accepted and wrapped to (-pi, pi].
AirfoilCoefficients evaluateAirfoil(const AirfoilParams& params, double alpha);

/// Lift slope of a finite wing from the 2-D slope and the aspect ratio (Helmbold form,
/// good from slender to high aspect ratio).
double finiteWingLiftSlope(double aspect_ratio, double two_d_slope = 6.283185307179586);

}  // namespace ornithopter
