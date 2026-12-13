// Section lift/drag polar valid for every angle of attack (-180..180 deg).
//
// Attached flow: lift slope and a parabolic drag polar.
// Separated flow: flat-plate normal-force model, CN = cn_separated * sin(alpha).
// A tanh blend around the stall angle joins the two, so the coefficients are smooth
// and periodic in alpha (a flapping strip can see any inflow direction).
//
// The degree of separation can also be supplied from outside: the dynamic-stall model of a strip
// (Goman-Khrabrov, surface.cpp) keeps it as a state that lags behind the static value.
#pragma once

namespace ornithopter {

struct AirfoilParams {
  double lift_slope{5.1};            ///< dCL/dalpha of the attached flow [1/rad] (as used: 2-D with the wake model, finite-wing otherwise)
  double alpha_zero_lift{0.0};       ///< angle of attack of zero lift [rad] (negative for a cambered section)
  double alpha_stall{0.2443};        ///< stall angle measured from alpha_zero_lift [rad] (14 deg)
  double stall_blend{0.0698};        ///< half-width of the attached/separated blend [rad] (4 deg)
  double cd0{0.02};                  ///< zero-lift drag coefficient
  double induced_drag_factor{0.046}; ///< k in CD = cd0 + k*CL^2 for attached flow (1/(pi e AR) without the wake model)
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

/// Static degree of separation (0 attached .. 1 separated) at angle of attack `alpha`.
double staticSeparation(const AirfoilParams& params, double alpha);

/// Coefficients at angle of attack `alpha` [rad]; any value is accepted and wrapped to (-pi, pi].
AirfoilCoefficients evaluateAirfoil(const AirfoilParams& params, double alpha);

/// The same with the degree of separation given (0 .. 1), e.g. by a dynamic-stall state.
AirfoilCoefficients evaluateAirfoil(const AirfoilParams& params, double alpha, double separation);

/// Lift slope of a finite wing from the 2-D slope and the aspect ratio (Helmbold form,
/// good from slender to high aspect ratio).
double finiteWingLiftSlope(double aspect_ratio, double two_d_slope = 6.283185307179586);

/// 2-D slope that gives `finite_slope` on a wing of `aspect_ratio` (inverse of finiteWingLiftSlope).
double sectionLiftSlope(double aspect_ratio, double finite_slope);

/// Dynamic stall after Goman and Khrabrov (J. Aircraft 31(5), 1994): the attached fraction x of a
/// strip follows its static value with a lag, and the static value is taken at an angle of attack
/// shifted against its rate:
///     tau_1 dx/dt = x0(alpha - tau_2 dalpha/dt) - x,     tau_i = T_i * chord / speed.
/// With it a strip whose angle of attack rises quickly stays attached beyond the static stall angle
/// (more lift, the dynamic-stall overshoot) and reattaches late when the angle falls (hysteresis).
struct DynamicStallParams {
  bool enabled{false};
  double separation_delay{3.0};  ///< T_1: lag of the separation [chord lengths travelled]
  double rate_delay{1.5};        ///< T_2: shift against the rate of the angle of attack [chord lengths travelled]
  double rate_filter_time{0.004}; ///< low-pass on that rate [s] (a raw difference quotient is too noisy)
};

}  // namespace ornithopter
