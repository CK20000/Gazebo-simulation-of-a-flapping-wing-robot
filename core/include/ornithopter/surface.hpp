// Blade-element (strip) model of one lifting surface attached to one rigid link.
//
// The surface is cut into strips along the span.  For every strip the local air-relative
// velocity follows from the rigid-body motion of the link (so the flap angle and flap rate
// of a wing enter through the link pose and angular velocity), the angle of attack selects
// CL and CD from the section polar, and an added-mass force opposes the acceleration of the
// strip normal to its chord.  All results are returned in world axes.
#pragma once

#include <string>
#include <vector>

#include "ornithopter/airfoil.hpp"
#include "ornithopter/math.hpp"

namespace ornithopter {

struct StripGeometry {
  Vec3 leading_edge{};        ///< link frame: point on the leading edge at the middle of the strip
  double chord{0.0};          ///< [m]
  double width{0.0};          ///< span-wise length of the strip [m]
  double span_fraction{0.0};  ///< 0 at the root .. 1 at the tip (drives washout and passive twist)
};

struct SurfaceGeometry {
  std::string name;
  std::vector<StripGeometry> strips;
  /// Strip boundaries (strips.size() + 1 entries, root to tip): leading-edge point (link frame) and
  /// chord.  The vortex wake hangs its lattice on them.
  std::vector<Vec3> boundary_leading_edge;
  std::vector<double> boundary_chord;
  Vec3 chord_axis{1.0, 0.0, 0.0};   ///< unit, link frame: trailing edge -> leading edge of the untwisted surface
  Vec3 normal_axis{0.0, 1.0, 0.0};  ///< unit, link frame: lower -> upper side of the untwisted surface

  double area() const;
  double span() const;                ///< sum of the strip widths
  double meanAerodynamicChord() const;
  Vec3 areaCentroidQuarterChord() const;  ///< area-weighted mean quarter-chord point, link frame
};

/// Pitch of the strip chord lines about the leading edge (leading edge towards the upper side = positive).
struct TwistModel {
  double incidence{0.0};          ///< built-in incidence of the whole surface [rad]
  double washout{0.0};            ///< extra twist at the tip, linear in span fraction [rad]
  double rate_gain{0.0};          ///< passive feathering: twist at the tip per unit flap rate [s]
  double span_exponent{1.0};      ///< passive twist grows as span_fraction^exponent
  double max_dynamic_twist{0.6};  ///< bound on the passive part [rad]
};

/// A compliant skin behind a stiff leading-edge spar - what an ornithopter wing is built from
/// (film or kite fabric on carbon spars and battens).  Two things happen under load:
///   * the skin bulges towards the suction side (camber), which raises the lift at a given angle
///     of attack and delays the stall; with a slack skin the camber flips at every stroke reversal;
///   * the part of the wing behind the spar rotates about it (aeroelastic twist), nose-down under
///     an upward load, growing towards the tip.
struct MembraneParams {
  bool enabled{false};
  double stiffness{12000.0};           ///< tension stiffness E*h of the skin [N/m]
  double pretension{5.0};              ///< chordwise tension of the unloaded skin [N/m]
  double slack{0.005};                 ///< excess length of the unloaded skin over its support distance [-]
  double free_chord_fraction{0.6};     ///< part of the chord the skin spans unsupported (spar to batten) [-]
  double camber_time_constant{0.012};  ///< lag of the camber behind the load [s]
  double max_camber{0.10};             ///< bound of the camber, fraction of the chord [-]
  double stall_gain{1.0};              ///< stall angle gained per unit camber ratio [rad]
  double twist_compliance{4.0};        ///< tip twist per unit generalised moment about the spar [rad/(N m)];
                                       ///< > 0 replaces the kinematic twist law of TwistModel (rate_gain)
  double twist_time_constant{0.015};   ///< lag of the aeroelastic twist [s]
  double areal_mass{0.045};            ///< skin and battens per unit area [kg/m^2]; their inertia twists the wing too
};

/// Unsteady lift: the circulation of a strip does not follow a change of the angle of attack at
/// once (Wagner).  Indicial form with up to two lag terms,
///     C(k) = 1 - A1 ik/(ik + b1) - A2 ik/(ik + b2),   k = omega c / (2 V),
/// which is Theodorsen's function for (A1, b1, A2, b2) = (0.165, 0.0455, 0.335, 0.3) (R. T. Jones)
/// and the finite-wing form used in DeLaurier's ornithopter model for one term with
///     A1 = 0.5 AR / (2.32 + AR),  b1 = 0.181 + 0.772 / AR.
struct UnsteadyParams {
  bool enabled{false};
  double amplitude_1{0.395};  ///< A1 (default: aspect ratio 8.7)
  double rate_1{0.270};       ///< b1, per semi-chord travelled
  double amplitude_2{0.0};    ///< A2
  double rate_2{0.0};         ///< b2
};

struct SurfaceModel {
  SurfaceGeometry geometry;
  AirfoilParams airfoil;
  TwistModel twist;
  MembraneParams membrane;
  UnsteadyParams unsteady;
  DynamicStallParams dynamic_stall;
  double added_mass_factor{1.0};  ///< multiplies the flat-plate added mass (pi/4) rho c^2 per unit span
  /// true: the strips' own pitching about the leading edge (rate of the passive twist) moves the
  /// 3/4-chord point and accelerates the mid chord - the "rotational" circulation and added mass of
  /// a twisting wing.  false (v2): only the motion of the link counts.
  bool pitch_rate_effects{false};
};

/// What a compliant surface remembers from one step to the next.
struct SurfaceState {
  std::vector<double> camber;  ///< per strip: camber / chord, positive = bulge towards the upper side
  double twist{0.0};           ///< aeroelastic twist at the tip, leading edge up positive [rad]
  std::vector<double> lag_1;   ///< per strip: lag states of the unsteady lift [rad]
  std::vector<double> lag_2;
  std::vector<double> previous_alpha;  ///< per strip: angle of attack of the previous step [rad]
  bool alpha_known{false};
  // Dynamic stall (Goman-Khrabrov): attached fraction per strip, the previous |alpha - alpha0| and its
  // low-pass filtered rate.
  std::vector<double> attached;
  std::vector<double> previous_magnitude;
  std::vector<double> magnitude_rate;
  bool magnitude_known{false};
  // Pitch rate of the strips: twist of the previous step and its filtered rate and acceleration.
  std::vector<double> previous_strip_twist;
  std::vector<double> strip_twist_rate;
  std::vector<double> strip_twist_acceleration;
  bool twist_known{false};
  // Written by every call (read by the vortex wake): twist and bound circulation of each strip.
  std::vector<double> strip_twist;  ///< [rad], leading edge up positive
  std::vector<double> circulation;  ///< [m^2/s], along the strip from its root-side to its tip-side boundary
  std::vector<double> lift_coefficient;  ///< [-] of the last call
  /// Degree of separation used by the last call that did not freeze it.  While freeze_separation is
  /// set (the wake's circulation solve inside one step) these values are used instead of the polar's:
  /// separation follows the flow over chord lengths, not within one step, and with it frozen the
  /// coupled lifting-line problem of a stalled strip stays well posed.
  std::vector<double> separation;
  bool freeze_separation{false};

  void reset() { *this = SurfaceState{}; }
};

/// Camber ratio (camber / unsupported length) of a skin strip under a uniform pressure difference:
/// the root of  8 e (T0 + E h max(0, (8/3) e^2 - slack)) = pressure * free_length,  e >= 0.
/// With no slack and no pretension this is the known law  e = 0.3606 (pressure * length / (E h))^(1/3).
double membraneCamber(double pressure, double free_length, double stiffness, double pretension, double slack);

/// Rigid-body motion of the link that carries the surface (world axes).
struct SurfaceMotion {
  Vec3 position{};              ///< link frame origin
  Quat orientation{};           ///< link frame -> world
  Vec3 linear_velocity{};       ///< of the link frame origin
  Vec3 angular_velocity{};
  Vec3 linear_acceleration{};   ///< of the link frame origin; only used for added mass
  Vec3 angular_acceleration{};  ///< only used for added mass
  double flap_rate{0.0};        ///< flap rate with "tip up" positive [rad/s]; drives the passive twist
};

struct StripLoad {
  double alpha{0.0};        ///< angle of attack [rad] (geometric, at the 3/4-chord point)
  double effective_alpha{0.0}; ///< angle of attack the circulation has caught up with [rad]
  double speed{0.0};        ///< air speed in the strip plane [m/s]
  double twist{0.0};        ///< total twist of the strip [rad]
  double camber{0.0};       ///< camber / chord of the skin, positive = bulge towards the upper side
  double separation{0.0};   ///< 0 attached .. 1 separated
  Vec3 lift{};              ///< world axes
  Vec3 drag{};              ///< world axes
  Vec3 added_mass{};        ///< world axes
  Vec3 application_point{}; ///< world axes, relative to the link origin (centre of pressure)
};

struct SurfaceLoads {
  Vec3 force{};                 ///< total force, world axes
  Vec3 torque_about_origin{};   ///< total moment about the link frame origin, world axes
  Vec3 circulatory_force{};     ///< lift + drag part of `force`
  Vec3 added_mass_force{};      ///< added-mass part of `force`
  std::vector<StripLoad> strips; ///< per-strip detail, filled only when requested

  Wrench wrenchAboutOrigin() const { return Wrench{force, torque_about_origin}; }
};

/// Loads of one surface.
/// `air_velocity` is the velocity of the air at the surface in world axes (wind plus any induced flow).
SurfaceLoads computeSurfaceLoads(const SurfaceModel& model, const SurfaceMotion& motion, const Vec3& air_velocity,
                                 double air_density, bool keep_strip_detail = false);

/// The same with the memory of the surface: `state` is read (camber and twist of a compliant skin,
/// lag states of the unsteady lift, dynamic-stall states) and then advanced by `dt`.  With a null
/// state every option that needs memory is off and the result equals the call above.
/// `induced` (optional, one entry per strip, world axes) is the velocity the vortex wake induces at
/// the strip; it is added to `air_velocity` for that strip.
SurfaceLoads computeSurfaceLoads(const SurfaceModel& model, const SurfaceMotion& motion, const Vec3& air_velocity,
                                 double air_density, bool keep_strip_detail, double dt, SurfaceState* state,
                                 const std::vector<Vec3>* induced = nullptr);

/// Builds evenly spaced strips from a planform table (span fraction -> chord and leading-edge offset).
struct PlanformStation {
  double span_fraction{0.0};      ///< 0 root .. 1 tip
  double chord{0.0};              ///< [m]
  double leading_edge_chordwise{0.0};  ///< leading-edge coordinate along chord_axis [m]
};

struct PlanformLayout {
  Vec3 root{};                  ///< link frame: point with chordwise coordinate 0 at span fraction 0
  Vec3 span_axis{0.0, 0.0, 1.0};  ///< unit, link frame: root -> tip along the surface
  double span_length{0.0};      ///< distance root -> tip along span_axis [m]
};

SurfaceGeometry buildSurfaceGeometry(const std::string& name, const std::vector<PlanformStation>& stations,
                                     const PlanformLayout& layout, const Vec3& chord_axis, const Vec3& normal_axis,
                                     int strip_count);

}  // namespace ornithopter
