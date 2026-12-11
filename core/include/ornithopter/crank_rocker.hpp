// Planar four-bar crank-rocker: the gearbox crank turns continuously, the wing spar is the rocker.
//
//        P  (pushrod joint on the wing lever)
//       / \            crank_radius   r = |O C|
//      /   \  rocker   coupler_length l = |C P|   (pushrod)
//     C     \          rocker_length  a = |H P|   (lever on the wing spar)
//    (crank)  H        ground_length  d = |O H|   (crank shaft to wing hinge)
//     O --------
//
// rockerAngle(crank_angle) is the wing flap angle measured from mid-stroke.
#pragma once

namespace ornithopter {

struct CrankRockerGeometry {
  // Defaults = designSymmetric(0.35 rad, 5 mm crank, 16 mm lever): +/-20 deg wing stroke.
  double crank_radius{0.005};       ///< [m]
  double coupler_length{0.036923};  ///< [m]
  double rocker_length{0.016};      ///< [m]
  double ground_length{0.033650};   ///< [m]
};

class CrankRocker {
 public:
  /// Throws std::invalid_argument when the lengths do not form a crank-rocker (crank fully rotatable).
  explicit CrankRocker(const CrankRockerGeometry& geometry);

  /// Link lengths for a rocker that swings +/- `amplitude` symmetrically about the position where the
  /// lever is perpendicular to the ground link.  Requires rocker_length * sin(amplitude) > crank_radius.
  static CrankRockerGeometry designSymmetric(double amplitude, double crank_radius, double rocker_length);

  /// The same symmetric swing, designed from the lever and the distance between crank shaft and wing
  /// hinge (the two lengths fixed by the airframe).  Crank radius and pushrod length follow, and
  /// every amplitude 0 < amplitude < pi/2 gives a valid crank-rocker: a smaller stroke simply
  /// needs a smaller crank radius.
  static CrankRockerGeometry designForHinge(double amplitude, double rocker_length, double ground_length);

  /// Rocker (wing) angle relative to mid-stroke for a crank angle [rad].
  double rockerAngle(double crank_angle) const;

  /// Kinematic ratio d(rocker angle) / d(crank angle).
  double ratio(double crank_angle) const;

  /// Derivative of the ratio with respect to the crank angle.
  double ratioDerivative(double crank_angle) const;

  /// Half of the total rocker swing [rad].
  double amplitude() const { return amplitude_; }

  /// Smallest angle between pushrod and lever over a revolution [rad] (quality of force transmission).
  double minTransmissionAngle() const { return min_transmission_angle_; }

  /// Crank angle in [0, 2 pi) whose rocker angle is closest to `rocker_angle` (used to start in step).
  double crankAngleNear(double rocker_angle) const;

  const CrankRockerGeometry& geometry() const { return geometry_; }

 private:
  double rawRockerDirection(double crank_angle) const;

  CrankRockerGeometry geometry_;
  double mid_direction_{0.0};
  double amplitude_{0.0};
  double min_transmission_angle_{0.0};
};

}  // namespace ornithopter
