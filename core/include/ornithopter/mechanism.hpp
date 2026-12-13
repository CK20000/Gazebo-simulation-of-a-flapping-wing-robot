// Flapping mechanisms: a general planar four-bar per wing and the way the two wings share the crank.
//
// Each wing hinge is driven by a crank - pushrod (coupler) - lever (rocker) four-bar lying in the
// plane normal to the hinge axis.  Coordinates of that plane, for each side separately (mirror
// images of each other):
//
//     u  horizontal, from the plane of symmetry towards that wing's tip
//     v  up
//
// The crank centre O is the origin; the wing hinge H is at (hinge_u, hinge_v).  The lever is fixed to
// the wing spar; its direction (H -> lever joint P) is lever_angle when the wing angle is zero.  A
// rotation of the lever from +u towards +v raises the wing tip, so the wing angle (tip up positive) is
//     wing angle = direction(H -> P) - lever_angle.
//
// Layouts:
//   dual_crank    each wing has its own crank; the two output gears mesh, so the cranks turn in
//                 opposite directions and both sides see the same crank angle in their own (mirrored)
//                 coordinates: the wings move exactly alike.  (v2's simulator assumed this.)
//   single_crank  both pushrods on one crank pin on the plane of symmetry.  Seen in the mirrored
//                 coordinates of the right side the pin turns backwards: the right four-bar runs at
//                 crank angle pi - psi.  Unless both hinges sit straight above the crank the wings then
//                 flap with a phase difference.
//   plane_crank   the gears lie parallel to the body: the crank turns about a lateral axis in the plane
//                 of symmetry and drives each lever through a pushrod with ball joints (a spatial RSSR
//                 linkage, PlaneCrank below).  Left and right are mirror images at every instant, so the
//                 wings flap exactly alike with one crank shaft (crank arms on both sides of the keel).
#pragma once

#include <memory>
#include <string>
#include <vector>

namespace ornithopter {

/// What the drive and the analysis need from the linkage of one wing (FourBar or PlaneCrank).
class WingLinkage {
 public:
  virtual ~WingLinkage() = default;

  /// Direction of the lever (hinge -> lever joint) in the plane normal to the hinge [rad].
  virtual double leverDirection(double crank_angle) const = 0;
  /// Wing angle (tip up positive) [rad].
  virtual double wingAngle(double crank_angle) const;
  /// d(wing angle) / d(crank angle).
  virtual double ratio(double crank_angle) const = 0;
  /// Angle between pushrod and lever motion [rad]; 90 deg is ideal force transmission.
  virtual double transmissionAngle(double crank_angle) const = 0;
  /// Hinge torque per unit pushrod force [m] (lever length times the sine of the transmission angle).
  virtual double pushrodLeverArm(double crank_angle) const = 0;
  /// Lever on the wing spar [m].
  virtual double leverLength() const = 0;
  /// Crank angle in [0, 2 pi) whose wing angle is closest to `wing_angle` (used to start in step).
  double crankAngleNear(double wing_angle) const;

  double angleMin() const { return angle_min_; }
  double angleMax() const { return angle_max_; }
  double amplitude() const { return 0.5 * (angle_max_ - angle_min_); }
  double midStroke() const { return 0.5 * (angle_max_ + angle_min_); }
  /// Direction of the lever at the middle of the stroke [rad].
  double midDirection() const { return 0.5 * (direction_min_ + direction_max_); }
  /// Crank angles at the top and the bottom of the stroke [rad, 0 .. 2 pi).
  double crankAngleAtTop() const { return crank_at_max_; }
  double crankAngleAtBottom() const { return crank_at_min_; }
  /// Time of the downstroke over time of the upstroke at constant crank speed, for a crank turning
  /// towards increasing crank angle (quick-return ratio; 1 = symmetric).
  double downstrokeRatio() const { return downstroke_ratio_; }
  double minTransmissionAngle() const { return min_transmission_; }
  /// Largest |pushrod force| per unit hinge torque over a revolution [1/m] (pushrod load factor).
  double maxPushrodForcePerTorque() const { return max_force_per_torque_; }

 protected:
  /// Samples a revolution and fills the summary values (call at the end of a derived constructor).
  void analyse(double lever_angle);

  double lever_angle_{0.0};
  double direction_min_{0.0};
  double direction_max_{0.0};
  double angle_min_{0.0};
  double angle_max_{0.0};
  double crank_at_min_{0.0};
  double crank_at_max_{0.0};
  double downstroke_ratio_{1.0};
  double min_transmission_{0.0};
  double max_force_per_torque_{0.0};
};

/// Defaults: v2's crank-rocker (designSymmetricFourBar(0.35, 0.016, 0.03365)), +/-20 deg stroke.
struct FourBarGeometry {
  double crank_radius{0.0050000053};  ///< r = |O C| [m]
  double coupler_length{0.0369231966};///< l = |C P| (pushrod) [m]
  double rocker_length{0.016};        ///< a = |H P| (lever on the wing spar) [m]
  double hinge_u{0.0};                ///< H relative to O, towards the tip [m]
  double hinge_v{0.03365};            ///< H relative to O, up [m]
  int branch{-1};                     ///< assembly: +1 lever joint P on the left of H -> C (u right, v up), -1 on the right
  double lever_angle{-3.141592653589793};  ///< direction of H -> P at zero wing angle [rad]
};

/// Kinematics of one four-bar.  The crank angle is measured from +u towards +v.
class FourBar : public WingLinkage {
 public:
  /// Throws std::invalid_argument when the crank cannot turn fully (not a crank-rocker).
  explicit FourBar(const FourBarGeometry& geometry);

  double leverDirection(double crank_angle) const override;
  double ratio(double crank_angle) const override;
  double transmissionAngle(double crank_angle) const override;
  double pushrodLeverArm(double crank_angle) const override;
  double leverLength() const override { return geometry_.rocker_length; }

  const FourBarGeometry& geometry() const { return geometry_; }

  /// Lever joint P and crank pin C in the plane for a crank angle (for drawings and checks).
  void points(double crank_angle, double& pin_u, double& pin_v, double& joint_u, double& joint_v) const;

 private:
  FourBarGeometry geometry_;
};

/// Crank in the plane of symmetry (lateral crank axis) driving the lever of the left wing through a
/// pushrod with ball joints.  Left-side coordinates, crank centre at the origin: x forward, y towards
/// the left tip, z up.  The crank pin runs on the circle (r cos psi, s, r sin psi) (crank angle from
/// +x towards +z), the lever joint on the circle (lever_x, hinge_y + a cos phi, hinge_z + a sin phi)
/// about the wing hinge (axis along x through (., hinge_y, hinge_z)); wing angle = phi - lever_angle.
/// The right side is the mirror image (pin at -s), so both wings follow the same wing angle.
struct PlaneCrankGeometry {
  double crank_radius{0.0068};   ///< r [m]
  double pin_offset{0.004};      ///< s: crank pin (ball centre) from the plane of symmetry [m]
  double coupler_length{0.03};   ///< l: pushrod, ball centre to ball centre [m]
  double rocker_length{0.02};    ///< a: lever on the wing spar [m]
  double lever_x{0.0};           ///< plane of the lever joint, forward of the crank centre [m] (0 = equal down/upstroke time)
  double hinge_y{0.0085};        ///< wing hinge from the plane of symmetry [m]
  double hinge_z{0.03365};       ///< wing hinge above the crank centre [m]
  int branch{1};                 ///< assembly: +1 or -1 (which of the two lever positions)
  double lever_angle{0.0};       ///< direction of the lever at zero wing angle, from +y towards +z [rad]
};

class PlaneCrank : public WingLinkage {
 public:
  /// Throws std::invalid_argument when the linkage cannot be assembled at every crank angle.
  explicit PlaneCrank(const PlaneCrankGeometry& geometry);

  double leverDirection(double crank_angle) const override;
  double ratio(double crank_angle) const override;
  double transmissionAngle(double crank_angle) const override;
  double pushrodLeverArm(double crank_angle) const override;
  double leverLength() const override { return geometry_.rocker_length; }

  const PlaneCrankGeometry& geometry() const { return geometry_; }
  /// Crank pin and lever joint of the left side [m] (x forward, y left, z up, crank centre at the origin).
  void points(double crank_angle, double pin[3], double joint[3]) const;

 private:
  PlaneCrankGeometry geometry_;
};

enum class MechanismLayout { kDualCrank, kSingleCrank, kPlaneCrank };

MechanismLayout parseMechanismLayout(const std::string& text);
std::string mechanismLayoutName(MechanismLayout layout);

/// The two sides together.  The left linkage is given; the right one is its mirror image.
class FlapMechanism {
 public:
  /// Planar four-bars, dual or single crank.
  FlapMechanism(const FourBarGeometry& left, MechanismLayout layout);
  /// Crank in the plane of symmetry (layout plane_crank).
  explicit FlapMechanism(const PlaneCrankGeometry& left);

  /// Wing angle and kinematic ratio of one side (0 = left, 1 = right) at crank angle psi.
  double wingAngle(int side, double crank_angle) const;
  double ratio(int side, double crank_angle) const;
  /// Crank angle of the linkage of that side.
  double sideCrankAngle(int side, double crank_angle) const;
  /// Hinge torque per unit pushrod force of that side [m].
  double pushrodLeverArm(int side, double crank_angle) const;

  const WingLinkage& linkage() const { return *linkage_; }
  /// The planar four-bar (throws for the plane crank).
  const FourBar& fourBar() const;
  MechanismLayout layout() const { return layout_; }
  /// Phase lag of the right wing behind the left one [rad] (0 for the dual and the plane crank).
  double phaseDifference() const;
  /// Crank angle in [0, 2 pi) at which the mean of the two wing angles is closest to `mean_angle`.
  double crankAngleNear(double mean_angle) const;

 private:
  std::shared_ptr<const WingLinkage> linkage_;
  MechanismLayout layout_;
};

/// v2's design rule: a four-bar that swings the lever +/- amplitude symmetrically about the position
/// perpendicular to the ground line, from lever length and crank-to-hinge distance (hinge straight
/// above the crank).  lever_angle is chosen so that the stroke is centred on zero wing angle.
FourBarGeometry designSymmetricFourBar(double amplitude, double rocker_length, double hinge_distance);

/// Requirements for a four-bar designed by designFourBar().
struct FourBarTarget {
  double amplitude{0.5};          ///< half stroke [rad]
  double mid_stroke{0.0};         ///< wing angle at the middle of the stroke [rad] (stroke bias, up positive)
  double downstroke_ratio{1.0};   ///< time of downstroke / time of upstroke (quick return), 1 = symmetric
  double rocker_length{0.016};    ///< lever on the wing spar [m]
  double hinge_u{0.0};            ///< crank centre -> hinge, towards the tip [m]
  double hinge_v{0.034};          ///< crank centre -> hinge, up [m]
};

/// Crank radius, pushrod length and lever angle that meet the target with the crank centre and the
/// hinge where they are (Newton iteration on the swing and the time ratio).  Throws when the target
/// cannot be reached with a crank-rocker.
FourBarGeometry designFourBar(const FourBarTarget& target);

/// Requirements for a plane-crank linkage designed by designPlaneCrank().
struct PlaneCrankTarget {
  double amplitude{0.35};        ///< half stroke [rad]
  double mid_stroke{0.0};        ///< wing angle at the middle of the stroke [rad]
  double rocker_length{0.02};
  double pin_offset{0.004};
  double lever_x{0.0};
  double hinge_y{0.0085};
  double hinge_z{0.03365};
};

/// Crank radius and pushrod length for the stroke amplitude, with the pushrod length chosen for the
/// best smallest transmission angle; lever_angle sets the middle of the stroke.  Throws when no
/// assemblable linkage reaches the amplitude.
PlaneCrankGeometry designPlaneCrank(const PlaneCrankTarget& target);

}  // namespace ornithopter
