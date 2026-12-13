// The bird2 ornithopter as the physics library sees it: links, hinges, mass properties and
// lifting surfaces.  The numbers mirror models/bird2/model.sdf (tools/check_consistency.py
// compares the two), so the Windows test simulation and the Gazebo model describe the same bird.
//
// Frames: the body frame is the frame of link "dummy" (x forward, y left, z up).  The plane of
// symmetry of the airframe is y = 0.023 m, not y = 0 (that is how the CAD export placed it).
#pragma once

#include <array>
#include <string>
#include <vector>

#include "ornithopter/body_aero.hpp"
#include "ornithopter/json.hpp"
#include "ornithopter/math.hpp"
#include "ornithopter/surface.hpp"

namespace ornithopter {

/// One revolute joint between the body and a moving surface.
struct HingeDefinition {
  std::string joint_name;
  std::string link_name;
  Pose rest_pose{};              ///< child link frame in the body frame at zero joint angle
  Vec3 joint_axis{1.0, 0.0, 0.0}; ///< unit, in the child link frame (SDF <axis><xyz>)
  double up_sign{1.0};           ///< +1: a positive joint angle raises the wing tip / tail trailing edge
  double lower_limit{-1.0};      ///< joint coordinate [rad]
  double upper_limit{1.0};       ///< joint coordinate [rad]
  double effort_limit{1.0};      ///< [N m]
  double velocity_limit{50.0};   ///< [rad/s]
  double damping{0.0};           ///< [N m s / rad]

  /// Axis about which a positive rotation raises the tip / trailing edge, in the child link frame.
  Vec3 upAxis() const { return joint_axis * up_sign; }
};

/// Index of the four moving surfaces everywhere in the library.
enum SurfaceIndex : int { kLeftWing = 0, kRightWing = 1, kLeftTail = 2, kRightTail = 3, kSurfaceCount = 4 };

/// Knobs of the aerodynamic model that are not geometry (everything a calibration may touch).
struct Bird2AeroOptions {
  int wing_strips{12};
  int tail_strips{8};
  AirfoilParams wing_airfoil{};
  AirfoilParams tail_airfoil{};
  TwistModel wing_twist{};
  MembraneParams wing_membrane{};   ///< compliant wing skin (off by default: rigid plate with a twist law)
  UnsteadyParams wing_unsteady{};   ///< lag of the wing lift behind the angle of attack (off by default)
  double wing_added_mass_factor{1.0};
  double tail_added_mass_factor{1.0};
  BodyDragModel body_drag{};
  DownwashModel downwash{};
  KeelModel keel{};                 ///< stations are filled from the mesh data by makeBird2Model
  FinModel fin{};                   ///< optional vertical fin (none by default, as in the 3-D model)
  /// x of the centre of mass of the fuselage link [m] (battery position).  Studies with the command-line
  /// tool may move it; a simulator takes the centre of mass from model.sdf, which carries the default.
  double body_com_x{0.0};

  Bird2AeroOptions();
};

struct Bird2Model {
  std::string body_link{"dummy"};
  RigidBodyProperties body{};
  std::array<RigidBodyProperties, kSurfaceCount> surface_bodies{};
  std::array<HingeDefinition, kSurfaceCount> hinges{};
  std::array<SurfaceModel, kSurfaceCount> surfaces{};
  BodyDragModel body_drag{};
  DownwashModel downwash{};
  KeelModel keel{};
  FinModel fin{};
  double symmetry_plane_y{0.023};
  double wing_span{0.0};  ///< tip-to-tip span of the wings at zero flap angle [m]

  double totalMass() const;
  /// Centre of mass of the whole bird with all joints at zero, body frame.
  Vec3 centreOfMass() const;
  /// Planform area of both wings [m^2].
  double wingArea() const;
  /// Tip-to-tip span of the wings at zero flap angle [m].
  double wingSpan() const;
  double wingAspectRatio() const;
  double meanAerodynamicChord() const;
};

/// Total mass of the original model (everything was lumped into link "dummy") [kg].
inline constexpr double kBird2TotalMass = 0.4080716;
/// CAD masses restored on the moving links [kg] (CAD density reproduces the inertia tensors of the SDF).
inline constexpr double kBird2WingMass = 0.01963;
inline constexpr double kBird2TailHalfMass = 0.00448;
/// Flapping amplitude of the original controller [rad].
inline constexpr double kBird2FlapAmplitude = 0.35;
/// Hard stops of the wing joints [rad]: just outside the +/-0.35 rad stroke of the crank mechanism
/// (the original +/-0.349 rad limits were inside the stroke).
inline constexpr double kBird2WingJointLimit = 0.45;
/// x of the centre of mass of link "dummy" (fuselage + battery + drive) [m].  The original value
/// 0.018317 puts the bird's centre of mass behind its neutral point (pitch-unstable once lift acts
/// on the wings instead of on the centre of mass); this value gives a static margin of 10 % of the
/// mean chord at the cruise speed.  A larger margin stiffens the pitch axis but asks the tail for
/// more up elevator, and the pitching of the fuselage with every wingbeat grows with it.
inline constexpr double kBird2BodyComX = 0.0650;

Bird2Model makeBird2Model(const Bird2AeroOptions& options = Bird2AeroOptions());

/// Lift [N] that the original lift_drag_plugin applied at whole-number flapping frequencies 1..8 Hz.
/// Kept as reference data for the comparison in Step 3; the new model never uses it for forces.
inline constexpr std::array<double, 8> kLegacyLiftTable = {0.0008872,  0.06861017, 1.70014306, 3.8030878,
                                                           4.29144139, 6.6919642,  8.24759058, 10.46655156};

/// Linear interpolation of the legacy table: 0 N at 0 Hz, the 8 Hz value above 8 Hz.
double legacyLiftAt(double frequency_hz);

/// bird2 as v2 simulated it, written as an airframe description (airframes/bird2/airframe.json):
/// geometry from makeBird2Model and its planform data, every other number from v2's defaults.
Json bird2AirframeJson();

}  // namespace ornithopter
