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

#include "ornithopter/math.hpp"
#include "ornithopter/surface.hpp"

namespace ornithopter {

/// Mass properties of one link, in the link frame; inertia about the centre of mass.
struct RigidBodyProperties {
  double mass{0.0};
  Vec3 com{};
  Mat3 inertia{};
};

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

/// Quasi-steady drag of the fuselage and everything that is not a lifting surface.
/// The lateral (y) part is zero by default: side forces come from the keel model below.
struct BodyDragModel {
  Vec3 drag_area{0.004, 0.0, 0.010};       ///< Cd*A for flow along body x, y, z [m^2]
  Vec3 reference_point{0.0, 0.023, 0.0};   ///< where the drag acts, body frame [m]
};

/// One slice of the side view of the fuselage.
struct KeelStation {
  double x{0.0};       ///< body x of the slice centre [m]
  double height{0.0};  ///< side-view height of the slice [m]
  double z{0.0};       ///< body z of its centroid [m]
};

/// The fuselage of bird2 is a flat plate in the plane of symmetry: in a sideslip it is a long, low
/// fin.  Every slice feels the local cross-flow v (body yaw rate included) and the local axial
/// flow u, and answers with a side force per unit side area of
///     -(1/2) rho (potential_factor * |u| * v + vortex_factor * v * |v|)
/// (attached slender-plate part + cross-flow part; the form Kp sin cos + Kv sin^2 of Polhamus).
/// The front slices form the head.  In the 3-D model the head is part of the plate (fixed).  With
/// head_max_deflection > 0 the head is treated as hinged about a vertical axis at head_hinge_x and
/// turned by a servo: a small rudder ahead of the centre of mass.
struct KeelModel {
  std::vector<KeelStation> stations;
  double slice_length{0.0};          ///< length of one slice along x [m]
  double plane_y{0.023};             ///< body y of the plate [m]
  double potential_factor{0.35};     ///< Kp, about pi/2 * (height / length) of the plate
  double vortex_factor{1.8};         ///< Kv, the cross-flow drag coefficient of a flat plate
  double head_hinge_x{0.150};        ///< slices ahead of this x belong to the head [m]
  double head_max_deflection{0.0};   ///< largest head yaw [rad]; 0 = fixed head, as built
  double head_time_constant{0.06};   ///< lag of the head servo [s]

  double sideArea() const;
  double headArea() const;
  /// Body x of the centroid of the side area [m].
  double sideAreaCentreX() const;
};

/// Optional vertical fin on top of the rear fuselage.  The 3-D model has none (area 0 = as built):
/// its only vertical surface is the fuselage plate, whose side area is centred close to the centre
/// of mass.  A fin behind the centre of mass is what gives a tailless-looking bird its weathercock
/// stability; it is a flat plate that can be glued onto the fuselage plate.
struct FinModel {
  double area{0.0};                    ///< [m^2]; 0 = no fin
  double height{0.09};                 ///< span of the fin above the fuselage [m] (with the area: aspect ratio)
  Vec3 position{-0.15, 0.023, 0.09};   ///< centre of the fin, body frame [m]
  double cross_flow_drag{1.2};         ///< drag coefficient for flow normal to the plate

  /// Side-force slope of the plate [1/rad] (Helmbold, aspect ratio height^2 / area).
  double liftSlope() const;
};

/// Wing downwash at the tail: the tail sees the air deflected by epsilon = factor * CL_wing.
struct DownwashModel {
  double factor{0.073};         ///< d(epsilon)/d(CL_wing) [rad], about 2 / (pi * AR)
  double time_constant{0.05};   ///< lag of the downwash behind the wing lift [s]
};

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

}  // namespace ornithopter
