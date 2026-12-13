// Mass properties of a link and the aerodynamics of everything that is not a lifting surface:
// fuselage drag, the side force of a flat fuselage plate ("keel"), an optional vertical fin and the
// simple wing downwash at the tail used when the vortex wake is switched off.
//
// Geometry of the keel, fin and drag point is given in the flight frame of the body (x forward,
// y left, z up), measured from the origin of the body link.  For most models (ROS REP-103) the flight
// frame is the body link frame itself.
#pragma once

#include <vector>

#include "ornithopter/math.hpp"

namespace ornithopter {

/// Mass properties of one link, in the link frame; inertia about the centre of mass.
struct RigidBodyProperties {
  double mass{0.0};
  Vec3 com{};
  Mat3 inertia{};
};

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

}  // namespace ornithopter
