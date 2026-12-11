#include "ornithopter/bird2.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

#include "ornithopter/airfoil.hpp"
#include "ornithopter/bird2_planform_data.hpp"

namespace ornithopter {

namespace {

// Inertial data of the original SDF (CAD export).  Wing and tail inertia tensors are the ones the
// original file already carried; only their masses had been moved into link "dummy".
constexpr double kBodyComY = 0.023;       // on the plane of symmetry (was 0.0192, see docs/model_changes.md)
constexpr double kBodyComZ = -0.007466;   // unchanged

std::vector<PlanformStation> wingStations(double leading_edge) {
  std::vector<PlanformStation> stations;
  stations.reserve(bird2_data::kWingSpanFraction.size());
  for (std::size_t index = 0; index < bird2_data::kWingSpanFraction.size(); ++index) {
    PlanformStation station;
    station.span_fraction = bird2_data::kWingSpanFraction[index];
    station.chord = bird2_data::kWingChord[index];
    station.leading_edge_chordwise = leading_edge;
    stations.push_back(station);
  }
  return stations;
}

std::vector<PlanformStation> tailStations() {
  std::vector<PlanformStation> stations;
  stations.reserve(bird2_data::kTailPlanform.size());
  for (const bird2_data::PlanformRow& row : bird2_data::kTailPlanform) {
    PlanformStation station;
    station.span_fraction = row.span_fraction;
    station.chord = row.chord * bird2_data::kTailChordScale;
    station.leading_edge_chordwise = row.leading_edge;
    stations.push_back(station);
  }
  return stations;
}

}  // namespace

Bird2AeroOptions::Bird2AeroOptions() {
  body_com_x = kBird2BodyComX;

  // Wing: thin membrane/plate section, aspect ratio 8.7 (Helmbold slope 5.0 /rad), Re about 1e5.
  wing_airfoil.lift_slope = 5.0;
  wing_airfoil.alpha_zero_lift = 0.0;
  wing_airfoil.alpha_stall = degToRad(14.0);
  wing_airfoil.stall_blend = degToRad(4.0);
  wing_airfoil.cd0 = 0.025;
  wing_airfoil.induced_drag_factor = 0.046;
  wing_airfoil.cn_separated = 1.8;
  // Thin skin behind a round spar: only part of the leading-edge suction is reached.  0.6 puts the
  // lift-to-drag ratio of the wing between a flat plate (0) and a round-nosed section (1), where
  // cambered plates at this Reynolds number are measured; it is an estimate, see docs/physics_model.md.
  wing_airfoil.suction_efficiency = 0.6;

  // Tail: flat plate, aspect ratio 2 (Helmbold slope 2.6 /rad), stalls later than the wing.
  tail_airfoil.lift_slope = 2.6;
  tail_airfoil.alpha_zero_lift = 0.0;
  tail_airfoil.alpha_stall = degToRad(18.0);
  tail_airfoil.stall_blend = degToRad(5.0);
  tail_airfoil.cd0 = 0.02;
  tail_airfoil.induced_drag_factor = 0.2;
  tail_airfoil.cn_separated = 1.6;
  tail_airfoil.suction_efficiency = 0.0;  // flat plate with sharp edges

  // Passive feathering of the wing membrane behind the stiff leading-edge spar.
  wing_twist.incidence = 0.0;
  wing_twist.washout = 0.0;
  wing_twist.rate_gain = 0.032;  // middle of the range that flies level (0.030 .. 0.034, docs/physics_model.md)
  wing_twist.span_exponent = 1.0;
  wing_twist.max_dynamic_twist = 0.6;

  // Compliant-skin option: twist compliance at which the membrane wing flies level like the rigid one
  // (softer than 5 rad/(N m) the outer wing stalls on the downstroke).
  wing_membrane.twist_compliance = 6.0;
}

double FinModel::liftSlope() const {
  if (!(area > 0.0) || !(height > 0.0)) {
    return 0.0;
  }
  return finiteWingLiftSlope(height * height / area);
}

double KeelModel::sideArea() const {
  double area = 0.0;
  for (const KeelStation& station : stations) {
    area += station.height * slice_length;
  }
  return area;
}

double KeelModel::headArea() const {
  double area = 0.0;
  for (const KeelStation& station : stations) {
    if (station.x > head_hinge_x) {
      area += station.height * slice_length;
    }
  }
  return area;
}

double KeelModel::sideAreaCentreX() const {
  double area = 0.0;
  double moment = 0.0;
  for (const KeelStation& station : stations) {
    area += station.height;
    moment += station.height * station.x;
  }
  return area > 0.0 ? moment / area : 0.0;
}

double Bird2Model::totalMass() const {
  double total = body.mass;
  for (const RigidBodyProperties& link : surface_bodies) {
    total += link.mass;
  }
  return total;
}

Vec3 Bird2Model::centreOfMass() const {
  Vec3 weighted = body.com * body.mass;
  for (int index = 0; index < kSurfaceCount; ++index) {
    const std::size_t i = static_cast<std::size_t>(index);
    weighted += hinges[i].rest_pose.transformPoint(surface_bodies[i].com) * surface_bodies[i].mass;
  }
  return weighted / totalMass();
}

double Bird2Model::wingArea() const {
  return surfaces[kLeftWing].geometry.area() + surfaces[kRightWing].geometry.area();
}

double Bird2Model::wingSpan() const { return wing_span; }

double Bird2Model::wingAspectRatio() const {
  const double area = wingArea();
  return area > 0.0 ? wing_span * wing_span / area : 0.0;
}

double Bird2Model::meanAerodynamicChord() const { return surfaces[kLeftWing].geometry.meanAerodynamicChord(); }

Bird2Model makeBird2Model(const Bird2AeroOptions& options) {
  Bird2Model model;

  // ---------------------------------------------------------------------------------------- mass properties
  model.body.mass = kBird2TotalMass - 2.0 * kBird2WingMass - 2.0 * kBird2TailHalfMass;
  model.body.com = Vec3{options.body_com_x, kBodyComY, kBodyComZ};
  model.body.inertia = Mat3::inertia(5.79725e-05, 0.000884561, 0.0008822, 3.35936e-05, 2.34318e-05, -7.85447e-06);

  model.surface_bodies[kLeftWing] =
      RigidBodyProperties{kBird2WingMass, Vec3{0.034546, 0.022687, -0.22421},
                          Mat3::inertia(0.00039334, 0.00043498, 4.9572e-05, -3.8751e-06, 3.8497e-05, 3.9291e-05)};
  model.surface_bodies[kRightWing] =
      RigidBodyProperties{kBird2WingMass, Vec3{-0.076465, 0.022688, 0.22422},
                          Mat3::inertia(0.0003933, 0.00043493, 4.9561e-05, -3.8767e-06, -3.8513e-05, -3.9288e-05)};
  model.surface_bodies[kLeftTail] =
      RigidBodyProperties{kBird2TailHalfMass, Vec3{-0.14737, 5.2e-05, -0.042891},
                          Mat3::inertia(2.8137e-06, 1.9017e-05, 1.6205e-05, 4.3881e-09, -1.4142e-06, 1.5548e-09)};
  model.surface_bodies[kRightTail] =
      RigidBodyProperties{kBird2TailHalfMass, Vec3{-0.14738, 5.2e-05, 0.042883},
                          Mat3::inertia(2.8136e-06, 1.9016e-05, 1.6204e-05, 4.4027e-09, 1.414e-06, -1.5539e-09)};

  // ------------------------------------------------------------------------------------------------- hinges
  HingeDefinition& left_wing = model.hinges[kLeftWing];
  left_wing.joint_name = "joint_4";
  left_wing.link_name = "link_4";
  left_wing.rest_pose = Pose{Vec3{0.0, 0.0315, 0.0375}, Quat::fromRpy(1.5708, 0.0, 0.0)};
  left_wing.joint_axis = Vec3{-1.0, 0.0, 0.0};
  left_wing.up_sign = -1.0;  // rotation about body -x lowers the left tip

  HingeDefinition& right_wing = model.hinges[kRightWing];
  right_wing.joint_name = "joint_6";
  right_wing.link_name = "link_6";
  right_wing.rest_pose = Pose{Vec3{0.109, 0.014499, 0.0375}, Quat::fromRpy(1.5708, 7e-06, 7e-06)};
  right_wing.joint_axis = Vec3{-1.0, 0.0, 0.0};
  right_wing.up_sign = 1.0;  // rotation about body -x raises the right tip

  for (HingeDefinition* wing : {&left_wing, &right_wing}) {
    wing->lower_limit = -kBird2WingJointLimit;
    wing->upper_limit = kBird2WingJointLimit;
    wing->effort_limit = 8.0;
    wing->velocity_limit = 80.0;
    wing->damping = 0.001;
  }

  HingeDefinition& left_tail = model.hinges[kLeftTail];
  left_tail.joint_name = "joint_8";
  left_tail.link_name = "link_8";
  HingeDefinition& right_tail = model.hinges[kRightTail];
  right_tail.joint_name = "joint_10";
  right_tail.link_name = "link_10";
  for (HingeDefinition* tail : {&left_tail, &right_tail}) {
    tail->rest_pose = Pose{Vec3{-0.14971, 0.023, 0.0265}, Quat::fromRpy(1.5708, 0.0, 0.0)};
    tail->joint_axis = Vec3{0.0, 0.0, 1.0};
    tail->up_sign = -1.0;  // a positive joint angle lowers the trailing edge
    tail->lower_limit = -0.52;
    tail->upper_limit = 0.52;
    tail->effort_limit = 1.0;
    tail->velocity_limit = 20.0;
    tail->damping = 0.0005;
  }

  // ----------------------------------------------------------------------------------------------- surfaces
  const double dihedral = std::atan(bird2_data::kWingDihedralSlope);
  const double cos_dihedral = std::cos(dihedral);
  const double sin_dihedral = std::sin(dihedral);
  const Vec3 chord_axis{1.0, 0.0, 0.0};

  PlanformLayout left_layout;
  left_layout.root = Vec3{0.0, bird2_data::kWingRootHeight, 0.0};
  left_layout.span_axis = Vec3{0.0, sin_dihedral, -cos_dihedral};
  left_layout.span_length = bird2_data::kWingSpanLength / cos_dihedral;
  model.surfaces[kLeftWing].geometry =
      buildSurfaceGeometry("left_wing", wingStations(bird2_data::kLeftWingLeadingEdge), left_layout, chord_axis,
                           Vec3{0.0, cos_dihedral, sin_dihedral}, options.wing_strips);

  PlanformLayout right_layout = left_layout;
  right_layout.span_axis = Vec3{0.0, sin_dihedral, cos_dihedral};
  model.surfaces[kRightWing].geometry =
      buildSurfaceGeometry("right_wing", wingStations(bird2_data::kRightWingLeadingEdge), right_layout, chord_axis,
                           Vec3{0.0, cos_dihedral, -sin_dihedral}, options.wing_strips);

  PlanformLayout left_tail_layout;
  left_tail_layout.root = Vec3{0.0, 0.0, 0.0};
  left_tail_layout.span_axis = Vec3{0.0, 0.0, -1.0};
  left_tail_layout.span_length = bird2_data::kTailSpanLength;
  model.surfaces[kLeftTail].geometry = buildSurfaceGeometry("left_tail", tailStations(), left_tail_layout, chord_axis,
                                                            Vec3{0.0, 1.0, 0.0}, options.tail_strips);

  PlanformLayout right_tail_layout = left_tail_layout;
  right_tail_layout.span_axis = Vec3{0.0, 0.0, 1.0};
  model.surfaces[kRightTail].geometry = buildSurfaceGeometry("right_tail", tailStations(), right_tail_layout,
                                                             chord_axis, Vec3{0.0, 1.0, 0.0}, options.tail_strips);

  for (int index : {static_cast<int>(kLeftWing), static_cast<int>(kRightWing)}) {
    SurfaceModel& wing = model.surfaces[static_cast<std::size_t>(index)];
    wing.airfoil = options.wing_airfoil;
    wing.twist = options.wing_twist;
    wing.membrane = options.wing_membrane;
    wing.unsteady = options.wing_unsteady;
    wing.added_mass_factor = options.wing_added_mass_factor;
  }
  for (int index : {static_cast<int>(kLeftTail), static_cast<int>(kRightTail)}) {
    SurfaceModel& tail = model.surfaces[static_cast<std::size_t>(index)];
    tail.airfoil = options.tail_airfoil;
    tail.twist = TwistModel{};  // rigid plate
    tail.membrane = MembraneParams{};
    tail.added_mass_factor = options.tail_added_mass_factor;
  }

  model.body_drag = options.body_drag;
  model.downwash = options.downwash;

  // Side view of the fuselage from the mesh data, unless the caller supplied stations of his own.
  model.keel = options.keel;
  if (model.keel.stations.empty()) {
    model.keel.slice_length = bird2_data::kKeelSliceLength;
    model.keel.stations.reserve(bird2_data::kKeelSilhouette.size());
    for (const bird2_data::KeelRow& row : bird2_data::kKeelSilhouette) {
      model.keel.stations.push_back(KeelStation{row.x, row.height, row.z});
    }
  }
  model.keel.plane_y = model.symmetry_plane_y;
  model.fin = options.fin;

  // Tip-to-tip span with the wings at rest (body y of both tips).
  const Vec3 left_tip = left_wing.rest_pose.transformPoint(left_layout.root +
                                                           left_layout.span_axis * left_layout.span_length);
  const Vec3 right_tip = right_wing.rest_pose.transformPoint(right_layout.root +
                                                             right_layout.span_axis * right_layout.span_length);
  model.wing_span = std::fabs(left_tip.y - right_tip.y);
  return model;
}

double legacyLiftAt(double frequency_hz) {
  if (!(frequency_hz > 0.0)) {
    return 0.0;
  }
  if (frequency_hz <= 1.0) {
    return kLegacyLiftTable[0] * frequency_hz;
  }
  if (frequency_hz >= 8.0) {
    return kLegacyLiftTable[7];
  }
  const double below = std::floor(frequency_hz);
  const std::size_t index = static_cast<std::size_t>(below) - 1;
  const double weight = frequency_hz - below;
  return kLegacyLiftTable[index] + weight * (kLegacyLiftTable[index + 1] - kLegacyLiftTable[index]);
}

}  // namespace ornithopter
