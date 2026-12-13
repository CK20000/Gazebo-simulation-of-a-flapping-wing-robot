#include "ornithopter/bird2.hpp"

#include <cmath>
#include <cstddef>
#include <vector>

#include "ornithopter/airfoil.hpp"
#include "ornithopter/bird2_planform_data.hpp"
#include "ornithopter/json.hpp"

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

// ------------------------------------------------------------------------------------- airframe export

namespace {

Json vec3Json(const Vec3& v) { return Json::array({v.x, v.y, v.z}); }

Json inertiaJson(const Mat3& inertia) {
  Json json = Json::object();
  json.set("ixx", inertia(0, 0));
  json.set("iyy", inertia(1, 1));
  json.set("izz", inertia(2, 2));
  json.set("ixy", inertia(0, 1));
  json.set("ixz", inertia(0, 2));
  json.set("iyz", inertia(1, 2));
  return json;
}

Json stationsJson(const std::vector<PlanformStation>& stations) {
  Json rows = Json::array();
  for (const PlanformStation& station : stations) {
    rows.push(Json::array({station.span_fraction, station.chord, station.leading_edge_chordwise}));
  }
  return rows;
}

Json sectionJson(const AirfoilParams& polar, double oswald) {
  // v2 gave finite-wing values; they are kept as 3-D overrides so that the quasi-steady model is
  // exactly v2, and the 2-D section (2 pi) is used when the vortex wake is switched on.
  Json json = Json::object();
  json.set("lift_slope_2d", 2.0 * kPi);
  json.set("lift_slope_3d", polar.lift_slope);
  json.set("induced_drag_factor_3d", polar.induced_drag_factor);
  json.set("oswald_efficiency", oswald);
  json.set("alpha_zero_lift", polar.alpha_zero_lift);
  json.set("alpha_stall", polar.alpha_stall);
  json.set("stall_blend", polar.stall_blend);
  json.set("cd0", polar.cd0);
  json.set("cn_separated", polar.cn_separated);
  json.set("suction_efficiency", polar.suction_efficiency);
  return json;
}

}  // namespace

Json bird2AirframeJson() {
  const Bird2AeroOptions options;
  const Bird2Model model = makeBird2Model(options);
  Json root = Json::object();
  root.set("format", "ornithopter-airframe/1");
  root.set("name", "bird2");
  root.set("description",
           "bird2 as simulated by v2 (crank-rocker, +/-20 deg stroke, quasi-steady aerodynamics). Written by "
           "ornithopter_cli export-bird2 from the v2 model code; regression reference for v3.");

  // ---- links -------------------------------------------------------------------------------------------
  Json links = Json::array();
  Json body = Json::object();
  body.set("name", model.body_link);
  body.set("mass", model.body.mass);
  body.set("com", vec3Json(model.body.com));
  body.set("inertia", inertiaJson(model.body.inertia));
  links.push(body);
  const char* side_names[kSurfaceCount] = {"left", "right", "left", "right"};
  (void)side_names;
  for (int index = 0; index < kSurfaceCount; ++index) {
    const std::size_t i = static_cast<std::size_t>(index);
    const HingeDefinition& hinge = model.hinges[i];
    Json link = Json::object();
    link.set("name", hinge.link_name);
    link.set("parent", model.body_link);
    Json joint = Json::object();
    joint.set("name", hinge.joint_name);
    joint.set("type", "revolute");
    joint.set("xyz", vec3Json(hinge.rest_pose.position));
    // RPY of the rest orientation (the v2 values were given as RPY).
    const Quat& q = hinge.rest_pose.orientation;
    const double roll = std::atan2(2.0 * (q.w * q.x + q.y * q.z), 1.0 - 2.0 * (q.x * q.x + q.y * q.y));
    const double pitch = std::asin(clampValue(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0));
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    joint.set("rpy", Json::array({roll, pitch, yaw}));
    joint.set("axis", vec3Json(hinge.joint_axis));
    joint.set("lower", hinge.lower_limit);
    joint.set("upper", hinge.upper_limit);
    joint.set("effort", hinge.effort_limit);
    joint.set("velocity", hinge.velocity_limit);
    joint.set("damping", hinge.damping);
    link.set("joint", joint);
    link.set("mass", model.surface_bodies[i].mass);
    link.set("com", vec3Json(model.surface_bodies[i].com));
    link.set("inertia", inertiaJson(model.surface_bodies[i].inertia));
    links.push(link);
  }
  root.set("links", links);

  // ---- surfaces: the same planform tables and layouts makeBird2Model builds from ------------------------
  const double dihedral = std::atan(bird2_data::kWingDihedralSlope);
  const double cos_dihedral = std::cos(dihedral);
  const double sin_dihedral = std::sin(dihedral);
  Json surfaces = Json::array();
  const auto wing = [&](const char* name, const char* link, const char* side, const char* partner, double leading_edge,
                        const Vec3& span_axis, const Vec3& normal_axis, const char* joint, double up_sign) {
    Json surface = Json::object();
    surface.set("name", name);
    surface.set("link", link);
    surface.set("role", "wing");
    surface.set("side", side);
    surface.set("partner", partner);
    Json planform = Json::object();
    planform.set("root", vec3Json(Vec3{0.0, bird2_data::kWingRootHeight, 0.0}));
    planform.set("span_axis", vec3Json(span_axis));
    planform.set("span_length", bird2_data::kWingSpanLength / cos_dihedral);
    planform.set("chord_axis", vec3Json(Vec3{1.0, 0.0, 0.0}));
    planform.set("normal_axis", vec3Json(normal_axis));
    planform.set("stations", stationsJson(wingStations(leading_edge)));
    surface.set("planform", planform);
    surface.set("strips", options.wing_strips);
    surface.set("section", sectionJson(options.wing_airfoil, 0.7954));
    surface.set("aspect_ratio", 8.7);
    Json twist = Json::object();
    twist.set("joint", joint);
    twist.set("up_sign", up_sign);
    twist.set("incidence", options.wing_twist.incidence);
    twist.set("washout", options.wing_twist.washout);
    twist.set("rate_gain", options.wing_twist.rate_gain);
    twist.set("span_exponent", options.wing_twist.span_exponent);
    twist.set("max_dynamic_twist", options.wing_twist.max_dynamic_twist);
    surface.set("twist", twist);
    Json membrane = Json::object();
    membrane.set("enabled", false);
    membrane.set("twist_compliance", options.wing_membrane.twist_compliance);
    surface.set("membrane", membrane);
    Json unsteady = Json::object();
    unsteady.set("enabled", false);
    unsteady.set("amplitude_1", options.wing_unsteady.amplitude_1);
    unsteady.set("rate_1", options.wing_unsteady.rate_1);
    surface.set("unsteady", unsteady);
    surface.set("added_mass_factor", options.wing_added_mass_factor);
    surface.set("legacy_downwash", false);
    surfaces.push(surface);
  };
  wing("left_wing", "link_4", "left", "right_wing", bird2_data::kLeftWingLeadingEdge,
       Vec3{0.0, sin_dihedral, -cos_dihedral}, Vec3{0.0, cos_dihedral, sin_dihedral}, "joint_4", -1.0);
  wing("right_wing", "link_6", "right", "left_wing", bird2_data::kRightWingLeadingEdge,
       Vec3{0.0, sin_dihedral, cos_dihedral}, Vec3{0.0, cos_dihedral, -sin_dihedral}, "joint_6", 1.0);
  const auto tail = [&](const char* name, const char* link, const char* side, const char* partner, const Vec3& span_axis) {
    Json surface = Json::object();
    surface.set("name", name);
    surface.set("link", link);
    surface.set("role", "tail");
    surface.set("side", side);
    surface.set("partner", partner);
    Json planform = Json::object();
    planform.set("root", vec3Json(Vec3{}));
    planform.set("span_axis", vec3Json(span_axis));
    planform.set("span_length", bird2_data::kTailSpanLength);
    planform.set("chord_axis", vec3Json(Vec3{1.0, 0.0, 0.0}));
    planform.set("normal_axis", vec3Json(Vec3{0.0, 1.0, 0.0}));
    planform.set("stations", stationsJson(tailStations()));
    surface.set("planform", planform);
    surface.set("strips", options.tail_strips);
    surface.set("section", sectionJson(options.tail_airfoil, 0.7958));
    surface.set("aspect_ratio", 2.0);
    surface.set("added_mass_factor", options.tail_added_mass_factor);
    surface.set("legacy_downwash", true);
    surfaces.push(surface);
  };
  tail("left_tail", "link_8", "left", "right_tail", Vec3{0.0, 0.0, -1.0});
  tail("right_tail", "link_10", "right", "left_tail", Vec3{0.0, 0.0, 1.0});
  root.set("surfaces", surfaces);

  // ---- fuselage ----------------------------------------------------------------------------------------------
  Json body_aero = Json::object();
  body_aero.set("drag_area", vec3Json(options.body_drag.drag_area));
  body_aero.set("drag_point", vec3Json(options.body_drag.reference_point));
  Json keel = Json::object();
  keel.set("slice_length", model.keel.slice_length);
  keel.set("plane_y", model.keel.plane_y);
  keel.set("potential_factor", model.keel.potential_factor);
  keel.set("vortex_factor", model.keel.vortex_factor);
  keel.set("head_hinge_x", model.keel.head_hinge_x);
  keel.set("head_max_deflection", model.keel.head_max_deflection);
  keel.set("head_time_constant", model.keel.head_time_constant);
  Json keel_rows = Json::array();
  for (const KeelStation& station : model.keel.stations) {
    keel_rows.push(Json::array({station.x, station.height, station.z}));
  }
  keel.set("stations", keel_rows);
  body_aero.set("keel", keel);
  Json fin = Json::object();
  fin.set("area", options.fin.area);
  fin.set("height", options.fin.height);
  fin.set("position", vec3Json(options.fin.position));
  fin.set("cross_flow_drag", options.fin.cross_flow_drag);
  body_aero.set("fin", fin);
  body_aero.set("head_roll_mix", 1.0);
  root.set("body", body_aero);

  // ---- drive: v2's crank-rocker, both wings following the same crank angle -------------------------------
  Json drive = Json::object();
  drive.set("type", "motor");
  drive.set("layout", "dual_crank");
  Json four_bar = Json::object();
  four_bar.set("design", "symmetric");
  four_bar.set("amplitude", kBird2FlapAmplitude);
  four_bar.set("rocker_length", 0.016);
  four_bar.set("hinge_distance", 0.03365);
  drive.set("four_bar", four_bar);
  Json joints = Json::array();
  Json left_joint = Json::object();
  left_joint.set("joint", "joint_4");
  left_joint.set("side", "left");
  left_joint.set("up_sign", -1.0);
  joints.push(left_joint);
  Json right_joint = Json::object();
  right_joint.set("joint", "joint_6");
  right_joint.set("side", "right");
  right_joint.set("up_sign", 1.0);
  joints.push(right_joint);
  drive.set("joints", joints);
  Json motor = Json::object();
  motor.set("supply_voltage", 11.1);
  motor.set("torque_constant", 0.0055);
  motor.set("winding_resistance", 0.30);
  motor.set("no_load_current", 0.4);
  motor.set("rotor_inertia", 2.5e-6);
  motor.set("gear_ratio", 20.0);
  motor.set("gear_efficiency", 0.85);
  motor.set("current_limit", 12.0);
  drive.set("motor", motor);
  Json linkage = Json::object();
  linkage.set("coupling_stiffness", 150.0);
  linkage.set("coupling_damping", 0.6);
  linkage.set("differential_stiffness", 20.0);
  linkage.set("differential_damping", 0.02);
  linkage.set("coupling_torque_limit", 6.0);
  linkage.set("crank_inertia", 2.0e-5);
  linkage.set("crank_viscous_friction", 2.0e-4);
  drive.set("linkage", linkage);
  Json speed = Json::object();
  speed.set("kp", 0.30);
  speed.set("ki", 3.0);
  speed.set("frequency_slew", 6.0);
  speed.set("max_frequency", 10.0);
  speed.set("min_frequency", 0.2);
  drive.set("speed_control", speed);
  root.set("drive", drive);

  // ---- tail halves: elevator together, roll in opposite directions -------------------------------------
  Json controls = Json::array();
  const auto control = [&](const char* name, const char* joint, double roll_gain) {
    Json entry = Json::object();
    entry.set("name", name);
    entry.set("joint", joint);
    entry.set("up_sign", -1.0);
    Json mix = Json::object();
    mix.set("pitch", 1.0);
    mix.set("roll", roll_gain);
    mix.set("yaw", 0.0);
    entry.set("mix", mix);
    entry.set("limit", 0.52);
    Json servo = Json::object();
    servo.set("stiffness", 4.0);
    servo.set("damping", 0.03);
    servo.set("slew_rate", 6.0);
    servo.set("torque_limit", 0.8);
    entry.set("servo", servo);
    controls.push(entry);
  };
  control("left_tail", "joint_8", -1.0);
  control("right_tail", "joint_10", 1.0);
  root.set("controls", controls);

  Json controller = Json::object();
  Json height = Json::object();
  height.set("kp", 1.5);
  height.set("ki", 0.15);
  height.set("kd", 2.0);
  height.set("correction_min", -5.0);
  height.set("correction_max", 3.0);
  height.set("integral_limit", 3.0);
  height.set("trim_frequency", 7.8);
  height.set("filter_time", 0.15);
  height.set("climb_rate_up", 0.8);
  height.set("climb_rate_down", 0.8);
  height.set("climb_feedforward", 2.5);
  height.set("climb_slew", 1.5);
  height.set("capture_lead", 0.5);
  height.set("descent_floor", 1.0);
  controller.set("height", height);
  Json pitch = Json::object();
  pitch.set("kp", 0.8);
  pitch.set("ki", 0.8);
  pitch.set("kd", 0.06);
  pitch.set("max_deflection", 0.35);
  pitch.set("integral_limit", 0.3);
  pitch.set("trim_setpoint", 0.098);
  pitch.set("trim_deflection", 0.080);
  pitch.set("speed_reference", 10.5);
  pitch.set("speed_gain", 0.05);
  pitch.set("speed_range", 0.25);
  pitch.set("speed_filter_time", 0.4);
  pitch.set("stick_range", 0.04);
  pitch.set("filter_time", 0.08);
  controller.set("pitch", pitch);
  Json roll = Json::object();
  roll.set("kp", 0.5);
  roll.set("ki", 0.1);
  roll.set("kd", 0.1);
  roll.set("max_deflection", 0.17);
  roll.set("integral_limit", 0.1);
  roll.set("stick_range", 0.35);
  roll.set("filter_time", 0.08);
  controller.set("roll", roll);
  controller.set("hold_height_after_start", true);
  controller.set("ground_cutoff", true);
  controller.set("ground_cutoff_height", 0.1);
  root.set("controller", controller);

  Json launch = Json::object();
  launch.set("start_position", Json::array({0.0, 0.0, 2.0}));
  launch.set("start_pitch_up", 0.098);
  launch.set("start_heading", 0.0);
  launch.set("launch_speed", 10.5);
  launch.set("launch_duration", 1.0);
  launch.set("launch_gain", 15.0);
  launch.set("launch_max_acceleration", 40.0);
  root.set("launch", launch);

  Json aero = Json::object();
  aero.set("air_density", 1.23);
  aero.set("wind", Json::array({0.0, 0.0, 0.0}));
  aero.set("acceleration_filter_time", 0.004);
  Json downwash = Json::object();
  downwash.set("factor", options.downwash.factor);
  downwash.set("time_constant", options.downwash.time_constant);
  aero.set("downwash", downwash);
  Json wake = Json::object();
  wake.set("enabled", false);
  aero.set("wake", wake);
  aero.set("dynamic_stall", false);
  aero.set("pitch_rate_effects", false);
  root.set("aero", aero);
  return root;
}

}  // namespace ornithopter
