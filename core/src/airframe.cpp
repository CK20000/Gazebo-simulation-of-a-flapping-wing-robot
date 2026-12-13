#include "ornithopter/airframe.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>

namespace ornithopter {

SurfaceRole parseSurfaceRole(const std::string& text) {
  if (text == "wing") {
    return SurfaceRole::kWing;
  }
  if (text == "tail" || text == "elevator" || text == "stabilizer" || text == "stabiliser") {
    return SurfaceRole::kTail;
  }
  if (text == "fin" || text == "rudder") {
    return SurfaceRole::kFin;
  }
  if (text == "canard") {
    return SurfaceRole::kCanard;
  }
  if (text == "other") {
    return SurfaceRole::kOther;
  }
  throw std::invalid_argument("unknown surface role \"" + text + "\" (wing, tail, fin, canard, other)");
}

std::string surfaceRoleName(SurfaceRole role) {
  switch (role) {
    case SurfaceRole::kWing:
      return "wing";
    case SurfaceRole::kTail:
      return "tail";
    case SurfaceRole::kFin:
      return "fin";
    case SurfaceRole::kCanard:
      return "canard";
    case SurfaceRole::kOther:
      return "other";
  }
  return "other";
}

AirfoilParams sectionPolar(const SectionSpec& section, double aspect_ratio, bool wake_model) {
  AirfoilParams polar;
  polar.alpha_zero_lift = section.alpha_zero_lift;
  polar.alpha_stall = section.alpha_stall;
  polar.stall_blend = section.stall_blend;
  polar.cd0 = section.cd0;
  polar.cn_separated = section.cn_separated;
  polar.suction_efficiency = section.suction_efficiency;
  polar.cp_attached = section.cp_attached;
  polar.cp_separated = section.cp_separated;
  if (wake_model || !(aspect_ratio > 0.0)) {
    // The wake supplies the 3-D downwash and the induced drag.
    polar.lift_slope = section.lift_slope_2d;
    polar.induced_drag_factor = section.profile_drag_factor;
    return polar;
  }
  polar.lift_slope = section.lift_slope_3d > 0.0 ? section.lift_slope_3d
                                                 : finiteWingLiftSlope(aspect_ratio, section.lift_slope_2d);
  const double oswald = std::max(section.oswald_efficiency, 0.05);
  polar.induced_drag_factor = section.induced_drag_factor_3d >= 0.0
                                  ? section.induced_drag_factor_3d
                                  : section.profile_drag_factor + 1.0 / (kPi * oswald * aspect_ratio);
  return polar;
}

namespace {

// ------------------------------------------------------------------------------------------ JSON reader

/// Reads one JSON object, remembers which keys were used and complains about the rest (typos).
/// Keys starting with "_" or named "comment" are notes and ignored.  Every angle may also be given in
/// degrees with the suffix "_deg" ("alpha_stall_deg": 14).
class Reader {
 public:
  Reader(const Json& json, std::string path) : json_(json), path_(std::move(path)) {
    if (!json.isObject()) {
      throw std::invalid_argument(path_ + ": expected an object { ... }, found " + jsonTypeName(json.type()));
    }
  }

  ~Reader() = default;

  const std::string& path() const { return path_; }
  bool has(const std::string& key) const {
    return json_.has(key) || json_.has(key + "_deg");
  }

  const Json* raw(const std::string& key) {
    used_.insert(key);
    return json_.find(key);
  }

  double number(const std::string& key, double fallback) {
    used_.insert(key);
    used_.insert(key + "_deg");
    const Json* value = json_.find(key);
    const Json* degrees = json_.find(key + "_deg");
    if (value != nullptr && degrees != nullptr) {
      fail(key, "given twice (radians and degrees)");
    }
    try {
      if (degrees != nullptr && !degrees->isNull()) {
        return degToRad(degrees->asNumber());
      }
      if (value != nullptr && !value->isNull()) {
        return value->asNumber();
      }
    } catch (const JsonError& error) {
      fail(key, error.what());
    }
    return fallback;
  }

  int integer(const std::string& key, int fallback) {
    used_.insert(key);
    try {
      return json_.integer(key, fallback);
    } catch (const JsonError& error) {
      fail(key, error.what());
    }
  }

  bool boolean(const std::string& key, bool fallback) {
    used_.insert(key);
    try {
      return json_.boolean(key, fallback);
    } catch (const JsonError& error) {
      fail(key, error.what());
    }
  }

  std::string text(const std::string& key, const std::string& fallback) {
    used_.insert(key);
    try {
      return json_.text(key, fallback);
    } catch (const JsonError& error) {
      fail(key, error.what());
    }
  }

  Vec3 vector(const std::string& key, const Vec3& fallback) {
    used_.insert(key);
    used_.insert(key + "_deg");
    const Json* value = json_.find(key);
    const Json* degrees = json_.find(key + "_deg");
    const Json* chosen = degrees != nullptr ? degrees : value;
    if (chosen == nullptr || chosen->isNull()) {
      return fallback;
    }
    if (!chosen->isArray() || chosen->size() != 3) {
      fail(key, "expected [x, y, z]");
    }
    try {
      Vec3 result{(*chosen)[0].asNumber(), (*chosen)[1].asNumber(), (*chosen)[2].asNumber()};
      if (chosen == degrees) {
        result = Vec3{degToRad(result.x), degToRad(result.y), degToRad(result.z)};
      }
      return result;
    } catch (const JsonError& error) {
      fail(key, error.what());
    }
  }

  /// A child object (empty object when missing).
  Reader child(const std::string& key) {
    used_.insert(key);
    const Json* value = json_.find(key);
    if (value == nullptr || value->isNull()) {
      return Reader(emptyObject(), path_ + "." + key);
    }
    return Reader(*value, path_ + "." + key);
  }

  bool hasObject(const std::string& key) const {
    const Json* value = json_.find(key);
    return value != nullptr && value->isObject();
  }

  /// Throws for every key that was not read.
  void finish() const {
    for (const Json::Member& member : json_.members()) {
      const std::string& key = member.first;
      if (key.empty() || key[0] == '_' || key == "comment" || used_.count(key) > 0) {
        continue;
      }
      std::string known;
      for (const std::string& name : used_) {
        if (name.size() > 4 && name.compare(name.size() - 4, 4, "_deg") == 0) {
          continue;
        }
        known += known.empty() ? name : ", " + name;
      }
      throw std::invalid_argument(path_ + ": unknown key \"" + key + "\" (known here: " + known + ")");
    }
  }

  [[noreturn]] void fail(const std::string& key, const std::string& message) const {
    throw std::invalid_argument(path_ + "." + key + ": " + message);
  }

 private:
  static const Json& emptyObject() {
    static const Json empty = Json::object();
    return empty;
  }

  const Json& json_;
  std::string path_;
  std::set<std::string> used_;
};

Mat3 readInertia(Reader& reader) {
  const Json* value = reader.raw("inertia");
  if (value == nullptr || value->isNull()) {
    return Mat3{};
  }
  if (value->isArray()) {
    if (value->size() != 6) {
      reader.fail("inertia", "expected [ixx, iyy, izz, ixy, ixz, iyz] or an object");
    }
    return Mat3::inertia((*value)[0].asNumber(), (*value)[1].asNumber(), (*value)[2].asNumber(), (*value)[3].asNumber(),
                         (*value)[4].asNumber(), (*value)[5].asNumber());
  }
  Reader inertia(*value, reader.path() + ".inertia");
  const Mat3 result = Mat3::inertia(inertia.number("ixx", 0.0), inertia.number("iyy", 0.0), inertia.number("izz", 0.0),
                                    inertia.number("ixy", 0.0), inertia.number("ixz", 0.0), inertia.number("iyz", 0.0));
  inertia.finish();
  return result;
}

Pose readPose(Reader& reader) {
  const Vec3 xyz = reader.vector("xyz", Vec3{});
  const Vec3 rpy = reader.vector("rpy", Vec3{});
  return Pose{xyz, Quat::fromRpy(rpy.x, rpy.y, rpy.z)};
}

int parseSide(const std::string& text, const std::string& where) {
  if (text == "left") {
    return 1;
  }
  if (text == "right") {
    return -1;
  }
  if (text == "center" || text == "centre" || text.empty()) {
    return 0;
  }
  throw std::invalid_argument(where + ": side must be left, right or center, not \"" + text + "\"");
}

void readLinks(const Json& array, Airframe& airframe) {
  if (!array.isArray() || array.size() == 0) {
    throw std::invalid_argument("links: expected a non-empty array");
  }
  struct Pending {
    AirframeLink link;
    std::string parent_name;
  };
  std::vector<Pending> pending;
  for (std::size_t k = 0; k < array.size(); ++k) {
    Reader reader(array[k], "links[" + std::to_string(k) + "]");
    Pending entry;
    entry.link.name = reader.text("name", "");
    if (entry.link.name.empty()) {
      throw std::invalid_argument(reader.path() + ": a link needs a name");
    }
    Reader named(array[k], "links." + entry.link.name);
    (void)named;
    entry.parent_name = reader.text("parent", "");
    entry.link.inertial.mass = reader.number("mass", 0.0);
    entry.link.inertial.com = reader.vector("com", Vec3{});
    entry.link.inertial.inertia = readInertia(reader);
    if (reader.hasObject("joint")) {
      Reader joint = reader.child("joint");
      entry.link.joint_name = joint.text("name", entry.link.name + "_joint");
      const std::string type = joint.text("type", "revolute");
      if (type == "revolute" || type == "continuous") {
        entry.link.joint_type = JointType::kRevolute;
      } else if (type == "fixed") {
        entry.link.joint_type = JointType::kFixed;
      } else {
        throw std::invalid_argument(joint.path() + ".type: \"" + type + "\" is not supported (revolute or fixed)");
      }
      entry.link.joint_pose = readPose(joint);
      entry.link.axis = normalized(joint.vector("axis", Vec3{1.0, 0.0, 0.0}), Vec3{1.0, 0.0, 0.0});
      entry.link.lower_limit = joint.number("lower", type == "continuous" ? -1e9 : -1e9);
      entry.link.upper_limit = joint.number("upper", 1e9);
      entry.link.effort_limit = joint.number("effort", 1e9);
      entry.link.velocity_limit = joint.number("velocity", 1e9);
      entry.link.damping = joint.number("damping", 0.0);
      entry.link.spring_stiffness = joint.number("spring_stiffness", 0.0);
      entry.link.spring_reference = joint.number("spring_reference", 0.0);
      joint.finish();
    } else {
      reader.raw("joint");
    }
    reader.finish();
    pending.push_back(entry);
  }
  // Order: every parent before its children (sorted here so a file may list them in any order).
  std::vector<bool> placed(pending.size(), false);
  std::map<std::string, int> index_of;
  int roots = 0;
  for (const Pending& entry : pending) {
    roots += entry.parent_name.empty() ? 1 : 0;
  }
  if (roots != 1) {
    throw std::invalid_argument("links: exactly one link (the body) must have no parent, found " +
                                std::to_string(roots));
  }
  for (std::size_t round = 0; round < pending.size(); ++round) {
    bool progress = false;
    for (std::size_t k = 0; k < pending.size(); ++k) {
      if (placed[k]) {
        continue;
      }
      const std::string& parent = pending[k].parent_name;
      if (!parent.empty() && index_of.count(parent) == 0) {
        continue;
      }
      AirframeLink link = pending[k].link;
      link.parent = parent.empty() ? -1 : index_of[parent];
      if (index_of.count(link.name) > 0) {
        throw std::invalid_argument("links: the name \"" + link.name + "\" is used twice");
      }
      if (link.parent < 0 && !airframe.links.empty()) {
        throw std::invalid_argument("links: internal ordering error");
      }
      index_of[link.name] = static_cast<int>(airframe.links.size());
      airframe.links.push_back(link);
      placed[k] = true;
      progress = true;
    }
    if (!progress) {
      break;
    }
  }
  for (std::size_t k = 0; k < pending.size(); ++k) {
    if (!placed[k]) {
      throw std::invalid_argument("links." + pending[k].link.name + ": parent \"" + pending[k].parent_name +
                                  "\" does not exist (or the links form a loop)");
    }
  }
  if (airframe.links[0].parent != -1) {
    throw std::invalid_argument("links: the body link must come first");
  }
  int dof = 0;
  for (AirframeLink& link : airframe.links) {
    if (link.parent >= 0 && link.joint_name.empty()) {
      link.joint_name = link.name + "_joint";
    }
    link.dof = (link.parent >= 0 && link.joint_type == JointType::kRevolute) ? dof++ : -1;
  }
}

SectionSpec readSection(Reader reader) {
  SectionSpec section;
  section.lift_slope_2d = reader.number("lift_slope_2d", section.lift_slope_2d);
  section.alpha_zero_lift = reader.number("alpha_zero_lift", section.alpha_zero_lift);
  section.alpha_stall = reader.number("alpha_stall", section.alpha_stall);
  section.stall_blend = reader.number("stall_blend", section.stall_blend);
  section.cd0 = reader.number("cd0", section.cd0);
  section.profile_drag_factor = reader.number("profile_drag_factor", section.profile_drag_factor);
  section.cn_separated = reader.number("cn_separated", section.cn_separated);
  section.suction_efficiency = reader.number("suction_efficiency", section.suction_efficiency);
  section.oswald_efficiency = reader.number("oswald_efficiency", section.oswald_efficiency);
  section.lift_slope_3d = reader.number("lift_slope_3d", section.lift_slope_3d);
  section.induced_drag_factor_3d = reader.number("induced_drag_factor_3d", section.induced_drag_factor_3d);
  section.cp_attached = reader.number("cp_attached", section.cp_attached);
  section.cp_separated = reader.number("cp_separated", section.cp_separated);
  reader.finish();
  return section;
}

void readSurfaces(const Json* array, Airframe& airframe) {
  if (array == nullptr || array->isNull()) {
    return;
  }
  if (!array->isArray()) {
    throw std::invalid_argument("surfaces: expected an array");
  }
  const bool wake = airframe.aero.wake.enabled;
  for (std::size_t k = 0; k < array->size(); ++k) {
    Reader probe((*array)[k], "surfaces[" + std::to_string(k) + "]");
    const std::string name = probe.text("name", "surface_" + std::to_string(k));
    Reader reader((*array)[k], "surfaces." + name);
    AirframeSurface surface;
    surface.name = reader.text("name", name);
    surface.link_name = reader.text("link", "");
    surface.link = airframe.linkIndex(surface.link_name);
    if (surface.link < 0) {
      reader.fail("link", "no link named \"" + surface.link_name + "\"");
    }
    surface.role = parseSurfaceRole(reader.text("role", "wing"));
    surface.side = parseSide(reader.text("side", "center"), reader.path());
    surface.partner_name = reader.text("partner", "");
    surface.strip_count = reader.integer("strips", surface.role == SurfaceRole::kWing ? 12 : 8);
    if (surface.strip_count < 1 || surface.strip_count > 200) {
      reader.fail("strips", "must be 1 .. 200");
    }

    Reader planform = reader.child("planform");
    surface.layout.root = planform.vector("root", Vec3{});
    surface.layout.span_axis = normalized(planform.vector("span_axis", Vec3{0.0, 0.0, 1.0}), Vec3{0.0, 0.0, 1.0});
    surface.layout.span_length = planform.number("span_length", 0.0);
    surface.chord_axis = normalized(planform.vector("chord_axis", Vec3{1.0, 0.0, 0.0}), Vec3{1.0, 0.0, 0.0});
    surface.normal_axis = normalized(planform.vector("normal_axis", Vec3{0.0, 1.0, 0.0}), Vec3{0.0, 1.0, 0.0});
    const Json* stations = planform.raw("stations");
    if (stations == nullptr || !stations->isArray() || stations->size() < 2) {
      planform.fail("stations", "expected at least two [span_fraction, chord, leading_edge] rows");
    }
    for (const Json& row : stations->items()) {
      if (!row.isArray() || row.size() < 2) {
        planform.fail("stations", "every row is [span_fraction, chord] or [span_fraction, chord, leading_edge]");
      }
      PlanformStation station;
      station.span_fraction = row[0].asNumber();
      station.chord = row[1].asNumber();
      station.leading_edge_chordwise = row.size() > 2 ? row[2].asNumber() : 0.0;
      surface.stations.push_back(station);
    }
    planform.finish();
    if (!(surface.layout.span_length > 0.0)) {
      reader.fail("planform", "span_length must be positive");
    }
    if (std::fabs(dot(surface.chord_axis, surface.normal_axis)) > 0.05) {
      reader.fail("planform", "chord_axis and normal_axis must be perpendicular");
    }

    surface.section = readSection(reader.child("section"));
    surface.aspect_ratio = reader.number("aspect_ratio", 0.0);

    SurfaceModel& model = surface.model;
    Reader twist = reader.child("twist");
    surface.twist_joint = twist.text("joint", "");
    surface.twist_up_sign = twist.number("up_sign", 1.0) >= 0.0 ? 1.0 : -1.0;
    model.twist.incidence = twist.number("incidence", 0.0);
    model.twist.washout = twist.number("washout", 0.0);
    model.twist.rate_gain = twist.number("rate_gain", 0.0);
    model.twist.span_exponent = twist.number("span_exponent", 1.0);
    model.twist.max_dynamic_twist = twist.number("max_dynamic_twist", 0.6);
    twist.finish();
    if (!surface.twist_joint.empty()) {
      surface.twist_joint_link = airframe.jointLink(surface.twist_joint);
      if (surface.twist_joint_link < 0) {
        throw std::invalid_argument(reader.path() + ".twist.joint: no joint named \"" + surface.twist_joint + "\"");
      }
    }

    Reader membrane = reader.child("membrane");
    MembraneParams& skin = model.membrane;
    skin.enabled = membrane.boolean("enabled", false);
    skin.stiffness = membrane.number("stiffness", skin.stiffness);
    skin.pretension = membrane.number("pretension", skin.pretension);
    skin.slack = membrane.number("slack", skin.slack);
    skin.free_chord_fraction = membrane.number("free_chord_fraction", skin.free_chord_fraction);
    skin.camber_time_constant = membrane.number("camber_time_constant", skin.camber_time_constant);
    skin.max_camber = membrane.number("max_camber", skin.max_camber);
    skin.stall_gain = membrane.number("stall_gain", skin.stall_gain);
    skin.twist_compliance = membrane.number("twist_compliance", skin.twist_compliance);
    skin.twist_time_constant = membrane.number("twist_time_constant", skin.twist_time_constant);
    skin.areal_mass = membrane.number("areal_mass", skin.areal_mass);
    membrane.finish();

    Reader unsteady = reader.child("unsteady");
    model.unsteady.enabled = unsteady.boolean("enabled", false);
    model.unsteady.amplitude_1 = unsteady.number("amplitude_1", model.unsteady.amplitude_1);
    model.unsteady.rate_1 = unsteady.number("rate_1", model.unsteady.rate_1);
    model.unsteady.amplitude_2 = unsteady.number("amplitude_2", model.unsteady.amplitude_2);
    model.unsteady.rate_2 = unsteady.number("rate_2", model.unsteady.rate_2);
    unsteady.finish();

    const bool stall_default = airframe.aero.dynamic_stall;
    if (reader.hasObject("dynamic_stall")) {
      Reader stall = reader.child("dynamic_stall");
      model.dynamic_stall.enabled = stall.boolean("enabled", stall_default);
      model.dynamic_stall.separation_delay = stall.number("separation_delay", model.dynamic_stall.separation_delay);
      model.dynamic_stall.rate_delay = stall.number("rate_delay", model.dynamic_stall.rate_delay);
      model.dynamic_stall.rate_filter_time = stall.number("rate_filter_time", model.dynamic_stall.rate_filter_time);
      stall.finish();
    } else {
      reader.raw("dynamic_stall");
      model.dynamic_stall.enabled = stall_default;
    }
    model.pitch_rate_effects = reader.boolean("pitch_rate_effects", airframe.aero.pitch_rate_effects);
    model.added_mass_factor = reader.number("added_mass_factor", 1.0);
    surface.legacy_downwash = reader.boolean("legacy_downwash", surface.role == SurfaceRole::kTail);
    surface.sheds_wake_given = reader.has("sheds_wake");
    surface.sheds_wake = reader.boolean("sheds_wake", true);
    reader.finish();

    model.geometry = buildSurfaceGeometry(surface.name, surface.stations, surface.layout, surface.chord_axis,
                                          surface.normal_axis, surface.strip_count);
    airframe.surfaces.push_back(surface);
  }

  // Partners and the aspect ratio of each lifting system.
  for (AirframeSurface& surface : airframe.surfaces) {
    if (!surface.partner_name.empty()) {
      for (std::size_t k = 0; k < airframe.surfaces.size(); ++k) {
        if (airframe.surfaces[k].name == surface.partner_name) {
          surface.partner = static_cast<int>(k);
        }
      }
      if (surface.partner < 0) {
        throw std::invalid_argument("surfaces." + surface.name + ".partner: no surface named \"" +
                                    surface.partner_name + "\"");
      }
    }
  }
  for (AirframeSurface& surface : airframe.surfaces) {
    double aspect_ratio = surface.aspect_ratio;
    if (!(aspect_ratio > 0.0)) {
      const double area = surface.model.geometry.area();
      const double span = surface.model.geometry.span();
      if (area > 0.0) {
        // A half (left or right) belongs to a pair: twice the span over twice the area.
        aspect_ratio = surface.side != 0 || surface.partner >= 0 ? (2.0 * span) * (2.0 * span) / (2.0 * area)
                                                                 : span * span / area;
      }
      surface.aspect_ratio = aspect_ratio;
    }
    // Lifting-line theory (one bound vortex per strip) holds for slender surfaces only.  A surface of low
    // aspect ratio (a tail, a fin) keeps its finite-wing polar and does not shed a wake of its own; it
    // still feels the wakes of the others (wing-tail interaction).  "sheds_wake" in the file decides.
    if (!surface.sheds_wake_given) {
      surface.sheds_wake = !(aspect_ratio > 0.0) || aspect_ratio >= airframe.aero.wake.min_aspect_ratio;
    }
    const bool resolved = wake && surface.sheds_wake;
    surface.model.airfoil = sectionPolar(surface.section, aspect_ratio, resolved);
    if (resolved) {
      surface.model.unsteady.enabled = false;  // the shed wake already makes the lift lag (no double counting)
    }
  }
}

void readBody(Reader reader, Airframe& airframe) {
  BodyAeroSpec& body = airframe.body;
  body.drag.drag_area = reader.vector("drag_area", Vec3{0.0, 0.0, 0.0});
  body.drag.reference_point = reader.vector("drag_point", Vec3{});
  body.head_roll_mix = reader.number("head_roll_mix", 1.0);
  Reader keel = reader.child("keel");
  body.keel.slice_length = keel.number("slice_length", 0.0);
  body.keel.plane_y = keel.number("plane_y", 0.0);
  body.keel.potential_factor = keel.number("potential_factor", body.keel.potential_factor);
  body.keel.vortex_factor = keel.number("vortex_factor", body.keel.vortex_factor);
  body.keel.head_hinge_x = keel.number("head_hinge_x", 1e9);
  body.keel.head_max_deflection = keel.number("head_max_deflection", 0.0);
  body.keel.head_time_constant = keel.number("head_time_constant", body.keel.head_time_constant);
  const Json* stations = keel.raw("stations");
  if (stations != nullptr && stations->isArray()) {
    for (const Json& row : stations->items()) {
      if (!row.isArray() || row.size() != 3) {
        keel.fail("stations", "every row is [x, height, z]");
      }
      body.keel.stations.push_back(KeelStation{row[0].asNumber(), row[1].asNumber(), row[2].asNumber()});
    }
  }
  keel.finish();
  Reader fin = reader.child("fin");
  body.fin.area = fin.number("area", 0.0);
  body.fin.height = fin.number("height", body.fin.height);
  body.fin.position = fin.vector("position", body.fin.position);
  body.fin.cross_flow_drag = fin.number("cross_flow_drag", body.fin.cross_flow_drag);
  fin.finish();
  reader.finish();
}

FourBarGeometry readFourBar(Reader reader, std::string& source) {
  const std::string design = reader.text("design", "");
  FourBarGeometry geometry;
  if (design == "symmetric") {
    source = "symmetric_design";
    geometry = designSymmetricFourBar(reader.number("amplitude", 0.35), reader.number("rocker_length", 0.016),
                                      reader.number("hinge_distance", 0.03365));
    const double mid_stroke = reader.number("mid_stroke", 0.0);
    geometry.lever_angle -= mid_stroke;
  } else if (design == "target") {
    source = "target_design";
    FourBarTarget target;
    target.amplitude = reader.number("amplitude", target.amplitude);
    target.mid_stroke = reader.number("mid_stroke", target.mid_stroke);
    target.downstroke_ratio = reader.number("downstroke_ratio", target.downstroke_ratio);
    target.rocker_length = reader.number("rocker_length", target.rocker_length);
    target.hinge_u = reader.number("hinge_u", target.hinge_u);
    target.hinge_v = reader.number("hinge_v", target.hinge_v);
    geometry = designFourBar(target);
  } else if (design.empty() || design == "explicit") {
    source = "explicit";
    geometry.crank_radius = reader.number("crank_radius", geometry.crank_radius);
    geometry.coupler_length = reader.number("coupler_length", geometry.coupler_length);
    geometry.rocker_length = reader.number("rocker_length", geometry.rocker_length);
    geometry.hinge_u = reader.number("hinge_u", geometry.hinge_u);
    geometry.hinge_v = reader.number("hinge_v", geometry.hinge_v);
    geometry.branch = reader.integer("branch", geometry.branch);
    geometry.lever_angle = reader.number("lever_angle", geometry.lever_angle);
  } else {
    reader.fail("design", "\"" + design + "\" is not known (symmetric, target or explicit)");
  }
  reader.finish();
  FourBar check(geometry);  // throws with a clear message when it is not a crank-rocker
  (void)check;
  return geometry;
}

PlaneCrankGeometry readPlaneCrank(Reader reader, std::string& source) {
  const std::string design = reader.text("design", "");
  PlaneCrankGeometry geometry;
  if (design == "target") {
    source = "target_design";
    PlaneCrankTarget target;
    target.amplitude = reader.number("amplitude", target.amplitude);
    target.mid_stroke = reader.number("mid_stroke", target.mid_stroke);
    target.rocker_length = reader.number("rocker_length", target.rocker_length);
    target.pin_offset = reader.number("pin_offset", target.pin_offset);
    target.lever_x = reader.number("lever_x", target.lever_x);
    target.hinge_y = reader.number("hinge_y", target.hinge_y);
    target.hinge_z = reader.number("hinge_z", target.hinge_z);
    geometry = designPlaneCrank(target);
  } else if (design.empty() || design == "explicit") {
    source = "explicit";
    geometry.crank_radius = reader.number("crank_radius", geometry.crank_radius);
    geometry.pin_offset = reader.number("pin_offset", geometry.pin_offset);
    geometry.coupler_length = reader.number("coupler_length", geometry.coupler_length);
    geometry.rocker_length = reader.number("rocker_length", geometry.rocker_length);
    geometry.lever_x = reader.number("lever_x", geometry.lever_x);
    geometry.hinge_y = reader.number("hinge_y", geometry.hinge_y);
    geometry.hinge_z = reader.number("hinge_z", geometry.hinge_z);
    geometry.branch = reader.integer("branch", geometry.branch);
    geometry.lever_angle = reader.number("lever_angle", geometry.lever_angle);
  } else {
    reader.fail("design", "\"" + design + "\" is not known (target or explicit)");
  }
  reader.finish();
  PlaneCrank check(geometry);  // throws with a clear message when it cannot be assembled
  (void)check;
  return geometry;
}

void readDrive(const Json* json, Airframe& airframe) {
  if (json == nullptr || json->isNull()) {
    return;
  }
  Reader reader(*json, "drive");
  DriveSpec& drive = airframe.drive;
  drive.present = true;
  FlapDriveParams& params = drive.params;
  const std::string type = reader.text("type", "motor");
  if (type != "motor" && type != "prescribed") {
    reader.fail("type", "motor or prescribed");
  }
  params.prescribed = type == "prescribed";
  params.layout = parseMechanismLayout(reader.text("layout", "dual_crank"));
  if (params.layout == MechanismLayout::kPlaneCrank) {
    params.plane_crank = readPlaneCrank(reader.child("plane_crank"), drive.geometry_source);
  } else {
    params.four_bar = readFourBar(reader.child("four_bar"), drive.geometry_source);
  }

  const Json* joints = reader.raw("joints");
  if (joints == nullptr || !joints->isArray() || joints->size() == 0) {
    reader.fail("joints", "list the wing joints the mechanism drives");
  }
  params.wings.clear();
  for (std::size_t k = 0; k < joints->size(); ++k) {
    Reader entry((*joints)[k], "drive.joints[" + std::to_string(k) + "]");
    DrivenJointSpec spec;
    spec.joint = entry.text("joint", "");
    spec.link = airframe.jointLink(spec.joint);
    if (spec.link < 0) {
      entry.fail("joint", "no joint named \"" + spec.joint + "\"");
    }
    if (airframe.links[static_cast<std::size_t>(spec.link)].joint_type != JointType::kRevolute) {
      entry.fail("joint", "\"" + spec.joint + "\" is not a revolute joint");
    }
    const std::string side = entry.text("side", "left");
    spec.side = side == "right" ? 1 : 0;
    if (side != "left" && side != "right") {
      entry.fail("side", "left or right");
    }
    spec.gain = entry.number("gain", 1.0);
    spec.up_sign = entry.number("up_sign", 1.0) >= 0.0 ? 1.0 : -1.0;
    entry.finish();
    drive.joints.push_back(spec);
    params.wings.push_back(DrivenWing{spec.side, spec.gain});
  }

  Reader motor = reader.child("motor");
  MotorParams& m = params.motor;
  m.supply_voltage = motor.number("supply_voltage", m.supply_voltage);
  m.torque_constant = motor.number("torque_constant", m.torque_constant);
  if (motor.has("kv_rpm_per_volt")) {
    const double kv = motor.number("kv_rpm_per_volt", 0.0);
    if (kv > 0.0) {
      m.torque_constant = 60.0 / (kTwoPi * kv);
    }
  }
  m.winding_resistance = motor.number("winding_resistance", m.winding_resistance);
  m.no_load_current = motor.number("no_load_current", m.no_load_current);
  m.rotor_inertia = motor.number("rotor_inertia", m.rotor_inertia);
  m.gear_ratio = motor.number("gear_ratio", m.gear_ratio);
  m.gear_efficiency = motor.number("gear_efficiency", m.gear_efficiency);
  m.current_limit = motor.number("current_limit", m.current_limit);
  m.allow_regeneration = motor.boolean("allow_regeneration", m.allow_regeneration);
  motor.finish();

  Reader battery = reader.child("battery");
  BatteryParams& b = params.battery;
  b.enabled = battery.boolean("enabled", false);
  b.cells = battery.integer("cells", b.cells);
  b.capacity_mah = battery.number("capacity_mah", b.capacity_mah);
  b.internal_resistance = battery.number("internal_resistance", b.internal_resistance);
  b.initial_charge = battery.number("initial_charge", b.initial_charge);
  b.cutoff_cell_voltage = battery.number("cutoff_cell_voltage", b.cutoff_cell_voltage);
  battery.finish();

  Reader linkage = reader.child("linkage");
  LinkageParams& l = params.linkage;
  l.coupling_stiffness = linkage.number("coupling_stiffness", l.coupling_stiffness);
  l.coupling_damping = linkage.number("coupling_damping", l.coupling_damping);
  l.differential_stiffness = linkage.number("differential_stiffness", l.differential_stiffness);
  l.differential_damping = linkage.number("differential_damping", l.differential_damping);
  l.coupling_torque_limit = linkage.number("coupling_torque_limit", l.coupling_torque_limit);
  l.crank_inertia = linkage.number("crank_inertia", l.crank_inertia);
  l.crank_viscous_friction = linkage.number("crank_viscous_friction", l.crank_viscous_friction);
  l.spring_stiffness = linkage.number("spring_stiffness", l.spring_stiffness);
  l.spring_rest_angle = linkage.number("spring_rest_angle", l.spring_rest_angle);
  linkage.finish();

  Reader speed = reader.child("speed_control");
  SpeedControlParams& s = params.speed;
  s.kp = speed.number("kp", s.kp);
  s.ki = speed.number("ki", s.ki);
  s.frequency_slew = speed.number("frequency_slew", s.frequency_slew);
  s.max_frequency = speed.number("max_frequency", s.max_frequency);
  s.min_frequency = speed.number("min_frequency", s.min_frequency);
  speed.finish();
  reader.finish();
}

void readControls(const Json* json, Airframe& airframe) {
  if (json == nullptr || json->isNull()) {
    return;
  }
  if (!json->isArray()) {
    throw std::invalid_argument("controls: expected an array");
  }
  for (std::size_t k = 0; k < json->size(); ++k) {
    Reader probe((*json)[k], "controls[" + std::to_string(k) + "]");
    const std::string name = probe.text("name", probe.text("joint", "control_" + std::to_string(k)));
    Reader reader((*json)[k], "controls." + name);
    ControlSurfaceSpec control;
    control.name = reader.text("name", name);
    control.joint = reader.text("joint", "");
    control.link = airframe.jointLink(control.joint);
    if (control.link < 0) {
      reader.fail("joint", "no joint named \"" + control.joint + "\"");
    }
    if (airframe.links[static_cast<std::size_t>(control.link)].joint_type != JointType::kRevolute) {
      reader.fail("joint", "\"" + control.joint + "\" is not a revolute joint");
    }
    control.up_sign = reader.number("up_sign", 1.0) >= 0.0 ? 1.0 : -1.0;
    Reader mix = reader.child("mix");
    control.pitch_gain = mix.number("pitch", 0.0);
    control.roll_gain = mix.number("roll", 0.0);
    control.yaw_gain = mix.number("yaw", 0.0);
    mix.finish();
    control.trim = reader.number("trim", 0.0);
    control.limit = reader.number("limit", 0.5);
    Reader servo = reader.child("servo");
    control.servo.stiffness = servo.number("stiffness", control.servo.stiffness);
    control.servo.damping = servo.number("damping", control.servo.damping);
    control.servo.slew_rate = servo.number("slew_rate", control.servo.slew_rate);
    control.servo.torque_limit = servo.number("torque_limit", control.servo.torque_limit);
    servo.finish();
    reader.finish();
    airframe.controls.push_back(control);
  }
}

AxisControlConfig readAxis(Reader reader, AxisControlConfig axis) {
  axis.kp = reader.number("kp", axis.kp);
  axis.ki = reader.number("ki", axis.ki);
  axis.kd = reader.number("kd", axis.kd);
  axis.max_deflection = reader.number("max_deflection", axis.max_deflection);
  axis.integral_limit = reader.number("integral_limit", axis.integral_limit);
  axis.trim_setpoint = reader.number("trim_setpoint", axis.trim_setpoint);
  axis.trim_deflection = reader.number("trim_deflection", axis.trim_deflection);
  axis.stick_range = reader.number("stick_range", axis.stick_range);
  axis.stick_sign = reader.number("stick_sign", axis.stick_sign);
  axis.filter_time = reader.number("filter_time", axis.filter_time);
  axis.speed_reference = reader.number("speed_reference", axis.speed_reference);
  axis.speed_gain = reader.number("speed_gain", axis.speed_gain);
  axis.speed_range = reader.number("speed_range", axis.speed_range);
  axis.speed_filter_time = reader.number("speed_filter_time", axis.speed_filter_time);
  reader.finish();
  return axis;
}

void readController(Reader reader, Airframe& airframe) {
  ControllerSpec& c = airframe.controller;
  Reader height = reader.child("height");
  HeightControlParams& h = c.height;
  h.kp = height.number("kp", h.kp);
  h.ki = height.number("ki", h.ki);
  h.kd = height.number("kd", h.kd);
  h.correction_min = height.number("correction_min", h.correction_min);
  h.correction_max = height.number("correction_max", h.correction_max);
  h.integral_limit = height.number("integral_limit", h.integral_limit);
  h.trim_frequency = height.number("trim_frequency", h.trim_frequency);
  h.rate_filter_time = height.number("filter_time", h.rate_filter_time);
  h.climb_rate_up = height.number("climb_rate_up", h.climb_rate_up);
  h.climb_rate_down = height.number("climb_rate_down", h.climb_rate_down);
  h.climb_feedforward = height.number("climb_feedforward", h.climb_feedforward);
  h.climb_slew = height.number("climb_slew", h.climb_slew);
  h.capture_lead_time = height.number("capture_lead", h.capture_lead_time);
  h.descent_floor = height.number("descent_floor", h.descent_floor);
  height.finish();
  // Defaults: v2's gains for bird2 (a starting point for other airframes of similar size).
  AxisControlConfig pitch_defaults;
  pitch_defaults.kp = 0.8;
  pitch_defaults.ki = 0.8;
  pitch_defaults.kd = 0.06;
  pitch_defaults.max_deflection = 0.35;
  pitch_defaults.integral_limit = 0.3;
  pitch_defaults.stick_range = 0.04;
  AxisControlConfig roll_defaults;
  roll_defaults.kp = 0.5;
  roll_defaults.ki = 0.1;
  roll_defaults.kd = 0.1;
  roll_defaults.max_deflection = 0.17;
  roll_defaults.integral_limit = 0.1;
  roll_defaults.stick_range = 0.35;
  c.pitch = readAxis(reader.child("pitch"), pitch_defaults);
  c.roll = readAxis(reader.child("roll"), roll_defaults);
  Reader yaw = reader.child("yaw");
  c.yaw.damper_gain = yaw.number("damper_gain", c.yaw.damper_gain);
  c.yaw.stick_range = yaw.number("stick_range", c.yaw.stick_range);
  c.yaw.roll_coordination = yaw.number("roll_coordination", c.yaw.roll_coordination);
  c.yaw.max_deflection = yaw.number("max_deflection", c.yaw.max_deflection);
  c.yaw.filter_time = yaw.number("filter_time", c.yaw.filter_time);
  yaw.finish();
  c.hold_height_after_start = reader.boolean("hold_height_after_start", c.hold_height_after_start);
  c.ground_cutoff = reader.boolean("ground_cutoff", c.ground_cutoff);
  c.ground_cutoff_height = reader.number("ground_cutoff_height", c.ground_cutoff_height);
  reader.finish();
}

void readAero(Reader reader, Airframe& airframe) {
  AeroSettings& aero = airframe.aero;
  aero.air_density = reader.number("air_density", aero.air_density);
  aero.wind = reader.vector("wind", aero.wind);
  aero.acceleration_filter_time = reader.number("acceleration_filter_time", aero.acceleration_filter_time);
  aero.dynamic_stall = reader.boolean("dynamic_stall", aero.dynamic_stall);
  aero.pitch_rate_effects = reader.boolean("pitch_rate_effects", aero.pitch_rate_effects);
  aero.flap_zero_hysteresis = reader.number("flap_zero_hysteresis", aero.flap_zero_hysteresis);
  aero.idle_cycle_time = reader.number("idle_cycle_time", aero.idle_cycle_time);
  Reader wake = reader.child("wake");
  WakeParams& w = aero.wake;
  w.enabled = wake.boolean("enabled", w.enabled);
  w.shed_interval = wake.number("shed_interval", w.shed_interval);
  w.length = wake.number("length", w.length);
  w.taper_fraction = wake.number("taper_fraction", w.taper_fraction);
  w.core_fraction = wake.number("core_fraction", w.core_fraction);
  w.wake_core_chord_fraction = wake.number("wake_core_chord_fraction", w.wake_core_chord_fraction);
  w.closure = wake.boolean("closure", w.closure);
  w.newton_iterations = wake.integer("newton_iterations", w.newton_iterations);
  w.min_aspect_ratio = wake.number("min_aspect_ratio", w.min_aspect_ratio);
  w.solve_interval = wake.number("solve_interval", w.solve_interval);
  if (w.solve_interval > 0.0025) {
    wake.fail("solve_interval", "must not exceed 0.0025 s: holding the induced velocities longer than that "
                                "destabilises the coupling with a flapping wing (it diverged at 0.004 s for bird2)");
  }
  w.far_update_sheddings = wake.integer("far_update_sheddings", w.far_update_sheddings);
  w.near_rows = wake.integer("near_rows", w.near_rows);
  w.ground_effect = wake.boolean("ground_effect", w.ground_effect);
  w.ground_height = wake.number("ground_height", w.ground_height);
  w.ground_effect_height = wake.number("ground_effect_height", w.ground_effect_height);
  w.merge_root_distance = wake.number("merge_root_distance", w.merge_root_distance);
  w.max_induced_speed = wake.number("max_induced_speed", w.max_induced_speed);
  wake.finish();
  Reader downwash = reader.child("downwash");
  aero.downwash.factor = downwash.number("factor", aero.downwash.factor);
  aero.downwash.time_constant = downwash.number("time_constant", aero.downwash.time_constant);
  downwash.finish();
  Reader turbulence = reader.child("turbulence");
  TurbulenceParams& t = aero.turbulence;
  t.enabled = turbulence.boolean("enabled", t.enabled);
  t.wind_speed_6m = turbulence.number("wind_speed_6m", t.wind_speed_6m);
  t.intensity_scale = turbulence.number("intensity_scale", t.intensity_scale);
  t.min_height = turbulence.number("min_height", t.min_height);
  t.seed = static_cast<std::uint32_t>(turbulence.integer("seed", static_cast<int>(t.seed)));
  turbulence.finish();
  Reader gust = reader.child("gust");
  GustParams& g = aero.gust;
  g.enabled = gust.boolean("enabled", g.enabled);
  g.start_time = gust.number("start_time", g.start_time);
  g.duration = gust.number("duration", g.duration);
  g.amplitude = gust.vector("amplitude", g.amplitude);
  gust.finish();
  reader.finish();
}

}  // namespace

std::size_t Airframe::dofCount() const {
  std::size_t count = 0;
  for (const AirframeLink& link : links) {
    count += link.dof >= 0 ? 1 : 0;
  }
  return count;
}

int Airframe::linkIndex(const std::string& name) const {
  for (std::size_t k = 0; k < links.size(); ++k) {
    if (links[k].name == name) {
      return static_cast<int>(k);
    }
  }
  return -1;
}

int Airframe::jointLink(const std::string& joint_name) const {
  for (std::size_t k = 1; k < links.size(); ++k) {
    if (links[k].joint_name == joint_name) {
      return static_cast<int>(k);
    }
  }
  return -1;
}

Pose Airframe::restPose(int link) const {
  if (link <= 0 || static_cast<std::size_t>(link) >= links.size()) {
    return Pose{};
  }
  const AirframeLink& entry = links[static_cast<std::size_t>(link)];
  return restPose(entry.parent) * entry.joint_pose;
}

double Airframe::totalMass() const {
  double total = 0.0;
  for (const AirframeLink& link : links) {
    total += link.inertial.mass;
  }
  return total;
}

Vec3 Airframe::centreOfMass() const {
  Vec3 weighted{};
  for (std::size_t k = 0; k < links.size(); ++k) {
    weighted += restPose(static_cast<int>(k)).transformPoint(links[k].inertial.com) * links[k].inertial.mass;
  }
  const double mass = totalMass();
  return mass > 0.0 ? weighted / mass : Vec3{};
}

double Airframe::wingArea() const {
  double area = 0.0;
  for (const AirframeSurface& surface : surfaces) {
    if (surface.role == SurfaceRole::kWing) {
      area += surface.model.geometry.area();
    }
  }
  return area;
}

double Airframe::wingSpan() const {
  double lowest = 1e300;
  double highest = -1e300;
  const Quat to_flight = flight_frame.conjugate();
  for (const AirframeSurface& surface : surfaces) {
    if (surface.role != SurfaceRole::kWing) {
      continue;
    }
    const Pose pose = restPose(surface.link);
    for (const Vec3& point : surface.model.geometry.boundary_leading_edge) {
      const double y = to_flight.rotate(pose.transformPoint(point)).y;
      lowest = std::min(lowest, y);
      highest = std::max(highest, y);
    }
  }
  return highest > lowest ? highest - lowest : 0.0;
}

double Airframe::wingAspectRatio() const {
  const double area = wingArea();
  const double span = wingSpan();
  return area > 0.0 ? span * span / area : 0.0;
}

double Airframe::meanWingChord() const {
  double area = 0.0;
  double span = 0.0;
  for (const AirframeSurface& surface : surfaces) {
    if (surface.role == SurfaceRole::kWing) {
      area += surface.model.geometry.area();
      span += surface.model.geometry.span();
    }
  }
  return span > 0.0 ? area / span : 0.0;
}

Airframe airframeFromJson(const Json& json) {
  Reader root(json, "airframe");
  Airframe airframe;
  const std::string format = root.text("format", "ornithopter-airframe/1");
  if (format.rfind("ornithopter-airframe/", 0) != 0) {
    root.fail("format", "this is not an ornithopter airframe file (\"" + format + "\")");
  }
  if (format != "ornithopter-airframe/1") {
    root.fail("format", "version \"" + format + "\" is newer than this simulator understands (ornithopter-airframe/1)");
  }
  airframe.name = root.text("name", "ornithopter");
  airframe.description = root.text("description", "");
  if (root.hasObject("flight_frame")) {
    Reader frame = root.child("flight_frame");
    const Vec3 rpy = frame.vector("rpy", Vec3{});
    airframe.flight_frame = Quat::fromRpy(rpy.x, rpy.y, rpy.z);
    frame.finish();
  } else {
    root.raw("flight_frame");
  }
  const Json* links = root.raw("links");
  if (links == nullptr) {
    root.fail("links", "missing");
  }
  readLinks(*links, airframe);
  readAero(root.child("aero"), airframe);  // before the surfaces: the wake decides which polar they use
  readSurfaces(root.raw("surfaces"), airframe);
  readBody(root.child("body"), airframe);
  readDrive(root.raw("drive"), airframe);
  readControls(root.raw("controls"), airframe);
  readController(root.child("controller"), airframe);
  Reader launch = root.child("launch");
  LaunchSpec& l = airframe.launch;
  l.start_position = launch.vector("start_position", l.start_position);
  l.start_pitch_up = launch.number("start_pitch_up", l.start_pitch_up);
  l.start_heading = launch.number("start_heading", l.start_heading);
  l.launch_speed = launch.number("launch_speed", l.launch_speed);
  l.launch_duration = launch.number("launch_duration", l.launch_duration);
  l.launch_gain = launch.number("launch_gain", l.launch_gain);
  l.launch_max_acceleration = launch.number("launch_max_acceleration", l.launch_max_acceleration);
  launch.finish();
  Reader logs = root.child("logs");
  airframe.logs.wingbeat_csv = logs.text("wingbeat_csv", "");
  airframe.logs.torque_trace_csv = logs.text("torque_trace_csv", "");
  airframe.logs.torque_trace_decimation = logs.integer("torque_trace_decimation", 5);
  airframe.logs.drive_wingbeat_csv = logs.text("drive_wingbeat_csv", "");
  logs.finish();
  root.finish();

  for (const AirframeLink& link : airframe.links) {
    if (!(link.inertial.mass > 0.0)) {
      throw std::invalid_argument("links." + link.name + ": mass must be positive (the simulator needs it)");
    }
  }
  // Inertia of every jointed subtree about its joint axis (rest pose).
  for (std::size_t k = 1; k < airframe.links.size(); ++k) {
    AirframeLink& joint = airframe.links[k];
    const Pose joint_pose = airframe.restPose(static_cast<int>(k));
    const Vec3 axis = joint_pose.orientation.rotate(joint.axis);
    double inertia = 0.0;
    for (std::size_t m = k; m < airframe.links.size(); ++m) {
      int ancestor = static_cast<int>(m);
      while (ancestor > 0 && ancestor != static_cast<int>(k)) {
        ancestor = airframe.links[static_cast<std::size_t>(ancestor)].parent;
      }
      if (ancestor != static_cast<int>(k)) {
        continue;
      }
      const AirframeLink& link = airframe.links[m];
      const Pose pose = airframe.restPose(static_cast<int>(m));
      const Vec3 com = pose.transformPoint(link.inertial.com);
      const Vec3 arm = com - joint_pose.position;
      const Vec3 radial = arm - axis * dot(arm, axis);
      const Vec3 local_axis = pose.orientation.inverseRotate(axis);
      inertia += dot(local_axis, link.inertial.inertia * local_axis) + link.inertial.mass * radial.squaredNorm();
    }
    joint.axis_inertia = inertia;
  }
  return airframe;
}

Airframe loadAirframe(const std::string& path, const std::vector<std::string>& overrides) {
  Json json = Json::load(path);
  for (const std::string& assignment : overrides) {
    const std::size_t equals = assignment.find('=');
    if (equals == std::string::npos || equals == 0) {
      throw std::invalid_argument("override \"" + assignment + "\" is not of the form path=value");
    }
    json.setPath(assignment.substr(0, equals), assignment.substr(equals + 1));
  }
  try {
    Airframe airframe = airframeFromJson(json);
    airframe.source_path = path;
    return airframe;
  } catch (const std::exception& error) {
    throw std::invalid_argument(path + ": " + error.what());
  }
}

std::vector<std::string> checkAirframe(const Airframe& airframe) {
  std::vector<std::string> notes;
  std::ostringstream text;
  text.imbue(std::locale::classic());
  const auto add = [&](const std::string& message) { notes.push_back(message); };

  if (airframe.surfaces.empty()) {
    add("no lifting surfaces: the model has no aerodynamics apart from the fuselage");
  }
  int wings = 0;
  for (const AirframeSurface& surface : airframe.surfaces) {
    wings += surface.role == SurfaceRole::kWing ? 1 : 0;
    if (surface.role == SurfaceRole::kWing && surface.side != 0 && surface.partner < 0) {
      add("surface " + surface.name + " is a " + (surface.side > 0 ? std::string("left") : std::string("right")) +
          " wing without a partner: the wake treats its root as a free tip");
    }
    const double area = surface.model.geometry.area();
    if (!(area > 1e-6)) {
      add("surface " + surface.name + " has (almost) no area");
    }
  }
  if (wings == 0) {
    add("no surface has the role \"wing\": lift, thrust and the flapping averages use the wings");
  }
  std::vector<int> claimed(airframe.links.size(), 0);
  for (const DrivenJointSpec& joint : airframe.drive.joints) {
    claimed[static_cast<std::size_t>(joint.link)] |= 1;
  }
  for (const ControlSurfaceSpec& control : airframe.controls) {
    if ((claimed[static_cast<std::size_t>(control.link)] & 1) != 0) {
      add("joint " + control.joint + " is driven by the flapping mechanism and by a servo");
    }
    claimed[static_cast<std::size_t>(control.link)] |= 2;
    const AirframeLink& link = airframe.links[static_cast<std::size_t>(control.link)];
    if (control.limit > std::min(std::fabs(link.lower_limit), std::fabs(link.upper_limit)) + 1e-6) {
      add("control " + control.name + ": deflection limit " + std::to_string(radToDeg(control.limit)) +
          " deg is beyond the joint limits");
    }
  }
  for (std::size_t k = 1; k < airframe.links.size(); ++k) {
    const AirframeLink& link = airframe.links[k];
    if (link.joint_type == JointType::kRevolute && claimed[k] == 0 && !(link.spring_stiffness > 0.0)) {
      add("revolute joint " + link.joint_name + " is neither driven, nor a control, nor sprung: it swings freely" +
          (link.damping > 0.0 ? std::string(" (only damped)") : std::string("")) +
          " - make it fixed, give it a spring, or list it under controls");
    }
    if (link.inertial.mass < 1e-3 && link.joint_type == JointType::kRevolute) {
      add("link " + link.name + " weighs " + std::to_string(link.inertial.mass * 1000.0) +
          " g: check its mass (a moving part's inertia matters for the drive)");
    }
  }
  // A lightly damped passive (sprung) joint that carries a lifting surface couples with the unsteady
  // aerodynamics, which are explicit in time: at a 1 ms step that loop can go unstable (seen with a two-panel
  // wing whose hand hinge had a damping ratio of ~0.05: diverged within 2 s at 1 ms, converged at 0.5 ms).
  for (std::size_t k = 1; k < airframe.links.size(); ++k) {
    const AirframeLink& link = airframe.links[k];
    if (link.joint_type != JointType::kRevolute || claimed[k] != 0 || !(link.spring_stiffness > 0.0)) {
      continue;
    }
    bool carries_surface = false;
    for (const AirframeSurface& surface : airframe.surfaces) {
      int ancestor = surface.link;
      while (ancestor > 0 && ancestor != static_cast<int>(k)) {
        ancestor = airframe.links[static_cast<std::size_t>(ancestor)].parent;
      }
      carries_surface = carries_surface || ancestor == static_cast<int>(k);
    }
    const double inertia = std::max(link.axis_inertia, 1e-12);
    const double damping_ratio = link.damping / (2.0 * std::sqrt(link.spring_stiffness * inertia));
    if (carries_surface && damping_ratio < 0.3) {
      add("passive joint " + link.joint_name + " (spring " + std::to_string(link.spring_stiffness) +
          " N m/rad, damping ratio " + std::to_string(damping_ratio) +
          ") carries a lifting surface: fly it with a time step of 0.5 ms or less (ornithopter_cli fly --dt 0.0005; "
          "Gazebo <max_step_size>0.0005</max_step_size>) - at 1 ms the explicit unsteady aerodynamics can make it "
          "diverge - or give the joint more damping");
    }
  }
  if (airframe.drive.present) {
    const FlapMechanism mechanism = makeFlapMechanism(airframe.drive.params);
    const WingLinkage& four_bar = mechanism.linkage();
    for (const DrivenJointSpec& joint : airframe.drive.joints) {
      const AirframeLink& link = airframe.links[static_cast<std::size_t>(joint.link)];
      const double low = joint.gain * (joint.gain > 0 ? four_bar.angleMin() : four_bar.angleMax());
      const double high = joint.gain * (joint.gain > 0 ? four_bar.angleMax() : four_bar.angleMin());
      const double joint_low = joint.up_sign > 0 ? link.lower_limit : -link.upper_limit;
      const double joint_high = joint.up_sign > 0 ? link.upper_limit : -link.lower_limit;
      if (low < joint_low - 1e-6 || high > joint_high + 1e-6) {
        add("drive: the stroke of joint " + joint.joint + " (" + std::to_string(radToDeg(low)) + " .. " +
            std::to_string(radToDeg(high)) + " deg) goes beyond its joint limits");
      }
    }
    const LinkageParams& linkage = airframe.drive.params.linkage;
    for (const DrivenJointSpec& joint : airframe.drive.joints) {
      const double inertia = airframe.links[static_cast<std::size_t>(joint.link)].axis_inertia;
      const double dt = 0.001;
      const double beta = (linkage.coupling_damping * dt + linkage.coupling_stiffness * dt * dt) / std::max(inertia, 1e-12);
      if (beta > 1.0) {
        add("drive: the pushrod coupling (stiffness " + std::to_string(linkage.coupling_stiffness) + " N m/rad, damping " +
            std::to_string(linkage.coupling_damping) + " N m s/rad) is too stiff for the light wing " + joint.joint +
            " (inertia " + std::to_string(inertia) + " kg m^2) at a 1 ms step; lower drive.linkage.coupling_damping below " +
            std::to_string(0.5 * inertia / dt) + " and coupling_stiffness below " + std::to_string(0.5 * inertia / (dt * dt)));
      }
    }
    if (four_bar.minTransmissionAngle() < degToRad(30.0)) {
      add("drive: the smallest transmission angle of the linkage is " +
          std::to_string(radToDeg(four_bar.minTransmissionAngle())) + " deg (below 30 deg the pushrod loads grow fast)");
    }
  } else {
    add("no flapping drive: the wings do not flap (a glider, or the drive is still to be described)");
  }
  return notes;
}

std::string describeAirframe(const Airframe& airframe) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << std::fixed;
  const Vec3 com = airframe.centreOfMass();
  out << "airframe " << airframe.name << (airframe.source_path.empty() ? "" : " (" + airframe.source_path + ")") << "\n";
  if (!airframe.description.empty()) {
    out << "  " << airframe.description << "\n";
  }
  out << std::setprecision(4) << "  mass " << airframe.totalMass() << " kg, centre of mass (" << com.x << ", " << com.y
      << ", " << com.z << ") m in the body link frame\n";
  const double area = airframe.wingArea();
  out << "  wings: area " << area << " m^2, span " << airframe.wingSpan() << " m, aspect ratio "
      << std::setprecision(2) << airframe.wingAspectRatio() << ", mean chord " << std::setprecision(4)
      << airframe.meanWingChord() << " m, wing loading " << std::setprecision(1)
      << (area > 0.0 ? airframe.totalMass() * kGravity / area : 0.0) << " N/m^2\n";
  out << "  links (" << airframe.links.size() << "):\n";
  for (const AirframeLink& link : airframe.links) {
    out << "    " << link.name << std::setprecision(4) << "  " << link.inertial.mass * 1000.0 << " g";
    if (link.parent >= 0) {
      const Vec3 axis = airframe.restPose(static_cast<int>(&link - &airframe.links[0])).orientation.rotate(link.axis);
      out << "  <- " << airframe.links[static_cast<std::size_t>(link.parent)].name << " by "
          << (link.joint_type == JointType::kRevolute ? "revolute " : "fixed ") << link.joint_name;
      if (link.joint_type == JointType::kRevolute) {
        out << std::setprecision(3) << " axis (" << axis.x << ", " << axis.y << ", " << axis.z << ") limits "
            << std::setprecision(1) << radToDeg(link.lower_limit) << " .. " << radToDeg(link.upper_limit) << " deg";
      }
    }
    out << "\n";
  }
  out << "  surfaces (" << airframe.surfaces.size() << "):\n";
  for (const AirframeSurface& surface : airframe.surfaces) {
    const SurfaceGeometry& geometry = surface.model.geometry;
    out << "    " << surface.name << ": " << surfaceRoleName(surface.role)
        << (surface.side > 0 ? " left" : surface.side < 0 ? " right" : " centre") << " on " << surface.link_name
        << std::setprecision(4) << ", area " << geometry.area() << " m^2, span " << geometry.span() << " m, "
        << geometry.strips.size() << " strips, lift slope " << std::setprecision(2) << surface.model.airfoil.lift_slope
        << "/rad";
    if (airframe.aero.wake.enabled) {
      out << (surface.sheds_wake ? ", lifting line with wake" : ", finite-wing polar (feels the wakes of the others)");
    }
    if (!surface.partner_name.empty()) {
      out << ", partner " << surface.partner_name;
    }
    out << "\n";
  }
  if (airframe.drive.present) {
    const FlapDriveParams& p = airframe.drive.params;
    const FlapMechanism mechanism = makeFlapMechanism(p);
    const WingLinkage& linkage = mechanism.linkage();
    const bool plane = p.layout == MechanismLayout::kPlaneCrank;
    out << "  drive: " << (p.prescribed ? "prescribed (ideal crank speed)" : "DC motor") << ", "
        << mechanismLayoutName(p.layout) << ", stroke " << std::setprecision(1) << radToDeg(linkage.angleMin())
        << " .. " << radToDeg(linkage.angleMax()) << " deg, downstroke/upstroke time " << std::setprecision(2)
        << linkage.downstrokeRatio() << ", min transmission angle " << std::setprecision(1)
        << radToDeg(linkage.minTransmissionAngle()) << " deg, crank " << std::setprecision(2)
        << (plane ? p.plane_crank.crank_radius : p.four_bar.crank_radius) * 1000.0 << " mm, pushrod "
        << (plane ? p.plane_crank.coupler_length : p.four_bar.coupler_length) * 1000.0 << " mm, lever "
        << linkage.leverLength() * 1000.0 << " mm\n";
    out << "    joints:";
    for (const DrivenJointSpec& joint : airframe.drive.joints) {
      out << " " << joint.joint << (joint.side == 0 ? " (left)" : " (right)");
    }
    out << "\n";
    if (p.linkage.spring_stiffness > 0.0) {
      out << "    hinge springs " << p.linkage.spring_stiffness << " N m/rad, relaxed at "
          << radToDeg(p.linkage.spring_rest_angle) << " deg\n";
    }
  }
  if (!airframe.controls.empty()) {
    out << "  controls:\n";
    for (const ControlSurfaceSpec& control : airframe.controls) {
      out << "    " << control.name << " (" << control.joint << "): pitch " << control.pitch_gain << ", roll "
          << control.roll_gain << ", yaw " << control.yaw_gain << ", limit " << std::setprecision(1)
          << radToDeg(control.limit) << " deg\n" << std::setprecision(2);
    }
  }
  const WakeParams& wake = airframe.aero.wake;
  out << "  aerodynamics: " << (wake.enabled ? "vortex wake" : "quasi-steady strips with finite-wing correction")
      << (airframe.aero.dynamic_stall ? ", dynamic stall" : "") << (airframe.aero.pitch_rate_effects ? ", pitch-rate terms" : "")
      << (wake.enabled && wake.ground_effect ? ", ground effect" : "")
      << (airframe.aero.turbulence.enabled ? ", turbulence" : "") << "\n";
  return out.str();
}

}  // namespace ornithopter
