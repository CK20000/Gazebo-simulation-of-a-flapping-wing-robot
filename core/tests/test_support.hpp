// Helpers shared by the tests: paths of the shipped airframes and small airframes built in code.
#pragma once

#include <string>

#include "ornithopter/airframe.hpp"
#include "ornithopter/json.hpp"

namespace test_support {

inline std::string sourcePath(const std::string& relative) {
#ifdef ORNITHOPTER_SOURCE_DIR
  return std::string(ORNITHOPTER_SOURCE_DIR) + "/" + relative;
#else
  return "../" + relative;
#endif
}

inline ornithopter::Json vec(double x, double y, double z) { return ornithopter::Json::array({x, y, z}); }

inline ornithopter::Json bodyLink(double mass) {
  using ornithopter::Json;
  Json link = Json::object();
  link.set("name", "body");
  link.set("mass", mass);
  link.set("com", vec(0.0, 0.0, 0.0));
  Json inertia = Json::object();
  inertia.set("ixx", 0.01);
  inertia.set("iyy", 0.02);
  inertia.set("izz", 0.02);
  link.set("inertia", inertia);
  return link;
}

/// A rectangular planform table.
inline ornithopter::Json rectangle(double chord) {
  using ornithopter::Json;
  Json rows = Json::array();
  rows.push(Json::array({0.0, chord, 0.0}));
  rows.push(Json::array({1.0, chord, 0.0}));
  return rows;
}

/// Thin round-nosed 2-D section with a lift slope of 2 pi, no drag (so all drag is induced).
inline ornithopter::Json idealSection() {
  using ornithopter::Json;
  Json section = Json::object();
  section.set("lift_slope_2d", 2.0 * ornithopter::kPi);
  section.set("cd0", 0.0);
  section.set("suction_efficiency", 1.0);
  section.set("alpha_stall_deg", 30.0);
  section.set("oswald_efficiency", 1.0);
  return section;
}

/// A fixed rectangular wing on a 1 kg body: chord along +x, normal +z, span along y.
/// halves = true: a left and a right surface meeting at y = 0 (partners); false: one surface.
inline ornithopter::Json rectangularWing(double span, double chord, int strips, bool wake, bool halves = false) {
  using ornithopter::Json;
  Json root = Json::object();
  root.set("format", "ornithopter-airframe/1");
  root.set("name", "rectangle");
  Json links = Json::array();
  links.push(bodyLink(1.0));
  root.set("links", links);
  Json surfaces = Json::array();
  const auto surface = [&](const char* name, const char* side, double root_y, double direction, double length,
                           int count, const char* partner) {
    Json entry = Json::object();
    entry.set("name", name);
    entry.set("link", "body");
    entry.set("role", "wing");
    entry.set("side", side);
    if (partner != nullptr) {
      entry.set("partner", partner);
    }
    Json planform = Json::object();
    planform.set("root", vec(0.25 * chord, root_y, 0.0));  // quarter chord on the body origin
    planform.set("span_axis", vec(0.0, direction, 0.0));
    planform.set("span_length", length);
    planform.set("chord_axis", vec(1.0, 0.0, 0.0));
    planform.set("normal_axis", vec(0.0, 0.0, 1.0));
    planform.set("stations", rectangle(chord));
    entry.set("planform", planform);
    entry.set("strips", count);
    entry.set("section", idealSection());
    entry.set("aspect_ratio", span / chord);
    entry.set("added_mass_factor", 0.0);
    surfaces.push(entry);
  };
  if (halves) {
    surface("left_wing", "left", 0.0, 1.0, 0.5 * span, strips / 2, "right_wing");
    surface("right_wing", "right", 0.0, -1.0, 0.5 * span, strips / 2, "left_wing");
  } else {
    surface("wing", "center", -0.5 * span, 1.0, span, strips, nullptr);
  }
  root.set("surfaces", surfaces);
  Json aero = Json::object();
  aero.set("air_density", 1.225);
  Json wake_json = Json::object();
  wake_json.set("enabled", wake);
  aero.set("wake", wake_json);
  root.set("aero", aero);
  return root;
}

/// A generic flapping ornithopter that is not bird2: body, two flapping wings, a horizontal tail
/// on an elevator joint and a vertical fin with a rudder joint (mass 0.3 kg, span 0.9 m).
inline ornithopter::Json conventionalOrnithopter() {
  using ornithopter::Json;
  const double span_half = 0.45;
  Json root = Json::object();
  root.set("format", "ornithopter-airframe/1");
  root.set("name", "test_conventional");
  Json links = Json::array();
  Json body = bodyLink(0.24);
  body.set("com", vec(0.02, 0.0, -0.01));
  Json inertia = Json::object();
  inertia.set("ixx", 2.0e-4);
  inertia.set("iyy", 1.5e-3);
  inertia.set("izz", 1.6e-3);
  body.set("inertia", inertia);
  links.push(body);
  const auto child = [&](const char* name, const char* joint, Json xyz, Json axis, double lower, double upper,
                         double mass, Json com, double ixx, double iyy, double izz) {
    Json link = Json::object();
    link.set("name", name);
    link.set("parent", "body");
    Json joint_json = Json::object();
    joint_json.set("name", joint);
    joint_json.set("type", "revolute");
    joint_json.set("xyz", xyz);
    joint_json.set("axis", axis);
    joint_json.set("lower", lower);
    joint_json.set("upper", upper);
    joint_json.set("damping", 0.001);
    link.set("joint", joint_json);
    link.set("mass", mass);
    link.set("com", com);
    Json link_inertia = Json::object();
    link_inertia.set("ixx", ixx);
    link_inertia.set("iyy", iyy);
    link_inertia.set("izz", izz);
    link.set("inertia", link_inertia);
    links.push(link);
  };
  // Wings hinged on body x at the top of the fuselage; frames parallel to the body frame.
  child("left_wing_link", "left_flap", vec(0.0, 0.01, 0.02), vec(1.0, 0.0, 0.0), -0.8, 0.8, 0.015,
        vec(-0.04, 0.18, 0.0), 2.0e-4, 1.5e-5, 2.1e-4);
  child("right_wing_link", "right_flap", vec(0.0, -0.01, 0.02), vec(1.0, 0.0, 0.0), -0.8, 0.8, 0.015,
        vec(-0.04, -0.18, 0.0), 2.0e-4, 1.5e-5, 2.1e-4);
  // Elevator: horizontal tail hinged about body y; fin + rudder hinged about body z.
  child("elevator_link", "elevator_joint", vec(-0.32, 0.0, 0.0), vec(0.0, 1.0, 0.0), -0.5, 0.5, 0.004,
        vec(-0.03, 0.0, 0.0), 1.0e-5, 2.0e-6, 1.2e-5);
  child("rudder_link", "rudder_joint", vec(-0.32, 0.0, 0.0), vec(0.0, 0.0, 1.0), -0.5, 0.5, 0.003,
        vec(-0.03, 0.0, 0.05), 3.0e-6, 3.0e-6, 1.0e-6);
  root.set("links", links);

  Json surfaces = Json::array();
  const auto wing = [&](const char* name, const char* link, const char* side, double direction, const char* joint,
                        double up_sign, const char* partner) {
    Json entry = Json::object();
    entry.set("name", name);
    entry.set("link", link);
    entry.set("role", "wing");
    entry.set("side", side);
    entry.set("partner", partner);
    Json planform = Json::object();
    planform.set("root", vec(0.04, 0.0, 0.0));
    planform.set("span_axis", vec(0.0, direction, 0.0));
    planform.set("span_length", span_half);
    planform.set("chord_axis", vec(1.0, 0.0, 0.0));
    planform.set("normal_axis", vec(0.0, 0.0, 1.0));
    Json stations = Json::array();
    stations.push(Json::array({0.0, 0.16, 0.0}));
    stations.push(Json::array({0.7, 0.14, 0.0}));
    stations.push(Json::array({1.0, 0.06, 0.0}));
    planform.set("stations", stations);
    entry.set("planform", planform);
    entry.set("strips", 10);
    Json section = Json::object();
    section.set("cd0", 0.03);
    section.set("suction_efficiency", 0.6);
    entry.set("section", section);
    Json twist = Json::object();
    twist.set("joint", joint);
    twist.set("up_sign", up_sign);
    twist.set("rate_gain", 0.03);
    entry.set("twist", twist);
    surfaces.push(entry);
  };
  // Left wing (along +y): a positive rotation about +x raises its tip -> up_sign +1; right wing -1.
  wing("left_wing", "left_wing_link", "left", 1.0, "left_flap", 1.0, "right_wing");
  wing("right_wing", "right_wing_link", "right", -1.0, "right_flap", -1.0, "left_wing");
  Json tail = Json::object();
  tail.set("name", "stabiliser");
  tail.set("link", "elevator_link");
  tail.set("role", "tail");
  Json tail_planform = Json::object();
  tail_planform.set("root", vec(0.0, -0.12, 0.0));
  tail_planform.set("span_axis", vec(0.0, 1.0, 0.0));
  tail_planform.set("span_length", 0.24);
  tail_planform.set("chord_axis", vec(1.0, 0.0, 0.0));
  tail_planform.set("normal_axis", vec(0.0, 0.0, 1.0));
  tail_planform.set("stations", rectangle(0.08));
  tail.set("planform", tail_planform);
  tail.set("strips", 6);
  surfaces.push(tail);
  Json fin = Json::object();
  fin.set("name", "fin");
  fin.set("link", "rudder_link");
  fin.set("role", "fin");
  Json fin_planform = Json::object();
  fin_planform.set("root", vec(0.0, 0.0, 0.0));
  fin_planform.set("span_axis", vec(0.0, 0.0, 1.0));
  fin_planform.set("span_length", 0.10);
  fin_planform.set("chord_axis", vec(1.0, 0.0, 0.0));
  fin_planform.set("normal_axis", vec(0.0, 1.0, 0.0));
  fin_planform.set("stations", rectangle(0.08));
  fin.set("planform", fin_planform);
  fin.set("strips", 4);
  fin.set("legacy_downwash", false);
  surfaces.push(fin);
  root.set("surfaces", surfaces);

  Json drive = Json::object();
  drive.set("type", "motor");
  drive.set("layout", "dual_crank");
  Json four_bar = Json::object();
  four_bar.set("design", "target");
  four_bar.set("amplitude_deg", 28.0);
  four_bar.set("mid_stroke_deg", 5.0);
  four_bar.set("rocker_length", 0.015);
  four_bar.set("hinge_u", 0.0);
  four_bar.set("hinge_v", 0.03);
  drive.set("four_bar", four_bar);
  Json joints = Json::array();
  Json left = Json::object();
  left.set("joint", "left_flap");
  left.set("side", "left");
  left.set("up_sign", 1.0);
  joints.push(left);
  Json right = Json::object();
  right.set("joint", "right_flap");
  right.set("side", "right");
  right.set("up_sign", -1.0);
  joints.push(right);
  drive.set("joints", joints);
  Json motor = Json::object();
  motor.set("gear_ratio", 24.0);
  drive.set("motor", motor);
  Json speed = Json::object();
  speed.set("max_frequency", 9.0);
  drive.set("speed_control", speed);
  root.set("drive", drive);

  Json controls = Json::array();
  Json elevator = Json::object();
  elevator.set("name", "elevator");
  elevator.set("joint", "elevator_joint");
  // A positive rotation about +y raises the trailing edge (it lies at -x): up_sign +1.
  elevator.set("up_sign", 1.0);
  Json elevator_mix = Json::object();
  elevator_mix.set("pitch", 1.0);
  elevator.set("mix", elevator_mix);
  elevator.set("limit", 0.4);
  controls.push(elevator);
  Json rudder = Json::object();
  rudder.set("name", "rudder");
  rudder.set("joint", "rudder_joint");
  // A positive rotation about +z swings the trailing edge (at -x) towards -y (right): trailing edge left = negative.
  rudder.set("up_sign", -1.0);
  Json rudder_mix = Json::object();
  rudder_mix.set("yaw", 1.0);
  rudder.set("mix", rudder_mix);
  rudder.set("limit", 0.4);
  controls.push(rudder);
  root.set("controls", controls);
  return root;
}

}  // namespace test_support
