#include "mini_test.hpp"

#include <cmath>

#include "ornithopter/airframe.hpp"
#include "ornithopter/bird2.hpp"
#include "test_support.hpp"

using namespace ornithopter;

TEST_CASE(airframe, bird2_file_matches_the_v2_model_code) {
  const Airframe airframe = loadAirframe(test_support::sourcePath("airframes/bird2/airframe.json"));
  const Bird2Model model = makeBird2Model();
  CHECK(airframe.links.size() == 5);
  CHECK(airframe.dofCount() == 4);
  CHECK_NEAR(airframe.totalMass(), model.totalMass(), 1e-9);
  const Vec3 com = airframe.centreOfMass();
  const Vec3 expected = model.centreOfMass();
  CHECK_NEAR(com.x, expected.x, 1e-9);
  CHECK_NEAR(com.y, expected.y, 1e-9);
  CHECK_NEAR(com.z, expected.z, 1e-9);
  CHECK_NEAR(airframe.wingArea(), model.wingArea(), 1e-9);
  CHECK_NEAR(airframe.wingSpan(), model.wingSpan(), 1e-6);
  // The strips are exactly v2's.
  for (std::size_t s = 0; s < 4; ++s) {
    const SurfaceGeometry& a = airframe.surfaces[s].model.geometry;
    const SurfaceGeometry& b = model.surfaces[s].geometry;
    REQUIRE(a.strips.size() == b.strips.size());
    for (std::size_t i = 0; i < a.strips.size(); ++i) {
      CHECK_NEAR(a.strips[i].chord, b.strips[i].chord, 1e-12);
      CHECK_NEAR(a.strips[i].width, b.strips[i].width, 1e-12);
      CHECK_NEAR((a.strips[i].leading_edge - b.strips[i].leading_edge).norm(), 0.0, 1e-12);
    }
    CHECK_NEAR(airframe.surfaces[s].model.airfoil.lift_slope, model.surfaces[s].airfoil.lift_slope, 1e-12);
    CHECK_NEAR(airframe.surfaces[s].model.airfoil.induced_drag_factor,
               model.surfaces[s].airfoil.induced_drag_factor, 1e-12);
  }
  // Joint poses and axes.
  for (std::size_t s = 0; s < 4; ++s) {
    const AirframeLink& link = airframe.links[s + 1];
    const HingeDefinition& hinge = model.hinges[s];
    CHECK(link.joint_name == hinge.joint_name);
    const Vec3 v{0.3, -0.2, 0.9};
    CHECK_NEAR((link.joint_pose.orientation.rotate(v) - hinge.rest_pose.orientation.rotate(v)).norm(), 0.0, 1e-9);
    CHECK_NEAR((link.joint_pose.position - hinge.rest_pose.position).norm(), 0.0, 1e-12);
  }
  CHECK(airframe.drive.present);
  CHECK(airframe.controls.size() == 2);
  CHECK(checkAirframe(airframe).empty());
}

TEST_CASE(airframe, unknown_keys_and_bad_values_are_reported_by_name) {
  Json json = test_support::rectangularWing(1.6, 0.2, 8, false);
  json.setPath("surfaces.wing.planform.spann_length", "1.0");
  bool threw = false;
  try {
    airframeFromJson(json);
  } catch (const std::exception& error) {
    threw = true;
    const std::string message = error.what();
    CHECK(message.find("spann_length") != std::string::npos);
    CHECK(message.find("surfaces.wing.planform") != std::string::npos);
  }
  CHECK(threw);

  Json missing_link = test_support::rectangularWing(1.6, 0.2, 8, false);
  missing_link.setPath("surfaces.wing.link", "\"nowhere\"");
  CHECK_THROWS(airframeFromJson(missing_link));
  Json no_mass = test_support::rectangularWing(1.6, 0.2, 8, false);
  no_mass.setPath("links.body.mass", "0");
  CHECK_THROWS(airframeFromJson(no_mass));
  Json wrong_format = test_support::rectangularWing(1.6, 0.2, 8, false);
  wrong_format.setPath("format", "\"ornithopter-airframe/9\"");
  CHECK_THROWS(airframeFromJson(wrong_format));
  // Notes are ignored.
  Json noted = test_support::rectangularWing(1.6, 0.2, 8, false);
  noted.setPath("_note", "\"written by hand\"");
  noted.setPath("surfaces.wing._why", "\"measured\"");
  CHECK(airframeFromJson(noted).surfaces.size() == 1);
}

TEST_CASE(airframe, degrees_overrides_and_link_order) {
  Json json = test_support::conventionalOrnithopter();
  // Links listed child first: the loader sorts them.
  Json& links = json["links"];
  std::swap(links.items()[0], links.items()[1]);
  json.setPath("surfaces.left_wing.section.alpha_stall_deg", "12");
  const Airframe airframe = airframeFromJson(json);
  CHECK(airframe.links[0].name == "body");
  CHECK(airframe.links[0].parent == -1);
  for (std::size_t k = 1; k < airframe.links.size(); ++k) {
    CHECK(airframe.links[k].parent >= 0 && static_cast<std::size_t>(airframe.links[k].parent) < k);
  }
  CHECK_NEAR(airframe.surfaces[0].model.airfoil.alpha_stall, degToRad(12.0), 1e-12);
  CHECK(airframe.dofCount() == 4);
  CHECK(airframe.drive.joints.size() == 2);
  CHECK_NEAR(FourBar(airframe.drive.params.four_bar).amplitude(), degToRad(28.0), 2e-4);
  // Radians and degrees together are an error.
  Json both = test_support::conventionalOrnithopter();
  both.setPath("surfaces.left_wing.section.alpha_stall", "0.2");
  both.setPath("surfaces.left_wing.section.alpha_stall_deg", "12");
  CHECK_THROWS(airframeFromJson(both));
}

TEST_CASE(airframe, wake_switches_the_polar_to_two_dimensional) {
  const Airframe quasi = airframeFromJson(test_support::rectangularWing(1.6, 0.2, 8, false));
  const Airframe wake = airframeFromJson(test_support::rectangularWing(1.6, 0.2, 8, true));
  CHECK_NEAR(wake.surfaces[0].model.airfoil.lift_slope, kTwoPi, 1e-12);
  CHECK_NEAR(quasi.surfaces[0].model.airfoil.lift_slope, finiteWingLiftSlope(8.0), 1e-9);
  CHECK_NEAR(quasi.surfaces[0].model.airfoil.induced_drag_factor, 1.0 / (kPi * 8.0), 1e-9);
  CHECK_NEAR(wake.surfaces[0].model.airfoil.induced_drag_factor, 0.0, 1e-12);
  CHECK_NEAR(sectionLiftSlope(8.0, finiteWingLiftSlope(8.0)), kTwoPi, 1e-6);
}

TEST_CASE(airframe, checks_find_typical_mistakes) {
  Json json = test_support::conventionalOrnithopter();
  json.setPath("links.left_wing_link.mass", "0.0001");
  json.setPath("links.right_wing_link.joint.upper", "0.2");  // stroke goes beyond the joint limit
  json.setPath("surfaces.left_wing.partner", "\"\"");
  json["controls"].items().pop_back();                      // rudder joint is now free
  const Airframe airframe = airframeFromJson(json);
  const std::vector<std::string> notes = checkAirframe(airframe);
  const auto mentions = [&](const std::string& text) {
    for (const std::string& note : notes) {
      if (note.find(text) != std::string::npos) {
        return true;
      }
    }
    return false;
  };
  CHECK(mentions("left_wing_link"));
  CHECK(mentions("right_flap"));
  CHECK(mentions("without a partner"));
  CHECK(mentions("rudder_joint"));
  const std::string summary = describeAirframe(airframe);
  CHECK(summary.find("test_conventional") != std::string::npos);
}


TEST_CASE(airframe, plane_crank_layout_reads_a_target_design) {
  Json json = test_support::conventionalOrnithopter();
  Json& drive = json["drive"];
  drive.erase("four_bar");
  drive.set("layout", "plane_crank");
  Json plane = Json::object();
  plane.set("design", "target");
  plane.set("amplitude_deg", 24.0);
  plane.set("mid_stroke_deg", 3.0);
  plane.set("rocker_length", 0.015);
  plane.set("pin_offset", 0.004);
  plane.set("hinge_y", 0.006);
  plane.set("hinge_z", 0.03);
  drive.set("plane_crank", plane);
  const Airframe airframe = airframeFromJson(json);
  CHECK(airframe.drive.params.layout == MechanismLayout::kPlaneCrank);
  const FlapMechanism mechanism = makeFlapMechanism(airframe.drive.params);
  CHECK_NEAR(mechanism.linkage().amplitude(), degToRad(24.0), 2e-4);
  CHECK_NEAR(mechanism.linkage().midStroke(), degToRad(3.0), 1e-5);
  CHECK(describeAirframe(airframe).find("plane_crank") != std::string::npos);
  // a four_bar block is not read for this layout: the strict reader names it
  Json both = json;
  Json four_bar = Json::object();
  four_bar.set("design", "symmetric");
  both["drive"].set("four_bar", four_bar);
  CHECK_THROWS(airframeFromJson(both));
}
