#include "mini_test.hpp"

#include <set>
#include <sstream>
#include <string>

#include "ornithopter/plugin_logic.hpp"

using namespace ornithopter;

TEST_CASE(params, parsing_is_strict_and_locale_independent) {
  CHECK_NEAR(parseDouble(" 1.5e-3 "), 1.5e-3, 0.0);
  CHECK_NEAR(parseDouble("-7"), -7.0, 0.0);
  CHECK_THROWS(parseDouble("1,5"));
  CHECK_THROWS(parseDouble("abc"));
  CHECK_THROWS(parseDouble(""));
  CHECK(parseBool("true") && parseBool("1") && parseBool(" On "));
  CHECK(!parseBool("false") && !parseBool("0"));
  CHECK_THROWS(parseBool("maybe"));
  const Vec3 v = parseVec3("0.1 -2 3e1");
  CHECK_NEAR(v.x, 0.1, 0.0);
  CHECK_NEAR(v.y, -2.0, 0.0);
  CHECK_NEAR(v.z, 30.0, 0.0);
  CHECK_THROWS(parseVec3("1 2"));
  CHECK_THROWS(parseVec3("1 2 3 4"));
  CHECK(formatDouble(0.25) == "0.25");
}

TEST_CASE(params, binder_loads_only_what_the_source_provides) {
  double gain = 1.0;
  int count = 3;
  bool enabled = false;
  std::string file = "a.csv";
  Vec3 wind{1.0, 2.0, 3.0};
  ParamBinder binder;
  binder.add("gain", gain, "-", "a gain");
  binder.add("count", count, "-", "a count");
  binder.add("enabled", enabled, "-", "a switch");
  binder.add("file", file, "path", "a file");
  binder.add("wind", wind, "m/s", "a vector");
  CHECK_THROWS(binder.add("gain", gain, "-", "same name twice"));

  MapParamSource source;
  source.set("gain", "2.5");
  source.set("enabled", "true");
  source.set("wind", "0 -1 0.5");
  source.set("unknown_name", "9");
  const std::vector<std::string> loaded = binder.load(source);
  CHECK(loaded.size() == 3);
  CHECK_NEAR(gain, 2.5, 0.0);
  CHECK(count == 3);        // not provided: default kept
  CHECK(enabled);
  CHECK(file == "a.csv");
  CHECK_NEAR(wind.y, -1.0, 0.0);
  CHECK(binder.knows("count") && !binder.knows("unknown_name"));
  CHECK(binder.valueText("gain") == "2.5");
  CHECK(binder.valueText("wind") == "0 -1 0.5");

  MapParamSource broken;
  broken.set("count", "many");
  CHECK_THROWS(binder.load(broken));

  MapParamSource assignments;
  CHECK(assignments.setFromAssignment("gain = 4"));
  CHECK(!assignments.setFromAssignment("no equals sign"));
  binder.load(assignments);
  CHECK_NEAR(gain, 4.0, 0.0);
}

TEST_CASE(params, every_plugin_parameter_has_a_unique_name_and_round_trips) {
  AeroConfig aero;
  FlappingConfig flapping;
  TailAxisConfig pitch = makePitchConfig();
  TailAxisConfig roll = makeRollConfig();
  ParamBinder aero_binder;
  ParamBinder flapping_binder;
  ParamBinder pitch_binder;
  ParamBinder roll_binder;
  describeAeroParams(aero, aero_binder);          // would throw on a duplicate name
  describeFlappingParams(flapping, flapping_binder);
  describeTailAxisParams(pitch, pitch_binder);
  describeTailAxisParams(roll, roll_binder);
  CHECK(aero_binder.names().size() > 30);
  CHECK(flapping_binder.names().size() > 25);
  CHECK(pitch_binder.names().size() == roll_binder.names().size());

  // Aero and flapping names never collide (the command-line tool relies on it).
  std::set<std::string> seen;
  for (const std::string& name : aero_binder.names()) {
    CHECK(seen.insert(name).second);
  }
  for (const std::string& name : flapping_binder.names()) {
    CHECK(seen.insert(name).second);
  }

  // Dump -> load into a second, differently initialised config -> same values.
  AeroConfig other;
  other.air_density = 9.0;
  other.aero.wing_strips = 3;
  other.aero.wing_airfoil.cd0 = 0.5;
  other.aero.body_drag.drag_area = Vec3{9.0, 9.0, 9.0};
  other.wingbeat_csv = "something.csv";
  ParamBinder other_binder;
  describeAeroParams(other, other_binder);
  MapParamSource dumped;
  for (const std::string& name : aero_binder.names()) {
    dumped.set(name, aero_binder.valueText(name));
  }
  CHECK(other_binder.load(dumped).size() == aero_binder.names().size());
  CHECK_NEAR(other.air_density, aero.air_density, 1e-12);
  CHECK(other.aero.wing_strips == aero.aero.wing_strips);
  CHECK_NEAR(other.aero.wing_airfoil.cd0, aero.aero.wing_airfoil.cd0, 1e-12);
  CHECK_NEAR(other.aero.body_drag.drag_area.y, aero.aero.body_drag.drag_area.y, 1e-12);
  CHECK(other.wingbeat_csv.empty());

  // The dump is one readable line per parameter.
  std::ostringstream text;
  flapping_binder.dump(text);
  CHECK(text.str().find("gear_ratio = 20") != std::string::npos);
  CHECK(text.str().find("[Hz]") != std::string::npos);
}

TEST_CASE(params, configured_values_reach_the_models) {
  AeroConfig aero;
  ParamBinder binder;
  describeAeroParams(aero, binder);
  MapParamSource source;
  source.set("wing_strips", "20");
  source.set("wing_twist_rate_gain", "0.05");
  source.set("air_density", "1.0");
  binder.load(source);
  const AeroLogic logic(aero);
  CHECK(logic.model().surfaces[kLeftWing].geometry.strips.size() == 20);
  CHECK_NEAR(logic.model().surfaces[kRightWing].twist.rate_gain, 0.05, 0.0);
  CHECK_NEAR(logic.config().air_density, 1.0, 0.0);

  FlappingConfig flapping;
  ParamBinder flapping_binder;
  describeFlappingParams(flapping, flapping_binder);
  MapParamSource flapping_source;
  flapping_source.set("flap_amplitude", "0.30");
  flapping_source.set("gear_ratio", "24");
  flapping_binder.load(flapping_source);
  const FlappingLogic drive(flapping);
  CHECK_NEAR(drive.drive().mechanism().amplitude(), 0.30, 1e-9);
  CHECK_NEAR(drive.drive().params().motor.gear_ratio, 24.0, 0.0);
}
