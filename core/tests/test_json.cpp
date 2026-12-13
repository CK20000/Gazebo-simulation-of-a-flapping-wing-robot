#include "mini_test.hpp"

#include "ornithopter/json.hpp"

using namespace ornithopter;

TEST_CASE(json, parses_values_comments_and_trailing_commas) {
  const Json json = Json::parse(R"(
    // an airframe-like file
    {
      "name": "bird",   /* inline comment */
      "mass": 0.408,
      "count": 12,
      "flag": true,
      "nothing": null,
      "list": [1, -2.5e-3, "x",],
      "nested": {"a": {"b": [true, false]},},
    }
  )");
  CHECK(json.isObject());
  CHECK(json.at("name").asString() == "bird");
  CHECK_NEAR(json.at("mass").asNumber(), 0.408, 1e-15);
  CHECK(json.at("count").asInt() == 12);
  CHECK(json.at("flag").asBool());
  CHECK(json.at("nothing").isNull());
  CHECK(json.at("list").size() == 3);
  CHECK_NEAR(json.at("list")[1].asNumber(), -2.5e-3, 1e-18);
  CHECK(json.at("nested").at("a").at("b")[1].asBool() == false);
  CHECK(json.number("missing", 7.0) == 7.0);
}

TEST_CASE(json, strings_escape_and_round_trip) {
  Json json = Json::object();
  json.set("text", "line\n\"quoted\" \\ tab\t");
  json.set("unicode", "\xC3\xA9");
  json.set("numbers", Json::array({0.1, 1e-9, 123456.0, -0.0}));
  const Json again = Json::parse(json.dump());
  CHECK(again == json);
  CHECK(Json::parse("\"\\u00e9\"").asString() == "\xC3\xA9");
  const Json compact = Json::parse(json.dump(-1));
  CHECK(compact == json);
}

TEST_CASE(json, errors_name_line_and_column) {
  bool threw = false;
  try {
    Json::parse("{\n  \"a\": 1,\n  \"b\": ]\n}");
  } catch (const JsonError& error) {
    threw = true;
    const std::string message = error.what();
    CHECK(message.find("line 3") != std::string::npos);
  }
  CHECK(threw);
  CHECK_THROWS(Json::parse("{\"a\": 1, \"a\": 2}"));  // duplicate key
  CHECK_THROWS(Json::parse("[1, 2"));
  CHECK_THROWS(Json::parse("tru"));
  CHECK_THROWS(Json::parse("{} extra"));
  CHECK_THROWS(Json::parse("1").asString());
}

TEST_CASE(json, dotted_paths_set_and_find) {
  Json json = Json::parse(R"({"surfaces": [{"name": "left_wing", "strips": 12}, {"name": "tail"}], "aero": {}})");
  json.setPath("surfaces.left_wing.strips", "16");
  json.setPath("surfaces.1.role", "tail");             // not JSON: taken as a string
  json.setPath("aero.wake.enabled", "true");           // objects are created on the way
  json.setPath("drive.motor.gear_ratio", "24.5");
  CHECK(json.findPath("surfaces.left_wing.strips")->asInt() == 16);
  CHECK(json.findPath("surfaces.1.role")->asString() == "tail");
  CHECK(json.findPath("aero.wake.enabled")->asBool());
  CHECK_NEAR(json.findPath("drive.motor.gear_ratio")->asNumber(), 24.5, 1e-12);
  CHECK(json.findPath("surfaces.nothing") == nullptr);
  CHECK_THROWS(json.setPath("surfaces.nothing.strips", "1"));
}
