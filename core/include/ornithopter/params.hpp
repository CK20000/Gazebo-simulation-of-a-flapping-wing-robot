// Named parameters: one table per plugin, used three ways
//   * a Gazebo plugin loads overrides from its <plugin> SDF element,
//   * the command-line tools load overrides from name=value arguments,
//   * tools/check_consistency.py compares a dump of the defaults with the model files.
// The names are written once, in the describe...() functions of plugin_logic.cpp.
#pragma once

#include <iosfwd>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "ornithopter/math.hpp"

namespace ornithopter {

/// Where parameter values come from (an SDF element, a command line, a test).
class ParamSource {
 public:
  virtual ~ParamSource() = default;
  virtual bool has(const std::string& name) const = 0;
  /// Text of the parameter; only called when has(name) is true.
  virtual std::string text(const std::string& name) const = 0;
};

/// A ParamSource backed by a map, for tools and tests ("name=value").
class MapParamSource : public ParamSource {
 public:
  MapParamSource() = default;
  explicit MapParamSource(std::map<std::string, std::string> values) : values_(std::move(values)) {}

  void set(const std::string& name, const std::string& value) { values_[name] = value; }
  /// Parses "name=value"; returns false when there is no '='.
  bool setFromAssignment(const std::string& assignment);

  bool has(const std::string& name) const override { return values_.count(name) > 0; }
  std::string text(const std::string& name) const override;
  const std::map<std::string, std::string>& values() const { return values_; }

 private:
  std::map<std::string, std::string> values_;
};

/// Binds parameter names to the variables of a configuration struct.
class ParamBinder {
 public:
  void add(const std::string& name, double& target, const std::string& unit, const std::string& description);
  void add(const std::string& name, int& target, const std::string& unit, const std::string& description);
  void add(const std::string& name, bool& target, const std::string& unit, const std::string& description);
  void add(const std::string& name, std::string& target, const std::string& unit, const std::string& description);
  void add(const std::string& name, Vec3& target, const std::string& unit, const std::string& description);

  /// Overwrites every bound variable that the source provides.  Returns the names that were loaded.
  /// Throws std::invalid_argument when a value cannot be parsed.
  std::vector<std::string> load(const ParamSource& source);

  /// Names bound so far, in the order they were added.
  std::vector<std::string> names() const;
  bool knows(const std::string& name) const;

  /// One line per parameter: "name = value   # [unit] description".
  void dump(std::ostream& out) const;
  /// Current value of a parameter as text (the same text an SDF element would hold).
  std::string valueText(const std::string& name) const;

 private:
  enum class Kind { kDouble, kInt, kBool, kString, kVec3 };
  struct Entry {
    std::string name;
    Kind kind;
    void* target;
    std::string unit;
    std::string description;
  };
  void addEntry(const std::string& name, Kind kind, void* target, const std::string& unit,
                const std::string& description);
  static std::string format(const Entry& entry);

  std::vector<Entry> entries_;
};

/// Locale-independent conversions (Gazebo and Qt may switch the process locale).
double parseDouble(const std::string& text);
bool parseBool(const std::string& text);
Vec3 parseVec3(const std::string& text);
std::string formatDouble(double value);

}  // namespace ornithopter
