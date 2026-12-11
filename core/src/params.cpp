#include "ornithopter/params.hpp"

#include <algorithm>
#include <cctype>
#include <locale>
#include <ostream>
#include <sstream>
#include <stdexcept>

namespace ornithopter {

namespace {

std::string trim(const std::string& text) {
  std::size_t first = 0;
  std::size_t last = text.size();
  while (first < last && std::isspace(static_cast<unsigned char>(text[first])) != 0) {
    ++first;
  }
  while (last > first && std::isspace(static_cast<unsigned char>(text[last - 1])) != 0) {
    --last;
  }
  return text.substr(first, last - first);
}

}  // namespace

double parseDouble(const std::string& text) {
  std::istringstream stream(trim(text));
  stream.imbue(std::locale::classic());
  double value = 0.0;
  stream >> value;
  if (stream.fail() || !stream.eof()) {
    throw std::invalid_argument("not a number: '" + text + "'");
  }
  return value;
}

bool parseBool(const std::string& text) {
  std::string lowered = trim(text);
  std::transform(lowered.begin(), lowered.end(), lowered.begin(),
                 [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  if (lowered == "1" || lowered == "true" || lowered == "yes" || lowered == "on") {
    return true;
  }
  if (lowered == "0" || lowered == "false" || lowered == "no" || lowered == "off") {
    return false;
  }
  throw std::invalid_argument("not a boolean: '" + text + "'");
}

Vec3 parseVec3(const std::string& text) {
  std::istringstream stream(trim(text));
  stream.imbue(std::locale::classic());
  Vec3 value;
  stream >> value.x >> value.y >> value.z;
  if (stream.fail()) {
    throw std::invalid_argument("not a vector of three numbers: '" + text + "'");
  }
  std::string rest;
  stream >> rest;
  if (!rest.empty()) {
    throw std::invalid_argument("not a vector of three numbers: '" + text + "'");
  }
  return value;
}

std::string formatDouble(double value) {
  std::ostringstream stream;
  stream.imbue(std::locale::classic());
  stream.precision(10);
  stream << value;
  return stream.str();
}

bool MapParamSource::setFromAssignment(const std::string& assignment) {
  const std::size_t equals = assignment.find('=');
  if (equals == std::string::npos || equals == 0) {
    return false;
  }
  values_[trim(assignment.substr(0, equals))] = trim(assignment.substr(equals + 1));
  return true;
}

std::string MapParamSource::text(const std::string& name) const {
  const auto found = values_.find(name);
  return found == values_.end() ? std::string() : found->second;
}

void ParamBinder::addEntry(const std::string& name, Kind kind, void* target, const std::string& unit,
                           const std::string& description) {
  if (knows(name)) {
    throw std::logic_error("ParamBinder: parameter name used twice: " + name);
  }
  entries_.push_back(Entry{name, kind, target, unit, description});
}

void ParamBinder::add(const std::string& name, double& target, const std::string& unit,
                      const std::string& description) {
  addEntry(name, Kind::kDouble, &target, unit, description);
}

void ParamBinder::add(const std::string& name, int& target, const std::string& unit, const std::string& description) {
  addEntry(name, Kind::kInt, &target, unit, description);
}

void ParamBinder::add(const std::string& name, bool& target, const std::string& unit, const std::string& description) {
  addEntry(name, Kind::kBool, &target, unit, description);
}

void ParamBinder::add(const std::string& name, std::string& target, const std::string& unit,
                      const std::string& description) {
  addEntry(name, Kind::kString, &target, unit, description);
}

void ParamBinder::add(const std::string& name, Vec3& target, const std::string& unit, const std::string& description) {
  addEntry(name, Kind::kVec3, &target, unit, description);
}

std::vector<std::string> ParamBinder::load(const ParamSource& source) {
  std::vector<std::string> loaded;
  for (const Entry& entry : entries_) {
    if (!source.has(entry.name)) {
      continue;
    }
    const std::string text = source.text(entry.name);
    try {
      switch (entry.kind) {
        case Kind::kDouble:
          *static_cast<double*>(entry.target) = parseDouble(text);
          break;
        case Kind::kInt:
          *static_cast<int*>(entry.target) = static_cast<int>(parseDouble(text));
          break;
        case Kind::kBool:
          *static_cast<bool*>(entry.target) = parseBool(text);
          break;
        case Kind::kString:
          *static_cast<std::string*>(entry.target) = trim(text);
          break;
        case Kind::kVec3:
          *static_cast<Vec3*>(entry.target) = parseVec3(text);
          break;
      }
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument("parameter '" + entry.name + "': " + error.what());
    }
    loaded.push_back(entry.name);
  }
  return loaded;
}

std::vector<std::string> ParamBinder::names() const {
  std::vector<std::string> result;
  result.reserve(entries_.size());
  for (const Entry& entry : entries_) {
    result.push_back(entry.name);
  }
  return result;
}

bool ParamBinder::knows(const std::string& name) const {
  return std::any_of(entries_.begin(), entries_.end(), [&name](const Entry& entry) { return entry.name == name; });
}

std::string ParamBinder::format(const Entry& entry) {
  switch (entry.kind) {
    case Kind::kDouble:
      return formatDouble(*static_cast<const double*>(entry.target));
    case Kind::kInt:
      return std::to_string(*static_cast<const int*>(entry.target));
    case Kind::kBool:
      return *static_cast<const bool*>(entry.target) ? "true" : "false";
    case Kind::kString:
      return *static_cast<const std::string*>(entry.target);
    case Kind::kVec3: {
      const Vec3& value = *static_cast<const Vec3*>(entry.target);
      return formatDouble(value.x) + " " + formatDouble(value.y) + " " + formatDouble(value.z);
    }
  }
  return std::string();
}

void ParamBinder::dump(std::ostream& out) const {
  for (const Entry& entry : entries_) {
    out << entry.name << " = " << format(entry) << "   # [" << entry.unit << "] " << entry.description << "\n";
  }
}

std::string ParamBinder::valueText(const std::string& name) const {
  for (const Entry& entry : entries_) {
    if (entry.name == name) {
      return format(entry);
    }
  }
  throw std::invalid_argument("ParamBinder: unknown parameter " + name);
}

}  // namespace ornithopter
