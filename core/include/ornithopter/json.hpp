// A small JSON value type with a reader and a writer (no external dependency).
//
// The reader accepts standard JSON plus two conveniences for hand-edited airframe files:
// comments (// to the end of the line, /* ... */) and a trailing comma before ] or }.
// Objects keep the order of their keys, so a file read and written again stays recognisable.
#pragma once

#include <cstddef>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ornithopter {

class JsonError : public std::runtime_error {
 public:
  explicit JsonError(const std::string& message) : std::runtime_error(message) {}
};

class Json {
 public:
  enum class Type { kNull, kBool, kNumber, kString, kArray, kObject };
  using Array = std::vector<Json>;
  using Member = std::pair<std::string, Json>;
  using Object = std::vector<Member>;

  Json() = default;
  Json(std::nullptr_t) {}
  Json(bool value) : type_(Type::kBool), bool_(value) {}
  Json(int value) : type_(Type::kNumber), number_(static_cast<double>(value)) {}
  Json(long value) : type_(Type::kNumber), number_(static_cast<double>(value)) {}
  Json(double value) : type_(Type::kNumber), number_(value) {}
  Json(const char* value) : type_(Type::kString), string_(value) {}
  Json(std::string value) : type_(Type::kString), string_(std::move(value)) {}

  static Json array() {
    Json value;
    value.type_ = Type::kArray;
    return value;
  }
  static Json object() {
    Json value;
    value.type_ = Type::kObject;
    return value;
  }
  static Json array(std::initializer_list<double> numbers) {
    Json value = array();
    for (double number : numbers) {
      value.push(Json(number));
    }
    return value;
  }

  Type type() const { return type_; }
  bool isNull() const { return type_ == Type::kNull; }
  bool isBool() const { return type_ == Type::kBool; }
  bool isNumber() const { return type_ == Type::kNumber; }
  bool isString() const { return type_ == Type::kString; }
  bool isArray() const { return type_ == Type::kArray; }
  bool isObject() const { return type_ == Type::kObject; }

  bool asBool() const;
  double asNumber() const;
  int asInt() const;
  const std::string& asString() const;
  const Array& items() const;
  Array& items();
  const Object& members() const;
  Object& members();

  /// Array access.
  std::size_t size() const;
  const Json& operator[](std::size_t index) const;
  Json& operator[](std::size_t index);
  void push(Json value);

  /// Object access.  `at` throws when the key is missing; `find` returns nullptr.
  bool has(const std::string& key) const { return find(key) != nullptr; }
  const Json* find(const std::string& key) const;
  Json* find(const std::string& key);
  const Json& at(const std::string& key) const;
  /// Inserts the key (null value) when it is missing.
  Json& operator[](const std::string& key);
  void set(const std::string& key, Json value);
  bool erase(const std::string& key);

  /// Typed reads with a default for a missing key (a present key of the wrong type throws).
  double number(const std::string& key, double fallback) const;
  int integer(const std::string& key, int fallback) const;
  bool boolean(const std::string& key, bool fallback) const;
  std::string text(const std::string& key, const std::string& fallback) const;

  /// Pretty-printed text.  `indent` < 0 writes everything on one line.
  std::string dump(int indent = 2) const;

  /// Parses text; throws JsonError with line and column on a syntax error.
  static Json parse(const std::string& text);
  static Json load(const std::string& path);
  void save(const std::string& path, int indent = 2) const;

  /// Sets the value at a dotted path ("drive.motor.supply_voltage"), creating objects on the way.
  /// Array elements are addressed by index ("surfaces.0.strips") or, for arrays of objects, by the
  /// value of their "name" member ("surfaces.left_wing.strips").  `value_text` is parsed as JSON;
  /// when that fails it is taken as a string.
  void setPath(const std::string& path, const std::string& value_text);
  /// The value at a dotted path, or nullptr.
  const Json* findPath(const std::string& path) const;

  bool operator==(const Json& other) const;
  bool operator!=(const Json& other) const { return !(*this == other); }

 private:
  void write(std::string& out, int indent, int depth) const;

  Type type_{Type::kNull};
  bool bool_{false};
  double number_{0.0};
  std::string string_;
  Array array_;
  Object object_;
};

const char* jsonTypeName(Json::Type type);

}  // namespace ornithopter
