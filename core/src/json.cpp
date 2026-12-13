#include "ornithopter/json.hpp"

#include <charconv>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <locale>
#include <sstream>

namespace ornithopter {

const char* jsonTypeName(Json::Type type) {
  switch (type) {
    case Json::Type::kNull:
      return "null";
    case Json::Type::kBool:
      return "boolean";
    case Json::Type::kNumber:
      return "number";
    case Json::Type::kString:
      return "string";
    case Json::Type::kArray:
      return "array";
    case Json::Type::kObject:
      return "object";
  }
  return "?";
}

namespace {

[[noreturn]] void typeError(const char* wanted, Json::Type got) {
  throw JsonError(std::string("JSON: expected ") + wanted + ", found " + jsonTypeName(got));
}

class Parser {
 public:
  explicit Parser(const std::string& text) : text_(text) {}

  Json parseDocument() {
    skipSpace();
    Json value = parseValue();
    skipSpace();
    if (position_ != text_.size()) {
      fail("unexpected text after the value");
    }
    return value;
  }

 private:
  [[noreturn]] void fail(const std::string& message) const {
    int line = 1;
    int column = 1;
    for (std::size_t index = 0; index < position_ && index < text_.size(); ++index) {
      if (text_[index] == '\n') {
        ++line;
        column = 1;
      } else {
        ++column;
      }
    }
    throw JsonError("JSON syntax error at line " + std::to_string(line) + ", column " + std::to_string(column) +
                    ": " + message);
  }

  bool atEnd() const { return position_ >= text_.size(); }
  char peek() const { return atEnd() ? '\0' : text_[position_]; }

  void skipSpace() {
    while (!atEnd()) {
      const char c = text_[position_];
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
        ++position_;
      } else if (c == '/' && position_ + 1 < text_.size() && text_[position_ + 1] == '/') {
        while (!atEnd() && text_[position_] != '\n') {
          ++position_;
        }
      } else if (c == '/' && position_ + 1 < text_.size() && text_[position_ + 1] == '*') {
        const std::size_t end = text_.find("*/", position_ + 2);
        if (end == std::string::npos) {
          fail("unterminated comment");
        }
        position_ = end + 2;
      } else {
        break;
      }
    }
  }

  void expect(char c) {
    if (peek() != c) {
      fail(std::string("expected '") + c + "'");
    }
    ++position_;
  }

  Json parseValue() {
    const char c = peek();
    if (c == '{') {
      return parseObject();
    }
    if (c == '[') {
      return parseArray();
    }
    if (c == '"') {
      return Json(parseString());
    }
    if (c == 't' || c == 'f' || c == 'n') {
      return parseWord();
    }
    if (c == '-' || c == '+' || (c >= '0' && c <= '9') || c == '.') {
      return Json(parseNumber());
    }
    fail(atEnd() ? "unexpected end of text" : std::string("unexpected character '") + c + "'");
  }

  Json parseWord() {
    const auto starts = [&](const char* word) { return text_.compare(position_, std::char_traits<char>::length(word), word) == 0; };
    if (starts("true")) {
      position_ += 4;
      return Json(true);
    }
    if (starts("false")) {
      position_ += 5;
      return Json(false);
    }
    if (starts("null")) {
      position_ += 4;
      return Json();
    }
    fail("unknown word");
  }

  double parseNumber() {
    const std::size_t start = position_;
    if (peek() == '-' || peek() == '+') {
      ++position_;
    }
    while (!atEnd()) {
      const char c = text_[position_];
      if ((c >= '0' && c <= '9') || c == '.' || c == 'e' || c == 'E' || c == '-' || c == '+') {
        ++position_;
      } else {
        break;
      }
    }
    const std::string token = text_.substr(start, position_ - start);
    std::istringstream stream(token);
    stream.imbue(std::locale::classic());
    double value = 0.0;
    stream >> value;
    if (stream.fail() || !stream.eof()) {
      position_ = start;
      fail("bad number '" + token + "'");
    }
    return value;
  }

  static void appendUtf8(std::string& out, unsigned code) {
    if (code < 0x80) {
      out.push_back(static_cast<char>(code));
    } else if (code < 0x800) {
      out.push_back(static_cast<char>(0xC0 | (code >> 6)));
      out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
    } else if (code < 0x10000) {
      out.push_back(static_cast<char>(0xE0 | (code >> 12)));
      out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
    } else {
      out.push_back(static_cast<char>(0xF0 | (code >> 18)));
      out.push_back(static_cast<char>(0x80 | ((code >> 12) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
      out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
    }
  }

  unsigned parseHex4() {
    if (position_ + 4 > text_.size()) {
      fail("short \\u escape");
    }
    unsigned code = 0;
    for (int k = 0; k < 4; ++k) {
      const char c = text_[position_++];
      code <<= 4;
      if (c >= '0' && c <= '9') {
        code |= static_cast<unsigned>(c - '0');
      } else if (c >= 'a' && c <= 'f') {
        code |= static_cast<unsigned>(c - 'a' + 10);
      } else if (c >= 'A' && c <= 'F') {
        code |= static_cast<unsigned>(c - 'A' + 10);
      } else {
        fail("bad \\u escape");
      }
    }
    return code;
  }

  std::string parseString() {
    expect('"');
    std::string out;
    while (true) {
      if (atEnd()) {
        fail("unterminated string");
      }
      const char c = text_[position_++];
      if (c == '"') {
        break;
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (atEnd()) {
        fail("unterminated escape");
      }
      const char e = text_[position_++];
      switch (e) {
        case '"':
          out.push_back('"');
          break;
        case '\\':
          out.push_back('\\');
          break;
        case '/':
          out.push_back('/');
          break;
        case 'b':
          out.push_back('\b');
          break;
        case 'f':
          out.push_back('\f');
          break;
        case 'n':
          out.push_back('\n');
          break;
        case 'r':
          out.push_back('\r');
          break;
        case 't':
          out.push_back('\t');
          break;
        case 'u': {
          unsigned code = parseHex4();
          if (code >= 0xD800 && code <= 0xDBFF && position_ + 6 <= text_.size() && text_[position_] == '\\' &&
              text_[position_ + 1] == 'u') {
            position_ += 2;
            const unsigned low = parseHex4();
            code = 0x10000 + ((code - 0xD800) << 10) + (low - 0xDC00);
          }
          appendUtf8(out, code);
          break;
        }
        default:
          fail("bad escape");
      }
    }
    return out;
  }

  Json parseArray() {
    expect('[');
    Json value = Json::array();
    skipSpace();
    if (peek() == ']') {
      ++position_;
      return value;
    }
    while (true) {
      skipSpace();
      value.push(parseValue());
      skipSpace();
      if (peek() == ',') {
        ++position_;
        skipSpace();
        if (peek() == ']') {  // trailing comma
          ++position_;
          return value;
        }
        continue;
      }
      expect(']');
      return value;
    }
  }

  Json parseObject() {
    expect('{');
    Json value = Json::object();
    skipSpace();
    if (peek() == '}') {
      ++position_;
      return value;
    }
    while (true) {
      skipSpace();
      if (peek() != '"') {
        fail("expected a key in double quotes");
      }
      std::string key = parseString();
      skipSpace();
      expect(':');
      skipSpace();
      if (value.has(key)) {
        fail("key \"" + key + "\" appears twice");
      }
      value.set(key, parseValue());
      skipSpace();
      if (peek() == ',') {
        ++position_;
        skipSpace();
        if (peek() == '}') {  // trailing comma
          ++position_;
          return value;
        }
        continue;
      }
      expect('}');
      return value;
    }
  }

  const std::string& text_;
  std::size_t position_{0};
};

void writeString(std::string& out, const std::string& text) {
  out.push_back('"');
  for (const char c : text) {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buffer[8];
          std::snprintf(buffer, sizeof(buffer), "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
          out += buffer;
        } else {
          out.push_back(c);
        }
    }
  }
  out.push_back('"');
}

std::string formatNumber(double value) {
  if (!std::isfinite(value)) {
    return "null";  // JSON has no inf/nan
  }
  if (value == std::floor(value) && std::fabs(value) < 1e15) {
    std::ostringstream stream;
    stream.imbue(std::locale::classic());
    stream << static_cast<long long>(value);
    return stream.str();
  }
  // Shortest text that reads back as exactly the same double.
  char buffer[64];
  const std::to_chars_result result = std::to_chars(buffer, buffer + sizeof(buffer), value);
  return std::string(buffer, result.ptr);
}

bool isSimple(const Json& value) {
  if (value.isArray()) {
    for (const Json& item : value.items()) {
      if (item.isArray() || item.isObject()) {
        return false;
      }
    }
    return value.size() <= 12;
  }
  return !value.isObject();
}

}  // namespace

bool Json::asBool() const {
  if (type_ != Type::kBool) {
    typeError("a boolean", type_);
  }
  return bool_;
}

double Json::asNumber() const {
  if (type_ != Type::kNumber) {
    typeError("a number", type_);
  }
  return number_;
}

int Json::asInt() const {
  const double value = asNumber();
  if (value != std::floor(value)) {
    throw JsonError("JSON: expected a whole number, found " + formatNumber(value));
  }
  return static_cast<int>(value);
}

const std::string& Json::asString() const {
  if (type_ != Type::kString) {
    typeError("a string", type_);
  }
  return string_;
}

const Json::Array& Json::items() const {
  if (type_ != Type::kArray) {
    typeError("an array", type_);
  }
  return array_;
}

Json::Array& Json::items() {
  if (type_ != Type::kArray) {
    typeError("an array", type_);
  }
  return array_;
}

const Json::Object& Json::members() const {
  if (type_ != Type::kObject) {
    typeError("an object", type_);
  }
  return object_;
}

Json::Object& Json::members() {
  if (type_ != Type::kObject) {
    typeError("an object", type_);
  }
  return object_;
}

std::size_t Json::size() const {
  if (type_ == Type::kArray) {
    return array_.size();
  }
  if (type_ == Type::kObject) {
    return object_.size();
  }
  return 0;
}

const Json& Json::operator[](std::size_t index) const {
  const Array& values = items();
  if (index >= values.size()) {
    throw JsonError("JSON: index " + std::to_string(index) + " out of range");
  }
  return values[index];
}

Json& Json::operator[](std::size_t index) {
  Array& values = items();
  if (index >= values.size()) {
    throw JsonError("JSON: index " + std::to_string(index) + " out of range");
  }
  return values[index];
}

void Json::push(Json value) {
  if (type_ == Type::kNull) {
    type_ = Type::kArray;
  }
  items().push_back(std::move(value));
}

const Json* Json::find(const std::string& key) const {
  if (type_ != Type::kObject) {
    return nullptr;
  }
  for (const Member& member : object_) {
    if (member.first == key) {
      return &member.second;
    }
  }
  return nullptr;
}

Json* Json::find(const std::string& key) {
  if (type_ != Type::kObject) {
    return nullptr;
  }
  for (Member& member : object_) {
    if (member.first == key) {
      return &member.second;
    }
  }
  return nullptr;
}

const Json& Json::at(const std::string& key) const {
  const Json* value = find(key);
  if (value == nullptr) {
    throw JsonError("JSON: missing key \"" + key + "\"");
  }
  return *value;
}

Json& Json::operator[](const std::string& key) {
  if (type_ == Type::kNull) {
    type_ = Type::kObject;
  }
  Json* value = find(key);
  if (value != nullptr) {
    return *value;
  }
  members().emplace_back(key, Json());
  return object_.back().second;
}

void Json::set(const std::string& key, Json value) { (*this)[key] = std::move(value); }

bool Json::erase(const std::string& key) {
  if (type_ != Type::kObject) {
    return false;
  }
  for (auto it = object_.begin(); it != object_.end(); ++it) {
    if (it->first == key) {
      object_.erase(it);
      return true;
    }
  }
  return false;
}

double Json::number(const std::string& key, double fallback) const {
  const Json* value = find(key);
  if (value == nullptr || value->isNull()) {
    return fallback;
  }
  try {
    return value->asNumber();
  } catch (const JsonError& error) {
    throw JsonError("\"" + key + "\": " + error.what());
  }
}

int Json::integer(const std::string& key, int fallback) const {
  const Json* value = find(key);
  if (value == nullptr || value->isNull()) {
    return fallback;
  }
  try {
    return value->asInt();
  } catch (const JsonError& error) {
    throw JsonError("\"" + key + "\": " + error.what());
  }
}

bool Json::boolean(const std::string& key, bool fallback) const {
  const Json* value = find(key);
  if (value == nullptr || value->isNull()) {
    return fallback;
  }
  try {
    return value->asBool();
  } catch (const JsonError& error) {
    throw JsonError("\"" + key + "\": " + error.what());
  }
}

std::string Json::text(const std::string& key, const std::string& fallback) const {
  const Json* value = find(key);
  if (value == nullptr || value->isNull()) {
    return fallback;
  }
  try {
    return value->asString();
  } catch (const JsonError& error) {
    throw JsonError("\"" + key + "\": " + error.what());
  }
}

void Json::write(std::string& out, int indent, int depth) const {
  const auto newline = [&](int level) {
    if (indent >= 0) {
      out.push_back('\n');
      out.append(static_cast<std::size_t>(indent * level), ' ');
    }
  };
  switch (type_) {
    case Type::kNull:
      out += "null";
      return;
    case Type::kBool:
      out += bool_ ? "true" : "false";
      return;
    case Type::kNumber:
      out += formatNumber(number_);
      return;
    case Type::kString:
      writeString(out, string_);
      return;
    case Type::kArray: {
      if (array_.empty()) {
        out += "[]";
        return;
      }
      const bool inline_array = indent < 0 || isSimple(*this);
      out.push_back('[');
      for (std::size_t index = 0; index < array_.size(); ++index) {
        if (index > 0) {
          out.push_back(',');
          if (inline_array && indent >= 0) {
            out.push_back(' ');
          }
        }
        if (!inline_array) {
          newline(depth + 1);
        }
        array_[index].write(out, indent, depth + 1);
      }
      if (!inline_array) {
        newline(depth);
      }
      out.push_back(']');
      return;
    }
    case Type::kObject: {
      if (object_.empty()) {
        out += "{}";
        return;
      }
      out.push_back('{');
      for (std::size_t index = 0; index < object_.size(); ++index) {
        if (index > 0) {
          out.push_back(',');
        }
        newline(depth + 1);
        writeString(out, object_[index].first);
        out += indent >= 0 ? ": " : ":";
        object_[index].second.write(out, indent, depth + 1);
      }
      newline(depth);
      out.push_back('}');
      return;
    }
  }
}

std::string Json::dump(int indent) const {
  std::string out;
  write(out, indent, 0);
  return out;
}

Json Json::parse(const std::string& text) { return Parser(text).parseDocument(); }

Json Json::load(const std::string& path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream) {
    throw JsonError("cannot open " + path);
  }
  std::ostringstream content;
  content << stream.rdbuf();
  std::string text = content.str();
  if (text.size() >= 3 && static_cast<unsigned char>(text[0]) == 0xEF && static_cast<unsigned char>(text[1]) == 0xBB &&
      static_cast<unsigned char>(text[2]) == 0xBF) {
    text.erase(0, 3);  // UTF-8 byte-order mark (Windows editors)
  }
  try {
    return parse(text);
  } catch (const JsonError& error) {
    throw JsonError(path + ": " + error.what());
  }
}

void Json::save(const std::string& path, int indent) const {
  std::ofstream stream(path, std::ios::binary | std::ios::trunc);
  if (!stream) {
    throw JsonError("cannot write " + path);
  }
  stream << dump(indent) << "\n";
}

namespace {

std::vector<std::string> splitPath(const std::string& path) {
  std::vector<std::string> parts;
  std::string current;
  for (const char c : path) {
    if (c == '.') {
      parts.push_back(current);
      current.clear();
    } else {
      current.push_back(c);
    }
  }
  parts.push_back(current);
  return parts;
}

bool isIndex(const std::string& part) {
  if (part.empty()) {
    return false;
  }
  for (const char c : part) {
    if (c < '0' || c > '9') {
      return false;
    }
  }
  return true;
}

}  // namespace

const Json* Json::findPath(const std::string& path) const {
  const Json* node = this;
  for (const std::string& part : splitPath(path)) {
    if (node->isArray()) {
      const Json* next = nullptr;
      if (isIndex(part)) {
        const std::size_t index = static_cast<std::size_t>(std::stoul(part));
        if (index < node->size()) {
          next = &(*node)[index];
        }
      } else {
        for (const Json& item : node->items()) {
          const Json* name = item.find("name");
          if (name != nullptr && name->isString() && name->asString() == part) {
            next = &item;
            break;
          }
        }
      }
      node = next;
    } else {
      node = node->find(part);
    }
    if (node == nullptr) {
      return nullptr;
    }
  }
  return node;
}

void Json::setPath(const std::string& path, const std::string& value_text) {
  Json value;
  try {
    value = parse(value_text);
  } catch (const JsonError&) {
    value = Json(value_text);
  }
  Json* node = this;
  const std::vector<std::string> parts = splitPath(path);
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const std::string& part = parts[k];
    const bool last = k + 1 == parts.size();
    Json* next = nullptr;
    if (node->isArray()) {
      if (isIndex(part)) {
        const std::size_t index = static_cast<std::size_t>(std::stoul(part));
        if (index >= node->size()) {
          throw JsonError("path " + path + ": index " + part + " out of range");
        }
        next = &(*node)[index];
      } else {
        for (Json& item : node->items()) {
          const Json* name = item.find("name");
          if (name != nullptr && name->isString() && name->asString() == part) {
            next = &item;
            break;
          }
        }
        if (next == nullptr) {
          throw JsonError("path " + path + ": no element named \"" + part + "\"");
        }
      }
    } else {
      if (!node->isObject() && !node->isNull()) {
        throw JsonError("path " + path + ": \"" + part + "\" is inside a " + jsonTypeName(node->type()));
      }
      next = &(*node)[part];
    }
    if (last) {
      *next = value;
      return;
    }
    node = next;
  }
}

bool Json::operator==(const Json& other) const {
  if (type_ != other.type_) {
    return false;
  }
  switch (type_) {
    case Type::kNull:
      return true;
    case Type::kBool:
      return bool_ == other.bool_;
    case Type::kNumber:
      return number_ == other.number_;
    case Type::kString:
      return string_ == other.string_;
    case Type::kArray:
      return array_ == other.array_;
    case Type::kObject:
      if (object_.size() != other.object_.size()) {
        return false;
      }
      for (const Member& member : object_) {
        const Json* value = other.find(member.first);
        if (value == nullptr || *value != member.second) {
          return false;
        }
      }
      return true;
  }
  return false;
}

}  // namespace ornithopter
