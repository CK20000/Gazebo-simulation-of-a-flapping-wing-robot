// A very small unit-test harness (no external dependency, so the tests build anywhere the
// library builds: Windows/MinGW, Linux, inside a catkin or colcon workspace).
//
//   TEST_CASE(suite, name) { CHECK(x > 0); CHECK_NEAR(a, b, 1e-6); REQUIRE(pointer != nullptr); }
//
// The test executable runs every suite, or only the suites named on the command line, and
// returns a non-zero exit code when a check failed.
#pragma once

#include <cmath>
#include <exception>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace mini_test {

struct TestCase {
  std::string suite;
  std::string name;
  std::function<void()> body;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> cases;
  return cases;
}

struct Registrar {
  Registrar(const char* suite, const char* name, std::function<void()> body) {
    registry().push_back(TestCase{suite, name, std::move(body)});
  }
};

struct Counters {
  long checks{0};
  long failed_checks{0};
};

inline Counters& counters() {
  static Counters instance;
  return instance;
}

/// Thrown by REQUIRE to abandon the current test case.
struct RequirementFailed : std::exception {
  const char* what() const noexcept override { return "requirement failed"; }
};

inline void recordCheck(bool passed, const char* file, int line, const std::string& text) {
  ++counters().checks;
  if (!passed) {
    ++counters().failed_checks;
    std::cout << "    FAILED " << file << ":" << line << "  " << text << "\n";
  }
}

inline std::string describeNear(const char* a_text, const char* b_text, double a, double b, double tolerance) {
  std::ostringstream stream;
  stream.precision(10);
  stream << "CHECK_NEAR(" << a_text << ", " << b_text << "): " << a << " vs " << b << "  (|difference| "
         << std::fabs(a - b) << " > tolerance " << tolerance << ")";
  return stream.str();
}

inline std::string describeValue(const char* text, double value) {
  std::ostringstream stream;
  stream.precision(10);
  stream << text << "  [value " << value << "]";
  return stream.str();
}

inline int runAll(int argc, char** argv) {
  std::vector<std::string> wanted;
  bool list_only = false;
  for (int index = 1; index < argc; ++index) {
    const std::string argument = argv[index];
    if (argument == "--list") {
      list_only = true;
    } else {
      wanted.push_back(argument);
    }
  }
  if (list_only) {
    std::string previous;
    for (const TestCase& test : registry()) {
      if (test.suite != previous) {
        std::cout << test.suite << "\n";
        previous = test.suite;
      }
    }
    return 0;
  }

  int run = 0;
  int failed = 0;
  for (const TestCase& test : registry()) {
    bool selected = wanted.empty();
    for (const std::string& suite : wanted) {
      selected = selected || suite == test.suite;
    }
    if (!selected) {
      continue;
    }
    ++run;
    const long failures_before = counters().failed_checks;
    std::cout << "[ RUN  ] " << test.suite << "." << test.name << "\n";
    try {
      test.body();
    } catch (const RequirementFailed&) {
      // already recorded
    } catch (const std::exception& error) {
      recordCheck(false, "(exception)", 0, std::string("unexpected exception: ") + error.what());
    } catch (...) {
      recordCheck(false, "(exception)", 0, "unexpected exception of unknown type");
    }
    if (counters().failed_checks == failures_before) {
      std::cout << "[  OK  ] " << test.suite << "." << test.name << "\n";
    } else {
      ++failed;
      std::cout << "[ FAIL ] " << test.suite << "." << test.name << "\n";
    }
  }
  std::cout << "SUMMARY tests=" << run << " failed=" << failed << " checks=" << counters().checks
            << " failed_checks=" << counters().failed_checks << "\n";
  if (run == 0) {
    std::cout << "no test matched the requested suites\n";
    return 2;
  }
  return failed == 0 ? 0 : 1;
}

}  // namespace mini_test

#define TEST_CASE(suite, name)                                                                        \
  static void mini_test_body_##suite##_##name();                                                      \
  static const ::mini_test::Registrar mini_test_registrar_##suite##_##name(#suite, #name,             \
                                                                           mini_test_body_##suite##_##name); \
  static void mini_test_body_##suite##_##name()

#define CHECK(condition) ::mini_test::recordCheck(static_cast<bool>(condition), __FILE__, __LINE__, "CHECK(" #condition ")")

#define CHECK_NEAR(a, b, tolerance)                                                                   \
  do {                                                                                                \
    const double mini_test_a = static_cast<double>(a);                                                \
    const double mini_test_b = static_cast<double>(b);                                                \
    const double mini_test_tolerance = static_cast<double>(tolerance);                                \
    ::mini_test::recordCheck(std::fabs(mini_test_a - mini_test_b) <= mini_test_tolerance, __FILE__, __LINE__, \
                             ::mini_test::describeNear(#a, #b, mini_test_a, mini_test_b, mini_test_tolerance)); \
  } while (false)

/// Like CHECK, and prints `value` when the check fails (for range checks on computed numbers).
#define CHECK_VALUE(condition, value)                                                                 \
  ::mini_test::recordCheck(static_cast<bool>(condition), __FILE__, __LINE__,                          \
                           ::mini_test::describeValue("CHECK(" #condition ")", static_cast<double>(value)))

#define REQUIRE(condition)                                                                            \
  do {                                                                                                \
    const bool mini_test_passed = static_cast<bool>(condition);                                       \
    ::mini_test::recordCheck(mini_test_passed, __FILE__, __LINE__, "REQUIRE(" #condition ")");        \
    if (!mini_test_passed) {                                                                          \
      throw ::mini_test::RequirementFailed();                                                         \
    }                                                                                                 \
  } while (false)

#define CHECK_THROWS(expression)                                                                      \
  do {                                                                                                \
    bool mini_test_threw = false;                                                                     \
    try {                                                                                             \
      (void)(expression);                                                                             \
    } catch (...) {                                                                                   \
      mini_test_threw = true;                                                                         \
    }                                                                                                 \
    ::mini_test::recordCheck(mini_test_threw, __FILE__, __LINE__, "CHECK_THROWS(" #expression ")");   \
  } while (false)
