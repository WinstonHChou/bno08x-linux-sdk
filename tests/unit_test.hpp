/*
 * tests/unit_test.hpp - Minimal, dependency-free unit test harness.
 *
 * The SDK is deliberately free of external test dependencies so that `ctest`
 * works on a fresh Jetson image, in a cross-compilation container, and inside
 * a Yocto build where fetching GoogleTest would be an unnecessary burden.
 *
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Winston Chou
 */
#ifndef BNO08X_TESTS_UNIT_TEST_HPP
#define BNO08X_TESTS_UNIT_TEST_HPP

#include <cmath>
#include <cstddef>
#include <cstring>
#include <functional>
#include <iostream>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

namespace btest {

struct TestCase {
  std::string suite;
  std::string name;
  std::function<void()> body;
};

/// Registry of every TEST_CASE in the binary (function-local static: safe
/// across translation units and against the static-initialisation order bug).
inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> cases;
  return cases;
}

struct Registrar {
  Registrar(const char* suite, const char* name, std::function<void()> body) {
    registry().push_back(TestCase{suite, name, std::move(body)});
  }
};

/// Thrown by REQUIRE-style macros to abort a single test only.
struct FatalAssertion {
  std::string message;
};

struct AssertionFailure {
  std::string file;
  int line{0};
  std::string expression;
  std::string detail;
};

inline int& failureCount() {
  static int counter = 0;
  return counter;
}

inline void reportFailure(const AssertionFailure& f) {
  ++failureCount();
  std::cout << "    FAILED " << f.file << ':' << f.line << ": " << f.expression;
  if (!f.detail.empty()) {
    std::cout << "  [" << f.detail << "]";
  }
  std::cout << '\n';
}

/// Print a value if operator<< exists for it, otherwise a placeholder.  The
/// detection keeps CHECK_EQ usable with enums and other non-streamable types.
namespace detail {

template <typename T, typename = void>
struct is_streamable : std::false_type {};

template <typename T>
struct is_streamable<T, std::void_t<decltype(std::declval<std::ostream&>()
                                              << std::declval<const T&>())>> : std::true_type {};

template <typename T>
void printValue(std::ostream& os, const T& value) {
  if constexpr (is_streamable<T>::value) {
    os << value;
  } else {
    os << "<" << sizeof(T) << "-byte value>";
  }
}

}  // namespace detail

template <typename A, typename B>
std::string describeEquality(const A& a, const B& b) {
  std::ostringstream os;
  os << "lhs=";
  detail::printValue(os, a);
  os << " rhs=";
  detail::printValue(os, b);
  return os.str();
}

inline int runAll() {
  std::size_t passed = 0;
  std::size_t failed = 0;
  std::string current_suite;

  for (const auto& test : registry()) {
    if (test.suite != current_suite) {
      current_suite = test.suite;
      std::cout << "[suite] " << current_suite << '\n';
    }
    std::cout << "  - " << test.name << " ... " << std::flush;
    const int before = failureCount();
    bool fatal = false;
    try {
      test.body();
    } catch (const FatalAssertion& f) {
      std::cout << "\n      FATAL: " << f.message << '\n';
      fatal = true;
    } catch (const std::exception& ex) {
      std::cout << "\n      unexpected exception: " << ex.what() << '\n';
      fatal = true;
    } catch (...) {
      std::cout << "\n      unexpected unknown exception\n";
      fatal = true;
    }
    if (fatal || failureCount() != before) {
      ++failed;
    } else {
      std::cout << "ok\n";
      ++passed;
    }
  }

  std::cout << "\n" << passed << " passed, " << failed << " failed, total "
            << (passed + failed) << '\n';
  return failed == 0 ? 0 : 1;
}

}  // namespace btest

/* -------------------------------------------------------------------------- */
/*  Macros                                                                    */
/* -------------------------------------------------------------------------- */

#define BTEST_CONCAT_INNER(a, b) a##b
#define BTEST_CONCAT(a, b) BTEST_CONCAT_INNER(a, b)

#define TEST_CASE(suite_name, test_name)                                       \
  static void BTEST_CONCAT(btest_fn_, __LINE__)();                             \
  static ::btest::Registrar BTEST_CONCAT(btest_reg_, __LINE__)(                \
      suite_name, test_name, &BTEST_CONCAT(btest_fn_, __LINE__));              \
  static void BTEST_CONCAT(btest_fn_, __LINE__)()

#define BTEST_FAIL(expr_text, detail_text)                                     \
  do {                                                                        \
    ::btest::AssertionFailure btest_failure_;                                  \
    btest_failure_.file = __FILE__;                                            \
    btest_failure_.line = __LINE__;                                            \
    btest_failure_.expression = (expr_text);                                   \
    btest_failure_.detail = (detail_text);                                     \
    ::btest::reportFailure(btest_failure_);                                    \
  } while (0)

#define CHECK(cond)                                                            \
  do {                                                                         \
    if (!(cond)) BTEST_FAIL(#cond, "");                                        \
  } while (0)

#define CHECK_MSG(cond, msg)                                                   \
  do {                                                                        \
    if (!(cond)) BTEST_FAIL(#cond, (msg));                                     \
  } while (0)

#define CHECK_EQ(lhs, rhs)                                                     \
  do {                                                                        \
    if (!((lhs) == (rhs))) BTEST_FAIL(#lhs " == " #rhs,                        \
                                      ::btest::describeEquality((lhs), (rhs))); \
  } while (0)

#define CHECK_NE(lhs, rhs)                                                     \
  do {                                                                        \
    if (!((lhs) != (rhs))) BTEST_FAIL(#lhs " != " #rhs,                        \
                                      ::btest::describeEquality((lhs), (rhs))); \
  } while (0)

#define CHECK_NEAR(lhs, rhs, tol)                                              \
  do {                                                                        \
    const double _l = static_cast<double>(lhs);                                \
    const double _r = static_cast<double>(rhs);                                \
    if (!(std::abs(_l - _r) <= static_cast<double>(tol))) {                    \
      BTEST_FAIL(#lhs " ~= " #rhs, ::btest::describeEquality(_l, _r));         \
    }                                                                         \
  } while (0)

#define REQUIRE(cond)                                                          \
  do {                                                                        \
    if (!(cond)) {                                                            \
      BTEST_FAIL(#cond, "required condition failed");                         \
      throw ::btest::FatalAssertion{std::string(__FILE__) + ":" +             \
                                    std::to_string(__LINE__) + ": " + #cond}; \
    }                                                                         \
  } while (0)

#define CHECK_TRUE(...) CHECK(__VA_ARGS__)
#define CHECK_FALSE(...) CHECK(!(__VA_ARGS__))

#define CHECK_THROWS_AS(expression, exception_type)                            \
  do {                                                                        \
    bool _caught = false;                                                      \
    try {                                                                      \
      (void)(expression);                                                      \
    } catch (const exception_type&) {                                          \
      _caught = true;                                                          \
    } catch (...) {                                                            \
      BTEST_FAIL(#expression " threw the wrong type", #exception_type);        \
      _caught = true; /* reported, do not re-enter */                          \
    }                                                                          \
    if (!_caught) BTEST_FAIL(#expression " did not throw", #exception_type);   \
  } while (0)

#define CHECK_NO_THROW(expression)                                             \
  do {                                                                        \
    try {                                                                      \
      (void)(expression);                                                      \
    } catch (const std::exception& ex) {                                       \
      BTEST_FAIL(#expression " threw", ex.what());                             \
    } catch (...) {                                                            \
      BTEST_FAIL(#expression " threw an unknown exception", "");               \
    }                                                                         \
  } while (0)

#endif  // BNO08X_TESTS_UNIT_TEST_HPP
