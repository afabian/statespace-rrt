#ifndef TEST_FRAMEWORK_H
#define TEST_FRAMEWORK_H

#include <cmath>
#include <string>
#include <type_traits>
#include <vector>

// Deliberately tiny: this project has no CI and no package manager, so the test harness has to
// be something that never needs maintaining.  Tests self-register, so adding one means writing a
// TEST() block and nothing else.
//
// Checks record a failure and keep going rather than aborting, so one broken expectation does
// not hide the rest of a suite.  Where a later check would be meaningless after an earlier
// failure, guard it with an if rather than returning early.

struct TestCase {
    const char* suite;
    const char* name;
    void (*fn)();
};

std::vector<TestCase>& test_registry();
void test_report_failure(const std::string& detail);
void test_set_current(const char* suite, const char* name);
int test_run_all(int argc, char** argv);

#define TEST(suite_name, test_name)                                                              \
    static void test_fn_##suite_name##_##test_name();                                            \
    namespace {                                                                                  \
        const bool test_reg_##suite_name##_##test_name = (                                       \
            test_registry().push_back(                                                           \
                TestCase{#suite_name, #test_name, &test_fn_##suite_name##_##test_name}), true);  \
    }                                                                                            \
    static void test_fn_##suite_name##_##test_name()

#define TEST_LOCATION (std::string(__FILE__) + ":" + std::to_string(__LINE__))

// CHECK_EQ reports the values it compared, which means turning them into text.  std::to_string
// covers the arithmetic types and nothing else, so a comparison of two strings would not compile
// without these.  Anything with no overload here reports as a placeholder rather than failing the
// build, because a test should be able to compare a type whose printing nobody has bothered with.
inline std::string test_to_text(const std::string& value) { return "\"" + value + "\""; }
inline std::string test_to_text(const char* value) {
    return std::string("\"") + (value == nullptr ? "(null)" : value) + "\"";
}
inline std::string test_to_text(bool value) { return value ? "true" : "false"; }
template <class T>
typename std::enable_if<std::is_arithmetic<T>::value, std::string>::type
test_to_text(T value) { return std::to_string(value); }
template <class T>
typename std::enable_if<!std::is_arithmetic<T>::value, std::string>::type
test_to_text(const T&) { return "<value>"; }

#define CHECK(cond)                                                                              \
    do {                                                                                         \
        if (!(cond)) {                                                                           \
            test_report_failure(TEST_LOCATION + ": CHECK(" #cond ") failed");                    \
        }                                                                                        \
    } while (0)

#define CHECK_MSG(cond, msg)                                                                     \
    do {                                                                                         \
        if (!(cond)) {                                                                           \
            test_report_failure(TEST_LOCATION + ": CHECK(" #cond ") failed: " + (msg));           \
        }                                                                                        \
    } while (0)

#define CHECK_EQ(actual, expected)                                                               \
    do {                                                                                         \
        auto actual_value = (actual);                                                            \
        auto expected_value = (expected);                                                        \
        if (!(actual_value == expected_value)) {                                                 \
            test_report_failure(TEST_LOCATION + ": " #actual " == " #expected " failed: got " +  \
                                test_to_text(actual_value) + ", expected " +                    \
                                test_to_text(expected_value));                                   \
        }                                                                                        \
    } while (0)

#define CHECK_NEAR(actual, expected, tolerance)                                                  \
    do {                                                                                         \
        double actual_value = (double)(actual);                                                  \
        double expected_value = (double)(expected);                                               \
        if (!(std::fabs(actual_value - expected_value) <= (double)(tolerance))) {                 \
            test_report_failure(TEST_LOCATION + ": " #actual " near " #expected " failed: got " + \
                                std::to_string(actual_value) + ", expected " +                   \
                                std::to_string(expected_value) + " +/- " +                       \
                                std::to_string((double)(tolerance)));                            \
        }                                                                                        \
    } while (0)

#endif
