#include "test_framework.h"

#include <cstring>
#include <iostream>

namespace {
    const char* current_suite = "";
    const char* current_name = "";
    int current_failures = 0;
    int total_failures = 0;
}

std::vector<TestCase>& test_registry() {
    // Function-local static so registration order across translation units is irrelevant.
    static std::vector<TestCase> registry;
    return registry;
}

void test_set_current(const char* suite, const char* name) {
    current_suite = suite;
    current_name = name;
    current_failures = 0;
}

void test_report_failure(const std::string& detail) {
    current_failures++;
    total_failures++;
    std::cout << "    " << detail << std::endl;
}

int test_run_all(int argc, char** argv) {
    const char* filter = (argc > 1) ? argv[1] : nullptr;
    if (filter != nullptr) {
        std::cout << "filter: " << filter << std::endl;
    }

    int run = 0;
    int failed_tests = 0;
    std::string last_suite;

    for (const TestCase& test : test_registry()) {
        bool selected = (filter == nullptr) || strstr(test.suite, filter) != nullptr ||
                        strstr(test.name, filter) != nullptr;
        if (selected) {
            if (last_suite != test.suite) {
                std::cout << "[" << test.suite << "]" << std::endl;
                last_suite = test.suite;
            }
            test_set_current(test.suite, test.name);
            test.fn();
            run++;
            if (current_failures > 0) {
                failed_tests++;
                std::cout << "  FAIL  " << test.name << " (" << current_failures
                          << " check" << (current_failures == 1 ? "" : "s") << ")" << std::endl;
            }
            else {
                std::cout << "  ok    " << test.name << std::endl;
            }
        }
    }

    std::cout << std::endl;
    if (failed_tests > 0) {
        std::cout << "FAIL: " << failed_tests << " of " << run << " tests failed ("
                  << total_failures << " checks)" << std::endl;
    }
    else {
        std::cout << "PASS: " << run << " tests" << std::endl;
    }
    return failed_tests > 0 ? 1 : 0;
}

int main(int argc, char** argv) {
    return test_run_all(argc, argv);
}
