#include "test_framework.h"
#include "../Scenario.h"

#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

namespace {

// Writes a scenario file to a scratch path and returns it.  Tests that parse a file need a file.
std::string writeScenario(const std::string& stem, const std::string& body) {
    std::string path = "/tmp/rrt_test_" + stem + ".yml";
    std::ofstream out(path.c_str());
    out << body;
    out.close();
    return path;
}

const char* GOOD =
    "# a comment, ignored\n"
    "name: toy\n"
    "statespace: 2d\n"
    "map: walls.png\n"
    "\n"
    "start:\n"
    "  x: 10\n"
    "  y: 20.5\n"
    "goal:\n"
    "  x: -3\n"
    "  y: 4\n"
    "\n"
    "engine:\n"
    "  samples: 5001           # trailing comment\n"
    "  allow_costly_nodes: true\n"
    "  label: \"quoted # not a comment\"\n";

}

TEST(scenario, reads_name_statespace_and_map) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("good", GOOD), &error));
    CHECK_EQ(error, std::string(""));
    CHECK_EQ(scenario.name, std::string("toy"));
    CHECK_EQ(scenario.statespace, std::string("2d"));
}

TEST(scenario, resolves_the_map_next_to_the_scenario_file) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("good2", GOOD), &error));
    // The map is named relative to the .yml, which is the whole point of putting them together.
    CHECK_EQ(scenario.map, std::string("/tmp/walls.png"));
}

TEST(scenario, nested_keys_are_addressed_by_dotted_path) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("nested", GOOD), &error));
    CHECK_NEAR(scenario.number("start.x", -1), 10.0, 1e-9);
    CHECK_NEAR(scenario.number("start.y", -1), 20.5, 1e-9);
    CHECK_NEAR(scenario.number("goal.x", 0), -3.0, 1e-9);
    CHECK_NEAR(scenario.number("engine.samples", 0), 5001.0, 1e-9);
}

TEST(scenario, missing_keys_fall_back) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("fallback", GOOD), &error));
    CHECK_NEAR(scenario.number("engine.goal_bias_pct", 7.5), 7.5, 1e-9);
    CHECK_EQ(scenario.has("engine.goal_bias_pct"), false);
    CHECK_EQ(scenario.has("engine.samples"), true);
}

TEST(scenario, flags_and_quoted_strings) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("flags", GOOD), &error));
    CHECK_EQ(scenario.flag("engine.allow_costly_nodes", false), true);
    CHECK_EQ(scenario.flag("engine.absent", true), true);
    // A # inside quotes is content, not the start of a comment.
    CHECK_EQ(scenario.text("engine.label", ""), std::string("quoted # not a comment"));
}

TEST(scenario, reports_keys_nothing_asked_for) {
    Scenario scenario;
    std::string error = "";
    CHECK(scenario.load(writeScenario("unread", GOOD), &error));
    scenario.number("start.x", 0);
    scenario.number("start.y", 0);
    std::vector<std::string> unread = scenario.unreadKeys();
    // goal.x, goal.y, engine.samples, engine.allow_costly_nodes and engine.label are untouched;
    // name, statespace and map were read by load() itself.  A typo shows up here rather than
    // silently running with a default.
    bool saw_goal_x = false;
    bool saw_name = false;
    for (size_t i = 0; i < unread.size(); i++) {
        if (unread[i] == "goal.x") saw_goal_x = true;
        if (unread[i] == "name") saw_name = true;
    }
    CHECK_EQ(saw_goal_x, true);
    CHECK_EQ(saw_name, false);
}

TEST(scenario, rejects_an_indent_that_is_not_two_spaces) {
    Scenario scenario;
    std::string error = "";
    std::string path = writeScenario("badindent",
        "name: toy\nstatespace: 2d\nmap: m.png\nstart:\n   x: 1\n");
    CHECK_EQ(scenario.load(path, &error), false);
    CHECK(error.find(":5:") != std::string::npos);
}

TEST(scenario, rejects_an_indent_that_matches_no_section) {
    Scenario scenario;
    std::string error = "";
    std::string path = writeScenario("orphan",
        "name: toy\nstatespace: 2d\nmap: m.png\n    x: 1\n");
    CHECK_EQ(scenario.load(path, &error), false);
}

TEST(scenario, rejects_a_key_set_twice) {
    Scenario scenario;
    std::string error = "";
    std::string path = writeScenario("dupe",
        "name: toy\nstatespace: 2d\nmap: m.png\nengine:\n  samples: 1\n  samples: 2\n");
    CHECK_EQ(scenario.load(path, &error), false);
    CHECK(error.find("samples") != std::string::npos);
}

TEST(scenario, rejects_a_file_missing_the_required_fields) {
    Scenario scenario;
    std::string error = "";
    CHECK_EQ(scenario.load(writeScenario("bare", "name: toy\n"), &error), false);
    CHECK(error.find("statespace") != std::string::npos);
}

TEST(scenario, rejects_a_line_with_no_colon) {
    Scenario scenario;
    std::string error = "";
    std::string path = writeScenario("nocolon",
        "name: toy\nstatespace: 2d\nmap: m.png\nnonsense\n");
    CHECK_EQ(scenario.load(path, &error), false);
}

TEST(scenario, reports_a_missing_file_rather_than_crashing) {
    Scenario scenario;
    std::string error = "";
    CHECK_EQ(scenario.load("/tmp/definitely_not_here_12345.yml", &error), false);
    CHECK(error.find("cannot open") != std::string::npos);
}

TEST(scenario, discovers_the_shipped_scenarios) {
    // Run from the repository root, like the rest of the suite.
    std::vector<std::string> found = Scenario::discover("maps");
    CHECK(found.size() >= 7);

    bool saw_racer_short = false;
    for (size_t i = 0; i < found.size(); i++) {
        Scenario scenario;
        std::string error = "";
        CHECK_MSG(scenario.load(found[i], &error), found[i] + ": " + error);
        // Every shipped scenario must parse and name a state space the build knows.
        CHECK_MSG(!scenario.statespace.empty(), found[i] + " has no statespace");
        if (scenario.name == "racer_short") saw_racer_short = true;
    }
    CHECK_EQ(saw_racer_short, true);
}
