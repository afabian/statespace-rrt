#ifndef RRT_SCENARIO_H
#define RRT_SCENARIO_H

#include <map>
#include <string>
#include <vector>

// A scenario read from a .yml file next to the map it uses: which state space to run, which map,
// where the run starts and finishes, and whatever parameters that state space wants.
//
// Values are kept as a flat table keyed by the dotted path to them, so "x" under "start" is
// "start.x".  That is deliberate: the loader then needs to know nothing about any particular state
// space, and each state space reads the keys it cares about, exactly as the engine's plug-in
// contract already works.  A key nobody reads is reported rather than ignored, which is what
// catches a typo in a file that would otherwise run with a silent default.
//
// The file format is a deliberately small subset of YAML: comments, two-space nesting, and
// "key: value" where value is a number, a bare word, a quoted string, or true/false.  Anything
// else is an error naming the line, because a scenario that half-parses is worse than one that
// does not load.
class Scenario {

public:
    // Reads one file.  Returns false with error set, naming the line, on anything it cannot parse.
    bool load(const std::string& filename, std::string* error);

    // Every .yml under the given directory tree, sorted by name.  Used to discover the scenarios
    // the build ships with, so adding one is adding a file rather than editing main.cpp.
    static std::vector<std::string> discover(const std::string& root);

    bool has(const std::string& key) const;
    // Marks the key read, so unreadKeys() can report the ones nothing asked for.
    double number(const std::string& key, double fallback) const;
    std::string text(const std::string& key, const std::string& fallback) const;
    bool flag(const std::string& key, bool fallback) const;

    // Keys present in the file that nothing has asked for.  Call after configuring a run; a
    // non-empty result means the file says something the state space is not listening to.
    std::vector<std::string> unreadKeys() const;

    std::string name = "";          // what to call this scenario on the command line
    std::string statespace = "";    // which plug-in runs it
    std::string map = "";           // map path, resolved relative to the .yml's own directory
    std::string file = "";          // the .yml path, for messages

private:
    std::map<std::string, std::string> values;
    // Mutable because reading a value is not a change to the scenario, and the alternative is
    // making every accessor non-const and forcing callers to hold it by non-const reference.
    mutable std::map<std::string, bool> read;

};

#endif
