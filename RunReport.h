#ifndef RRT_RUNREPORT_H
#define RRT_RUNREPORT_H

#include "RRT.h"
#include "Scenario.h"

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

// Writes what a run did to an HTML file: the settings it ran with, the result, and the path it
// found.  run() used to print the whole path to stdout, which for a long path is hundreds of lines
// of console nobody reads and which buries the one line that matters.
//
// Templated on the engine so it can walk the tree through the same public accessors the exporter
// uses, and so this file needs to know nothing about any particular state.

// Escapes the five characters that would otherwise be markup.
std::string reportEscape(const std::string& text);

// One row of the settings table.
struct ReportRow {
    std::string label;
    std::string value;
};

// Writes the file.  Returns false with error set if it could not be written.  path_rows is the
// final path, already rendered to strings by the caller, because only the caller knows what a
// state looks like.
bool reportWrite(const std::string& filename, const std::string& title,
                 const std::vector<ReportRow>& settings,
                 const std::vector<ReportRow>& results,
                 const std::vector<std::string>& path_rows,
                 const std::string& scenario_text,
                 std::string* error);

// Gathers the path as one string per node, nearest the start first, and the settings and results
// common to every state space.  A state space that wants more adds rows before calling this.
template <class State, class StateMath>
bool reportRun(const std::string& filename, const Scenario& scenario,
               RRT<State, StateMath>* rrt, std::vector<ReportRow> settings,
               double elapsed_s, std::string* error) {

    std::vector<ReportRow> results;
    std::ostringstream cost;
    cost << rrt->getGoalCost();
    results.push_back({"goal cost", cost.str()});
    std::ostringstream nodes;
    nodes << rrt->getNodeCount();
    results.push_back({"nodes", nodes.str()});
    std::ostringstream seconds;
    seconds << elapsed_s;
    results.push_back({"elapsed", seconds.str() + " s"});
    std::ostringstream abandoned;
    abandoned << rrt->getAbandonedSampleCount();
    results.push_back({"abandoned samples", abandoned.str()});

    // Walk from the goal back to the start, then reverse, so the table reads in travel order.  The
    // step count is bounded by the node count: a cycle in the parent chain would otherwise spin
    // here, and a tree big enough for that to matter is where it is hardest to notice.
    std::vector<std::string> reversed;
    Node<State>* node = rrt->goalNode();
    int guard = 0;
    while (node != nullptr && guard <= rrt->getNodeCount()) {
        std::ostringstream row;
        row << node->state.toString() << "\tcost " << node->cost;
        reversed.push_back(row.str());
        if (node == rrt->startNode()) break;
        node = node->parent;
        guard++;
    }
    std::vector<std::string> path_rows(reversed.rbegin(), reversed.rend());

    std::ostringstream path_length;
    path_length << path_rows.size();
    results.push_back({"path nodes", path_length.str()});

    // The scenario file itself, so the report says exactly what produced it.
    std::ifstream source(scenario.file.c_str());
    std::ostringstream scenario_text;
    scenario_text << source.rdbuf();

    return reportWrite(filename, scenario.name, settings, results, path_rows,
                       scenario_text.str(), error);
}

#endif
