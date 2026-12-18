#include "Options.h"

#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace {
    // Reads the value that follows a flag, reporting rather than running off the end of argv.
    bool takeValue(int argc, char* argv[], int* i, const char* flag, const char** out) {
        bool ok = false;
        if (*i + 1 < argc) {
            (*i)++;
            *out = argv[*i];
            ok = true;
        }
        else {
            std::cerr << flag << " needs a value" << std::endl;
        }
        return ok;
    }
}

void Options::printUsage(const char* program) const {
    std::cout
        << "usage: " << program << " [scenario] [options]\n\n"
        << "  scenario   the name field of a .yml scenario file under the scenario root,\n"
        << "             which is maps/ unless --scenarios says otherwise.  Omit to run every\n"
        << "             scenario in turn; pass --help to list the ones found\n\n"
        << "  --samples N         sampling passes, overriding the scenario's own figure\n"
        << "  --rewire-passes N   rewiring passes; 0 disables rewiring\n"
        << "  --threads N         worker threads for sampling and table building.\n"
        << "                      1 is single-threaded and reproducible; above 1 trades\n"
        << "                      reproducibility for speed, since threads race to add nodes\n"
        << "  --seed N            random seed, for reproducing a particular single-threaded run\n"
        << "  --goal-bias PCT     percent of samples drawn at the goal rather than uniformly\n"
        << "  --goal-threshold PCT  how close to the goal counts as reaching it, as a percent\n"
        << "                      of the map diagonal\n"
        << "  --no-output         skip 3d's scene and video writing.  Only 3d still renders:\n"
        << "                      the others export a .rrtvis file for the viewer instead\n"
        << "  --vis-out PATH      also write a .rrtvis file for the interactive viewer.\n"
        << "                      A file when one scenario runs, a directory when several do\n"
        << "  --vis-edge-samples N  points per exported edge, for state spaces whose transitions\n"
        << "                      are curves; 2 draws every edge as a straight chord\n"
        << "  --no-status         do not draw the progress line.  It is drawn only when stderr\n"
        << "                      is a terminal, so a redirected run never has one anyway\n"
        << "  --lut-search-radius N  racer only: how far, in table cells, a transition lookup\n"
        << "                      looks for a populated cell.  0 is exact-cell only\n"
        << "  --report-html=FILE  write the run report here rather than into the run's own\n"
        << "                      output directory\n"
        << "  --output DIR        root of the per-run output directories (default output)\n"
        << "  --scenarios DIR     where to look for scenario .yml files (default maps)\n"
        << "  --help              this message\n";
}

bool Options::parse(int argc, char* argv[]) {
    bool ok = true;

    for (int i = 1; i < argc && ok; i++) {
        const char* arg = argv[i];
        const char* value = nullptr;

        if (strcmp(arg, "--help") == 0 || strcmp(arg, "-h") == 0) {
            help = true;
        }
        else if (strcmp(arg, "--no-output") == 0) {
            no_output = true;
        }
        else if (strcmp(arg, "--no-status") == 0) {
            no_status = true;
        }
        else if (strcmp(arg, "--samples") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) samples = atoi(value);
        }
        else if (strcmp(arg, "--rewire-passes") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) rewire_passes = atoi(value);
        }
        else if (strcmp(arg, "--threads") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) threads = atoi(value);
        }
        else if (strcmp(arg, "--seed") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) seed = atoi(value);
        }
        else if (strcmp(arg, "--goal-bias") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) goal_bias_pct = (float)atof(value);
        }
        else if (strcmp(arg, "--goal-threshold") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) goal_threshold_pct = (float)atof(value);
        }
        else if (strcmp(arg, "--vis-out") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) vis_out = value;
        }
        else if (strcmp(arg, "--vis-edge-samples") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) vis_edge_samples = atoi(value);
        }
        else if (strncmp(arg, "--report-html=", 14) == 0) {
            report_html = arg + 14;
        }
        else if (strcmp(arg, "--report-html") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) report_html = value;
        }
        else if (strcmp(arg, "--output") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) output_root = value;
        }
        else if (strcmp(arg, "--scenarios") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) scenario_root = value;
        }
        else if (strcmp(arg, "--lut-search-radius") == 0) {
            ok = takeValue(argc, argv, &i, arg, &value);
            if (ok) lut_search_radius = atoi(value);
        }
        else if (arg[0] == '-') {
            std::cerr << "unknown option: " << arg << std::endl;
            ok = false;
        }
        else if (scenario.empty()) {
            scenario = arg;
        }
        else {
            std::cerr << "unexpected argument: " << arg << std::endl;
            ok = false;
        }
    }

    if (ok && threads == 0) {
        std::cerr << "--threads must be at least 1" << std::endl;
        ok = false;
    }

    return ok;
}

// With no scenario named, every scenario runs, which is what a bare invocation has always done.
bool Options::wants(const char* name) const {
    return scenario.empty() || scenario == name;
}

std::string Options::runDirectory(const std::string& statespace, const std::string& scenario,
                                  int samples, int rewire_passes) const {
    std::string path = output_root + "/" + statespace + "/" + scenario;
    path += "-" + std::to_string(samples);
    if (rewire_passes > 0) {
        path += "-r" + std::to_string(rewire_passes);
    }
    if (threads > 1) {
        path += "-t" + std::to_string(threads);
    }
    if (seed >= 0 && seed != 1) {
        path += "-seed" + std::to_string(seed);
    }
    return path;
}

std::string Options::visPathFor(const char* name) const {
    std::string path = vis_out;
    if (!path.empty() && scenario.empty()) {
        // Several runs are about to share this argument, so treat it as a directory even if the
        // caller did not end it with a separator.
        if (path[path.size() - 1] != '/') {
            path += '/';
        }
        path += name;
        path += ".rrtvis";
    }
    return path;
}
