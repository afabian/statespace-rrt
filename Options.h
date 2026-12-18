#ifndef OPTIONS_H
#define OPTIONS_H

#include <string>

// Command-line overrides for the handful of parameters worth changing between runs without
// recompiling.  Each scenario applies whichever of these the caller supplied and keeps its own
// value for the rest, so a bare run behaves exactly as it always did.
//
// Anything left unset reads as a negative sentinel, since none of these are meaningfully negative.
class Options {

public:
    // Returns false if the arguments could not be parsed, having already explained why.
    bool parse(int argc, char* argv[]);
    void printUsage(const char* program) const;

    bool wants(const char* scenario) const;

    int samplesOr(int fallback) const { return samples >= 0 ? samples : fallback; }
    int rewirePassesOr(int fallback) const { return rewire_passes >= 0 ? rewire_passes : fallback; }
    int threadsOr(int fallback) const { return threads >= 1 ? threads : fallback; }
    int seedOr(int fallback) const { return seed >= 0 ? seed : fallback; }
    float goalBiasOr(float fallback) const { return goal_bias_pct >= 0 ? goal_bias_pct : fallback; }
    float goalThresholdOr(float fallback) const { return goal_threshold_pct >= 0 ? goal_threshold_pct : fallback; }
    bool debugOutputOr(bool fallback) const { return no_output ? false : fallback; }
    int visEdgeSamplesOr(int fallback) const { return vis_edge_samples >= 2 ? vis_edge_samples : fallback; }
    int lutSearchRadiusOr(int fallback) const { return lut_search_radius >= 0 ? lut_search_radius : fallback; }

    // Where this scenario's viewer file goes, or empty for no export.  --vis-out names a file when
    // one scenario is running and a directory when several are, since a single path cannot hold
    // six runs.  Returns the resolved path for the named scenario.
    std::string visPathFor(const char* name) const;

    // The directory a run puts its artifacts in when no explicit path was given:
    //   <output_root>/<statespace>/<scenario>-<samples>[-rN][-tN][-seedN]
    // The trailing parts appear only when they differ from the scenario's own settings, so a plain
    // run gets a short name and a run that was varied says how.
    std::string runDirectory(const std::string& statespace, const std::string& scenario,
                             int samples, int rewire_passes) const;

    std::string scenario = "";
    // Where to look for scenario .yml files.  Overridable so a scratch scenario can live outside
    // the repository without being copied into maps/.
    std::string scenario_root = "maps";
    int samples = -1;
    int rewire_passes = -1;
    int threads = -1;
    int seed = -1;
    float goal_bias_pct = -1;
    float goal_threshold_pct = -1;
    std::string vis_out = "";
    // Explicit report path, or empty to put one in the run's own output directory.
    std::string report_html = "";
    // Root of the per-run output directories.
    std::string output_root = "output";
    int vis_edge_samples = -1;
    int lut_search_radius = -1;
    bool no_output = false;
    bool no_status = false;
    bool help = false;

};

#endif
