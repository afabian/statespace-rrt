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

    std::string scenario = "";
    int samples = -1;
    int rewire_passes = -1;
    int threads = -1;
    int seed = -1;
    float goal_bias_pct = -1;
    float goal_threshold_pct = -1;
    bool no_output = false;
    bool help = false;

};

#endif
