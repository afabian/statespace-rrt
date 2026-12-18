#include "RRT.h"
#include "status.h"

#include <sstream>

template<class State, class StateMath, class Map>
RRT<State, StateMath, Map>::RRT(Map *_map, StateMath *_state_math) : abandoned_samples(0) {
    map = _map;
    state_math = _state_math;
    state_math->setMap(map);
}

template <class State, class StateMath, class Map>
void RRT<State,StateMath,Map>::setStartState(State* state) {
    start = graph.addNode(state);
    start->cost = 0;
}

template <class State, class StateMath, class Map>
void RRT<State,StateMath,Map>::setGoalState(State* state, float _goal_threshold_pct) {
    goal.state = *state;
    goal.cost = INFINITY;
    goal.parent = nullptr;
    goal_threshold_pct = _goal_threshold_pct;
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::run() {

    initRandomSamples();

    status_phase("sampling", sampling_passes);
    // Computed only on the redraws that happen, so the node count and best cost cost nothing on
    // the sampling path itself.  Both are read without synchronisation, which is what a status
    // line can afford and a result cannot.
    status_detail([this]() {
        std::ostringstream text;
        text << "nodes " << graph.size();
        if (std::isinf(goal.cost)) {
            text << "  goal unreached";
        }
        else {
            text << "  goal " << goal.cost;
        }
        int abandoned = abandoned_samples.load();
        if (abandoned > 0) {
            text << "  abandoned " << abandoned;
        }
        return text.str();
    });

    if (thread_count > 1) {
        runSamplingParallel();
    }
    else {
        for (int i=0; i<sampling_passes; i++) {
            addRandomSample();
            debugOutputSample(i);
            status_advance(1);
        }
    }

    if (rewiring_enabled) {
        // Counted in nodes visited rather than passes, because one pass over a large tree is long
        // enough that a per-pass count would sit still for most of the phase.
        status_phase("rewiring", (long)rewiring_passes * graph.size());
        status_detail([this]() {
            std::ostringstream text;
            text << "nodes " << graph.size();
            if (!std::isinf(goal.cost)) {
                text << "  goal " << goal.cost;
            }
            return text.str();
        });
        for (int i=0; i<rewiring_passes; i++) {
            rewireAll();
            debugOutputRewire(i);
        }
    }

    status_finish();
    printFinalPath(std::cout);

    // Only meaningful when frames were actually written: renderFinalVis() stitches together the
    // images debugOutputSample()/debugOutputRewire() produced.  With output disabled the prefix
    // is empty, so this used to write to the filesystem root and invoke ffmpeg on nothing.
    if (sampling_output_enabled || rewire_output_enabled) {
        // No unit count: this hands the frames to ffmpeg and waits, so the only honest thing to
        // report is that it is the step we are on and how long it has been going.
        status_phase("stitching video", 0);
        map->renderFinalVis(debug_output_prefix + "/video");
        status_finish();
    }
}
