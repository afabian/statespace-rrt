#include "RRT.h"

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

    if (thread_count > 1) {
        runSamplingParallel();
    }
    else {
        for (int i=0; i<sampling_passes; i++) {
            addRandomSample();
            debugOutputSample(i);
        }
    }

    if (rewiring_enabled) {
        for (int i=0; i<rewiring_passes; i++) {
            rewireAll();
            debugOutputRewire(i);
        }
    }

    printFinalPath(std::cout);

    // Only meaningful when frames were actually written: renderFinalVis() stitches together the
    // images debugOutputSample()/debugOutputRewire() produced.  With output disabled the prefix
    // is empty, so this used to write to the filesystem root and invoke ffmpeg on nothing.
    if (sampling_output_enabled || rewire_output_enabled) {
        map->renderFinalVis(debug_output_prefix + "/video");
    }
}
