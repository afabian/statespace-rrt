#include "RRT.h"
#include "status.h"

#include <sstream>

template<class State, class StateMath>
RRT<State, StateMath>::RRT(StateMath *_state_math) : abandoned_samples(0) {
    state_math = _state_math;
}

template <class State, class StateMath>
void RRT<State,StateMath>::setStartState(State* state) {
    start = graph.addNode(state);
    start->cost = 0;
}

template <class State, class StateMath>
void RRT<State,StateMath>::setGoalState(State* state, float _goal_threshold_pct) {
    goal.state = *state;
    goal.cost = INFINITY;
    goal.parent = nullptr;
    goal_threshold_pct = _goal_threshold_pct;
}

template<class State, class StateMath>
void RRT<State, StateMath>::run() {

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
}
