#include "RRT.h"

#include <iostream>
#include <ostream>

template<class State, class StateMath>
void RRT<State, StateMath>::configureProgressCallback(
        std::function<void(const std::string& label)> callback) {
    progress_callback = callback;
}

// Reported once per run rather than once per progress callback.  run() calls it; call it
// directly to report at some other point.
template<class State, class StateMath>
void RRT<State, StateMath>::printFinalPath(std::ostream& out) {
    if (goal.parent != nullptr) {
        out << "Final Path:" << "\n";
        out << goal.state.toString() << "\n";
        Node<State>* node = &goal;
        while (node != start && node->parent != nullptr) {
            node = node->parent;
            out << "Cost=" << node->cost << ", Node=" << node->state.toString() << "\n";
        }
        out << std::flush;
    }
}

template<class State, class StateMath>
std::string RRT<State, StateMath>::getDebugText() {
    return debugText;
}

// Node count is part of the regression oracle: a path cost can match while the tree that
// produced it differs, so tools/regression.py compares both.
template<class State, class StateMath>
int RRT<State, StateMath>::getNodeCount() {
    return graph.size();
}

template<class State, class StateMath>
Node<State>* RRT<State, StateMath>::firstNode() {
    return graph.first();
}

template<class State, class StateMath>
Node<State>* RRT<State, StateMath>::startNode() {
    return start;
}

template<class State, class StateMath>
Node<State>* RRT<State, StateMath>::goalNode() {
    return &goal;
}

template<class State, class StateMath>
float RRT<State, StateMath>::getGoalCost() {
    return goal.cost;
}

template<class State, class StateMath>
void RRT<State, StateMath>::clearDebugBuffer() {
    debugText = "";
}

template<class State, class StateMath>
void RRT<State, StateMath>::addDebugText(std::string text) {
    debugText += text + "\n";
}
