#include "RRT.h"
#include "utils.h"

#include <cfloat>
#include <iostream>
#include <cstdlib>

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureSampling(int _passes, bool _allow_costly_nodes) {
    sampling_passes = _passes;
    allow_costly_nodes = _allow_costly_nodes;
}

// Fraction of samples drawn at the goal instead of uniformly, so the goal is connected
// deliberately rather than only when a uniform sample happens to land within
// goal_distance_threshold.  0 disables it.  Values near 100 starve exploration and, once the
// goal connection is already optimal, leave addRandomSample() with nothing it can accept.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureGoalBias(float _goal_bias_pct) {
    goal_bias_pct = minmax(_goal_bias_pct, 0.0f, 100.0f);
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::initRandomSamples() {
    goal_distance_threshold = calc_goal_distance_threshold();
    neighborhood_distance_threshold = calc_neighborhood_distance_threshold();
}

template <class State, class StateMath, class Map>
void RRT<State,StateMath,Map>::addRandomSample() {
    State candidate, candidate_from_edge_calc;
    Node<State>* nearest = nullptr;
    Node<State>* newnode = nullptr;

    bool suitable_found = false;
    int attempts = 0;
    while (!suitable_found && attempts < sample_attempts_max) {
        attempts++;
        if (goal_bias_pct > 0 && (float)rand() / (float)RAND_MAX * 100.0f < goal_bias_pct) {
            candidate = goal.state;
        }
        else {
            candidate = state_math->getRandomState();
        }
        nearest = getNearestNode(&candidate);
        if (nearest != nullptr) {
            // Cost is evaluated before the obstacle check, matching rewireNode.  Both gates have to
            // pass, so the order does not change which samples are accepted, but it does decide
            // which plug-in call gets skipped.  For a plug-in whose collision check is the dearer
            // of the two it is the difference between paying for it on every candidate and paying
            // only on candidates that could be used: floater walks the whole edge through its
            // motion solver to check it, against a single solve to cost it.
            //
            // edgeCost can modify candidate if it has parameters that are meant to be set after finding a solution.
            // this is essentially part of the sampling process, but instead of sampling all random values, we sample
            // some random values and then generate the rest based on a working solution.
            // todo: does this indicate a problem?
            float edgecost = state_math->edgeCost(&nearest->state, &candidate, &candidate_from_edge_calc);
            float cost = nearest->cost + edgecost;
            if ((cost < goal.cost || allow_costly_nodes) && cost < INFINITY) {
                if (!state_math->edgeInObstacle(&nearest->state, &candidate)) {
                    suitable_found = true;
                    newnode = graph.addNode(&candidate_from_edge_calc, nearest, cost);

                    // Gated because the buffer is only consumed by renderVis(), and is only
                    // cleared on the iterations that render.  Ungated, this built six strings
                    // per accepted sample and grew the buffer for the whole run.
                    if (sampling_output_enabled) {
                        addDebugText("New Node Orig: " + candidate.toString());
                        addDebugText("New Node Calc: " + candidate_from_edge_calc.toString());
                        addDebugText("Neighbor: " + nearest->state.toString());
                        addDebugText("Edge Cost: " + std::to_string(edgecost));
                        addDebugText("Graph now has " + std::to_string(graph.size()) + " nodes");
                        addDebugText("");
                    }

                    double goal_distance = state_math->distance(&newnode->state, &goal.state);
                    if (goal_distance < goal_distance_threshold) {
                        float goal_cost = newnode->cost + state_math->edgeCost(&newnode->state, &goal.state);
                        if (goal_cost < goal.cost) {
                            if (!state_math->edgeInObstacle(&newnode->state, &goal.state)) {
                                goal.cost = goal_cost;
                                goal.parent = newnode;
                                if (!allow_costly_nodes) {
                                    delete_high_cost_nodes(goal.cost);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    if (!suitable_found) {
        abandoned_samples++;
        if (abandoned_samples == 1) {
            std::cerr << "Warning: gave up on a sample after " << sample_attempts_max
                      << " attempts.  Either no start state was set, the map admits no clear"
                      << " edge, or the current best solution leaves almost nothing acceptable."
                      << std::endl;
        }
    }
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureSampleAttemptLimit(int _attempts) {
    sample_attempts_max = max(1, _attempts);
}

template<class State, class StateMath, class Map>
int RRT<State, StateMath, Map>::getAbandonedSampleCount() {
    return abandoned_samples;
}

template <class State, class StateMath, class Map>
Node<State>* RRT<State,StateMath,Map>::getNearestNode(State* state) {
    // double throughout, matching StateMath::distance()'s return type.  DBL_MAX in a float was
    // an out-of-range conversion, which is undefined rather than a guaranteed infinity.
    double best_distance = INFINITY;
    Node<State>* best_node = nullptr;
    for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
        double distance = state_math->distance(&node->state, state);
        if (distance < best_distance) {
            best_distance = distance;
            best_node = node;
        }
    }
    return best_node;
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::delete_high_cost_nodes(float cost_threshold) {
    for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
        if (node->cost > cost_threshold) {
            graph.delNode(node);
        }
    }
}

template <class State, class StateMath, class Map>
float RRT<State,StateMath,Map>::calc_goal_distance_threshold() {
    State minimums, maximums;
    map->getBounds(&minimums, &maximums);
    float full_distance = state_math->distance(&minimums, &maximums);
    return full_distance * (goal_threshold_pct / 100.0f);
}

template <class State, class StateMath, class Map>
float RRT<State,StateMath,Map>::calc_neighborhood_distance_threshold() {
    State minimums, maximums;
    map->getBounds(&minimums, &maximums);
    float full_distance = state_math->distance(&minimums, &maximums);
    return full_distance * (rewiring_neighbor_threshold_pct / 100.0f);
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::debugOutputSample(int i) {
    if (sampling_output_enabled) {
        if (
                (i < 10) ||
                (i < 100 && i % 10 == 0) ||
                (i < 1000 && i % 100 == 0) ||
                (i < 10000 && i % 1000 == 0) ||
                (i < 100000 && i % 10000 == 0)
                ) {
            renderVis();
            map->renderVis(debug_output_prefix + "/sample_" + std::to_string(i));
            clearDebugBuffer();
        }
    }
}
