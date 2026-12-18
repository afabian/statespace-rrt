#include "RRT.h"
#include "status.h"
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

                    tryConnectGoal(newnode);
                }
            }
        }
    }

    if (!suitable_found) {
        noteAbandonedSample();
    }
}

// Counts an abandoned sample and explains the first one.  Shared by both paths: the parallel one
// previously counted silently, so a run that gave up on thousands of samples said nothing.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::noteAbandonedSample() {
    int abandoned = abandoned_samples.fetch_add(1) + 1;
    if (abandoned == 1) {
        status_clear();
        std::cerr << "Warning: gave up on a sample after " << sample_attempts_max
                  << " attempts.  Either no start state was set, the map admits no clear"
                  << " edge, or the current best solution leaves almost nothing acceptable."
                  << std::endl;
    }
}


// Attempts to attach the goal to a node that has just been added.  Only ever called with the tree
// quiescent: in parallel mode the workers skip it and the round's new nodes are offered here once
// they have all joined, because this writes goal.cost, goal.parent, and prunes.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::tryConnectGoal(Node<State>* newnode) {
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

// Offers every node added since from_slot to the goal, serially.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::connectGoalForNewSlots(int from_slot) {
    int slots = graph.slotCount();
    for (int i = from_slot; i < slots; i++) {
        if (graph.slotLive(i)) {
            tryConnectGoal(graph.atIndex(i));
        }
    }
}

// The worker body.  Identical to addRandomSample apart from three things: it appends without
// touching the list, it leaves the goal connection and pruning to the serial step between rounds,
// and it skips the debug text, which writes to a shared buffer.
template <class State, class StateMath, class Map>
void RRT<State,StateMath,Map>::addRandomSampleConcurrent() {
    State candidate, candidate_from_edge_calc;

    bool suitable_found = false;
    int attempts = 0;
    while (!suitable_found && attempts < sample_attempts_max) {
        attempts++;
        if (goal_bias_pct > 0 && (float)rrt_random() / (float)RAND_MAX * 100.0f < goal_bias_pct) {
            candidate = goal.state;
        }
        else {
            candidate = state_math->getRandomState();
        }
        Node<State>* nearest = getNearestNode(&candidate);
        if (nearest != nullptr) {
            float edgecost = state_math->edgeCost(&nearest->state, &candidate, &candidate_from_edge_calc);
            float cost = nearest->cost + edgecost;
            if ((cost < goal.cost || allow_costly_nodes) && cost < INFINITY) {
                if (!state_math->edgeInObstacle(&nearest->state, &candidate)) {
                    // nullptr means the pool filled up.  Stop rather than retry: the limit is
                    // reported once the workers have joined.
                    suitable_found = graph.addNodeConcurrent(&candidate_from_edge_calc, nearest, cost) != nullptr;
                    if (!suitable_found) {
                        attempts = sample_attempts_max;
                    }
                }
            }
        }
    }

    if (!suitable_found) {
        noteAbandonedSample();
    }
}

// Sampling in rounds: the workers add nodes, then everything that mutates shared state beyond the
// node pool happens once they have joined.  Rounds are kept small enough that the goal connection
// and pruning still happen reasonably often, rather than only at the very end.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::runSamplingParallel() {
    // A fixed number of samples per round, not per thread, so that adding threads does not also
    // make the goal connection and pruning happen less often.  Sizing it per thread was measured
    // to cost solution quality: on 2d_elevation at eight threads the goal cost went from about
    // 2500 to 4300, because the tree grew two thousand nodes between prunes instead of a few
    // hundred.
    const int SAMPLES_PER_ROUND = 256;
    int per_round = SAMPLES_PER_ROUND;

    rrt_random_begin_parallel_phase((unsigned int)thread_count);

    int done = 0;
    int round = 0;
    while (done < sampling_passes) {
        int this_round = sampling_passes - done;
        if (this_round > per_round) {
            this_round = per_round;
        }
        int first_new_slot = graph.slotCount();

        std::vector<std::thread> workers;
        int assigned = 0;
        for (int t = 0; t < thread_count && assigned < this_round; t++) {
            int share = (this_round - assigned) / (thread_count - t);
            if (share < 1) {
                share = 1;
            }
            assigned += share;
            workers.push_back(std::thread([this, share]() {
                for (int k = 0; k < share; k++) {
                    addRandomSampleConcurrent();
                }
            }));
        }
        for (size_t t = 0; t < workers.size(); t++) {
            workers[t].join();
        }

        graph.relinkLiveNodes();
        connectGoalForNewSlots(first_new_slot);

        // Once a round, on the main thread with the workers joined, so the detail callback reads a
        // tree nothing is modifying.
        status_advance(this_round);

        if (graph.poolExhausted()) {
            status_clear();
            std::cerr << "Out of graph storage space!  Increase RRTGRAPH_MAX_NODE_COUNT."
                      << std::endl;
            done = sampling_passes;
        }

        done += this_round;
        debugOutputSample(round);
        round++;
    }

    rrt_random_end_parallel_phase();
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureThreads(int _threads) {
    thread_count = _threads < 1 ? 1 : _threads;
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureSampleAttemptLimit(int _attempts) {
    sample_attempts_max = max(1, _attempts);
}

template<class State, class StateMath, class Map>
int RRT<State, StateMath, Map>::getAbandonedSampleCount() {
    return abandoned_samples;
}

// Walks the pool by slot rather than following the list.  In serial use that is the same nodes in
// the same order, since slots are claimed in order and the list is built in that order, so results
// are unchanged.  It is also what makes this safe to call while other threads are appending: an
// unpublished slot is skipped, which costs nothing but a slightly staler view of the tree.
template <class State, class StateMath, class Map>
Node<State>* RRT<State,StateMath,Map>::getNearestNode(State* state) {
    // double throughout, matching StateMath::distance()'s return type.  DBL_MAX in a float was
    // an out-of-range conversion, which is undefined rather than a guaranteed infinity.
    double best_distance = INFINITY;
    Node<State>* best_node = nullptr;
    int slots = graph.slotCount();
    for (int i = 0; i < slots; i++) {
        if (graph.slotLive(i)) {
            Node<State>* node = graph.atIndex(i);
            double distance = state_math->distance(&node->state, state);
            if (distance < best_distance) {
                best_distance = distance;
                best_node = node;
            }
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
