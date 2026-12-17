#include "RRT.h"

#include <cmath>

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::configureRewiring(bool _enabled, float _neighborhood_threshold_pct, int _passes) {
    rewiring_enabled = _enabled;
    rewiring_neighbor_threshold_pct = _neighborhood_threshold_pct;
    rewiring_passes = _passes;
}

// Populates each node's child list from its parent pointer.  Rewiring never adds or removes
// nodes, only re-parents them, so one build per pass plus set_parent()'s incremental updates
// keeps the index valid for the whole pass.  This is what keeps apply_cost_delta_recursive()
// from rescanning the entire graph once per node it touches.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::build_child_index() {
    for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
        node->child_first = nullptr;
        node->sibling_next = nullptr;
    }
    goal.child_first = nullptr;
    goal.sibling_next = nullptr;
    for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
        if (node->parent != nullptr && node != node->parent) {
            node->sibling_next = node->parent->child_first;
            node->parent->child_first = node;
        }
    }
    // goal lives outside the graph, so it has to be linked in by hand.
    if (goal.parent != nullptr) {
        goal.sibling_next = goal.parent->child_first;
        goal.parent->child_first = &goal;
    }
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::set_parent(Node<State>* child, Node<State>* parent) {
    if (child->parent != nullptr) {
        for (Node<State>** link = &child->parent->child_first; *link != nullptr; link = &(*link)->sibling_next) {
            if (*link == child) {
                *link = child->sibling_next;
                break;
            }
        }
    }
    child->parent = parent;
    child->sibling_next = (parent != nullptr) ? parent->child_first : nullptr;
    if (parent != nullptr) {
        parent->child_first = child;
    }
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::rewireAll() {
    build_child_index();
    for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
        rewireNode(node);
    }
    rewireNode(&goal);
}

// look for lower-cost parents than the node's current parent.
// if one is found, make it the nodes parent and then recalculate the node and its childrens' costs.
template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::rewireNode(Node<State> *target) {
    // Only the tree root is exempt.  This used to skip any node with a null parent, which also
    // caught a goal that sampling never connected, making rewireAll()'s rewireNode(&goal) a
    // no-op in exactly the case it exists for.  start needs no such guard of its own: its cost
    // is 0 and edge costs are non-negative, so new_cost < target->cost can never hold for it.
    if (target != start) {
        for (Node<State>* node = graph.first(); node != nullptr; node = node->next) {
            float approx_distance = state_math->approx_distance(&node->state, &target->state);
            if (node != target) {
                if (approx_distance < neighborhood_distance_threshold) {
                    float edge_cost = state_math->edgeCost(&node->state, &target->state);
                    float new_cost = node->cost + edge_cost;
                    if (new_cost < target->cost) {
                        if (!state_math->edgeInObstacle(&node->state, &target->state)) {
                            set_parent(target, node);
                            if (std::isinf(target->cost)) {
                                // First attachment: there is no finite previous cost to take a
                                // delta from, and new_cost - INFINITY would make every cost NaN.
                                // Nothing to propagate either, since an unattached node has no
                                // descendants.
                                target->cost = new_cost;
                            }
                            else {
                                float cost_delta = new_cost - target->cost;
                                apply_cost_delta_recursive(target, cost_delta);
                            }
                        }
                    }
                }
            }
        }
    }
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::apply_cost_delta_recursive(Node<State> *root, float cost_delta) {
    root->cost += cost_delta;
    for (Node<State>* child = root->child_first; child != nullptr; child = child->sibling_next) {
        apply_cost_delta_recursive(child, cost_delta);
    }
}

template<class State, class StateMath, class Map>
void RRT<State, StateMath, Map>::debugOutputRewire(int i) {
    if (rewire_output_enabled) {
        renderVis();
        map->renderVis(debug_output_prefix + "/rewire_" + std::to_string(i));
    }
}
