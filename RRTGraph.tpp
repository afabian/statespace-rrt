#include "RRTGraph.h"
#include <sstream>
#include <cmath>
#include <cstdlib>
#include <iostream>

template<class State>
RRTGraph<State>::RRTGraph() {
    nodes.reserve(RRTGRAPH_MAX_NODE_COUNT);
}

template<class State>
Node<State> *RRTGraph<State>::addNode(State *_state, Node<State> *_parent, float _cost) {
    Node<State>* output = addNode(_state);
    output->parent = _parent;
    output->cost = _cost;
    return output;
}

template <class State>
Node<State>* RRTGraph<State>::addNode(State* _state) {
    // Guards nodes.size(), the slot count consumed, not nodes_size, the live count: delNode()
    // decrements the latter but never reclaims the slot, so it understates pool usage.  Growing
    // past the reservation would reallocate and invalidate every Node pointer in the tree, so
    // this check is what keeps those pointers valid, not just what reports exhaustion.
    if (nodes.size() == RRTGRAPH_MAX_NODE_COUNT) {
        std::cerr << "Out of graph storage space!  Increase RRTGRAPH_MAX_NODE_COUNT." << std::endl;
        exit(1);
    }

    nodes.emplace_back();
    Node<State>& added = nodes.back();
    added.state = *_state;
    added.cost = NAN;
    added.parent = nullptr;
    added.next = nullptr;
    added.prev = node_last;
    added.child_first = nullptr;
    added.sibling_next = nullptr;
    if (node_first == nullptr) {
        node_first = &added;
    }
    if (node_last != nullptr) {
        node_last->next = &added;
    }
    node_last = &added;
    nodes_size++;
    return &added;
}

template <class State>
void RRTGraph<State>::delNode(Node<State>* node) {
    Node<State>* node_i = first();
    while (node_i != nullptr) {
        if (node_i->parent == node) {
            delNode(node_i);
        }
        node_i = node_i->next;
    }
    if (node->next != nullptr) {
        node->next->prev = node->prev;
    }
    if (node->prev != nullptr) {
        node->prev->next = node->next;
    }
    if (node == node_first) {
        node_first = node->next;
    }
    if (node == node_last) {
        node_last = node->prev;
    }
    // node's own next/prev are deliberately left intact: delete_high_cost_nodes() advances
    // through node->next after deleting node.
    nodes_size--;
}

template<class State>
Node<State> *RRTGraph<State>::atIndex(int _index) {
    return &nodes[_index];
}

template <class State>
Node<State>* RRTGraph<State>::find(State* _state) {
    Node<State>* node = node_first;
    while (node != nullptr) {
        if (node->state == *_state) {
            return node;
        }
        node = node->next;
    }
    return nullptr;
}

template<class State>
Node<State> *RRTGraph<State>::first() {
    return node_first;
}

template <class State>
int RRTGraph<State>::size() {
    return nodes_size;
}

template <class State>
std::string RRTGraph<State>::toString() {
    std::stringstream output;
    Node<State>* node = node_first;
    while (node != nullptr) {
        int i = node - nodes.data();
        output << "Node " << i << " at " << node << ": " << node->state.toString()
               << " parent=" << node->parent
               << " cost=" << node->cost
               << std::endl;
        node = node->next;
    }
    return output.str();
}
