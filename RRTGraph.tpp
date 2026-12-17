#include "RRTGraph.h"
#include <sstream>
#include <cmath>
#include <cstdlib>
#include <iostream>

template<class State>
RRTGraph<State>::RRTGraph() {
    nodes = (Node<State>*)malloc(RRTGRAPH_MAX_NODE_COUNT * sizeof(Node<State>));
}

template<class State>
RRTGraph<State>::~RRTGraph() {
    free(nodes);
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
    // Guards nodes_next_index, not nodes_size: delNode() decrements the live count but never
    // reclaims the slot, so nodes_size understates how much of the pool has been consumed.
    if (nodes_next_index == RRTGRAPH_MAX_NODE_COUNT) {
        std::cerr << "Out of graph storage space!  Increase RRTGRAPH_MAX_NODE_COUNT." << std::endl;
        exit(1);
    }

    nodes[nodes_next_index].state = *_state;
    nodes[nodes_next_index].cost = NAN;
    nodes[nodes_next_index].parent = nullptr;
    nodes[nodes_next_index].next = nullptr;
    nodes[nodes_next_index].prev = node_last;
    nodes[nodes_next_index].child_first = nullptr;
    nodes[nodes_next_index].sibling_next = nullptr;
    if (node_first == nullptr) {
        node_first = &nodes[nodes_next_index];
    }
    if (node_last != nullptr) {
        node_last->next = &nodes[nodes_next_index];
    }
    node_last = &nodes[nodes_next_index];
    nodes_size++;
    return &nodes[nodes_next_index++];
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
        int i = node - &nodes[0];
        output << "Node " << i << " at " << node << ": " << nodes[i].state.toString()
               << " parent=" << node->parent
               << " cost=" << node->cost
               << std::endl;
        node = node->next;
    }
    return output.str();
}
