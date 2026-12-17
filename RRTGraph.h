#ifndef RRTGRAPH_H
#define RRTGRAPH_H

#include <cmath>
#include <string>
#include <vector>

#define RRTGRAPH_MAX_NODE_COUNT 200001

template <class State>
class Node {
public:
    State state;
    float cost = INFINITY;
    Node* parent = nullptr;
    Node* next = nullptr;
    Node* prev = nullptr;
    // child_first/sibling_next index the parent relationship in the forward direction.
    // Only valid between RRT::build_child_index() and the end of that rewiring pass.
    Node* child_first = nullptr;
    Node* sibling_next = nullptr;
};

template <class State>
class RRTGraph {

public:
    RRTGraph();
    Node<State>* addNode(State* _state);
    Node<State>* addNode(State* _state, Node<State>* _parent, float _cost);
    void delNode(Node<State>*);
    Node<State>* atIndex(int _index);
    Node<State>* first();
    Node<State>* find(State* _state);
    int size();

    std::string toString();

private:
    // Reserved once to RRTGRAPH_MAX_NODE_COUNT in the constructor and never grown past it, so no
    // reallocation can ever occur and every Node<State>* handed out stays valid for the life of
    // the graph.  That pointer stability is load-bearing: parent, next, prev, child_first and
    // sibling_next are all raw Node pointers, and RRT holds them across inserts.  addNode()'s
    // capacity check is what enforces the invariant, so the two must stay in step.
    //
    // A vector rather than the malloc'd block it replaces, because malloc'd storage never began
    // any object's lifetime: State was assigned into raw bytes and no ~State() ever ran, which
    // made any State owning heap memory undefined behaviour on first insert.
    std::vector<Node<State>> nodes;
    Node<State>* node_first = nullptr;
    Node<State>* node_last = nullptr;
    int nodes_size = 0;

};

#include "RRTGraph.tpp"

#endif
