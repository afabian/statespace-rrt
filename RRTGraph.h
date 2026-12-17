#ifndef RRTGRAPH_H
#define RRTGRAPH_H

#include <cmath>
#include <string>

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
    ~RRTGraph();
    Node<State>* addNode(State* _state);
    Node<State>* addNode(State* _state, Node<State>* _parent, float _cost);
    void delNode(Node<State>*);
    Node<State>* atIndex(int _index);
    Node<State>* first();
    Node<State>* find(State* _state);
    int size();

    std::string toString();

private:
    Node<State>* nodes = nullptr;
    Node<State>* node_first = nullptr;
    Node<State>* node_last = nullptr;
    int nodes_next_index = 0;
    int nodes_size = 0;

};

#include "RRTGraph.tpp"

#endif
