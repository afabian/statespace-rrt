#ifndef RRTGRAPH_H
#define RRTGRAPH_H

#include <atomic>
#include <cmath>
#include <memory>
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
    // Set by delNode so relinkLiveNodes() leaves the slot out when it rebuilds the list.  The slot
    // itself is never reused, so a pointer to a deleted node stays readable.
    bool deleted = false;
};

// Storage is one pool of nodes, sized once and never grown, so every Node pointer stays valid for
// the life of the graph: parent, next, prev, child_first and sibling_next are all raw pointers the
// engine holds across inserts.
//
// Two ways to add a node:
//
//   addNode()           serial.  Claims a slot and links it into the list, exactly as before.
//   addNodeConcurrent() safe to call from several threads at once.  Claims a slot with one atomic
//                       increment, fills it, then publishes it, and does NOT touch the list,
//                       because maintaining a linked list across threads is the one part of this
//                       that cannot be done without locking.
//
// After a concurrent phase, relinkLiveNodes() rebuilds the list over every published, undeleted
// slot.  Everything that walks the graph by first()/next therefore keeps working unchanged, and
// only the parallel phase itself has to iterate by slot index.
template <class State>
class RRTGraph {

public:
    RRTGraph();

    Node<State>* addNode(State* _state);
    Node<State>* addNode(State* _state, Node<State>* _parent, float _cost);
    Node<State>* addNodeConcurrent(State* _state, Node<State>* _parent, float _cost);
    void relinkLiveNodes();

    void delNode(Node<State>*);
    Node<State>* atIndex(int _index);
    Node<State>* first();
    Node<State>* find(State* _state);
    int size();

    // Slot-index access, for readers that run while other threads are still adding.  A reader
    // walks 0 up to slotCount() and skips any slot that is not yet published or has been deleted;
    // missing a node another thread is midway through adding is harmless to RRT, which simply
    // picks a different parent.
    int slotCount();
    bool slotLive(int _index);
    bool poolExhausted();

    std::string toString();

private:
    Node<State>* claimSlot(State* _state, Node<State>* _parent, float _cost);

    std::vector<Node<State>> nodes;

    // Separate from the nodes so Node itself stays copyable, which std::vector requires.
    std::unique_ptr<std::atomic<bool>[]> slot_published;

    std::atomic<int> slots_claimed;
    std::atomic<int> nodes_size;
    std::atomic<bool> pool_exhausted;

    Node<State>* node_first = nullptr;
    Node<State>* node_last = nullptr;

};

#include "RRTGraph.tpp"

#endif
