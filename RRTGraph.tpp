#include "RRTGraph.h"
#include <sstream>
#include <cmath>
#include <cstdlib>
#include <iostream>

template<class State>
RRTGraph<State>::RRTGraph() : slots_claimed(0), nodes_size(0), pool_exhausted(false) {
    // Every slot is constructed up front rather than on first use, because a thread claiming a
    // slot concurrently cannot also grow the container.  The pool was already reserved at this
    // size, so this costs one default construction per slot and no extra memory.
    nodes.resize(RRTGRAPH_MAX_NODE_COUNT);
    slot_published.reset(new std::atomic<bool>[RRTGRAPH_MAX_NODE_COUNT]);
    for (int i = 0; i < RRTGRAPH_MAX_NODE_COUNT; i++) {
        slot_published[i].store(false, std::memory_order_relaxed);
    }
}

// Claims the next slot and fills it.  The increment is atomic so several threads can claim
// without colliding; the publish at the end is a release, pairing with the acquire in slotLive(),
// so a reader that sees the slot published also sees everything written into it.
// Returns nullptr when the pool is full rather than exiting, because this runs on worker threads:
// calling exit() from one while its siblings are still writing nodes, allocating and using
// iostreams tears down static objects underneath them, which is undefined however quiet it looks.
// The caller reports it instead, from the main thread, once the workers have joined.
template<class State>
Node<State>* RRTGraph<State>::claimSlot(State *_state, Node<State> *_parent, float _cost) {
    int index = slots_claimed.fetch_add(1, std::memory_order_relaxed);
    if (index >= RRTGRAPH_MAX_NODE_COUNT) {
        // Every thread that overshoots leaves slots_claimed above the limit, which is why
        // slotCount() clamps: a reader must never index past the end of the pool.
        pool_exhausted.store(true, std::memory_order_relaxed);
        return nullptr;
    }

    Node<State>& added = nodes[index];
    added.state = *_state;
    added.cost = _cost;
    added.parent = _parent;
    added.next = nullptr;
    added.prev = nullptr;
    added.child_first = nullptr;
    added.sibling_next = nullptr;
    added.deleted = false;

    slot_published[index].store(true, std::memory_order_release);
    nodes_size.fetch_add(1, std::memory_order_relaxed);
    return &added;
}

template<class State>
Node<State> *RRTGraph<State>::addNode(State *_state, Node<State> *_parent, float _cost) {
    Node<State>* added = claimSlot(_state, _parent, _cost);
    if (added == nullptr) {
        std::cerr << "Out of graph storage space!  Increase RRTGRAPH_MAX_NODE_COUNT." << std::endl;
        exit(1);
    }
    // Linking is serial-only; a concurrent caller uses addNodeConcurrent and relinks later.
    added->prev = node_last;
    if (node_first == nullptr) {
        node_first = added;
    }
    if (node_last != nullptr) {
        node_last->next = added;
    }
    node_last = added;
    return added;
}

template <class State>
Node<State>* RRTGraph<State>::addNode(State* _state) {
    return addNode(_state, nullptr, NAN);
}

template <class State>
Node<State>* RRTGraph<State>::addNodeConcurrent(State* _state, Node<State>* _parent, float _cost) {
    return claimSlot(_state, _parent, _cost);
}

// Rebuilds the list over every published, undeleted slot, in slot order.  Run between parallel
// rounds, so that rewiring, pruning, rendering and anything else that walks first()/next sees a
// complete and consistent list.
template <class State>
void RRTGraph<State>::relinkLiveNodes() {
    node_first = nullptr;
    node_last = nullptr;
    int live = 0;
    int claimed = slots_claimed.load(std::memory_order_acquire);

    for (int i = 0; i < claimed; i++) {
        if (slot_published[i].load(std::memory_order_acquire)) {
            Node<State>* node = &nodes[i];
            if (!node->deleted) {
                node->next = nullptr;
                node->prev = node_last;
                if (node_first == nullptr) {
                    node_first = node;
                }
                if (node_last != nullptr) {
                    node_last->next = node;
                }
                node_last = node;
                live++;
            }
        }
    }

    nodes_size.store(live, std::memory_order_relaxed);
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
    // through node->next after deleting node.  The flag is what keeps a later relink from
    // bringing it back.
    node->deleted = true;
    nodes_size.fetch_sub(1, std::memory_order_relaxed);
}

template<class State>
Node<State> *RRTGraph<State>::atIndex(int _index) {
    return &nodes[_index];
}

template<class State>
// Clamped: threads that overshot the pool left slots_claimed above the limit, and a reader
// indexing that far would run off the end of both the node pool and the published flags.
//
// The load is relaxed because it synchronises nothing on its own: what makes a node's fields
// visible is the release on slot_published paired with the acquire in slotLive().
int RRTGraph<State>::slotCount() {
    int claimed = slots_claimed.load(std::memory_order_relaxed);
    return claimed > RRTGRAPH_MAX_NODE_COUNT ? RRTGRAPH_MAX_NODE_COUNT : claimed;
}

template<class State>
bool RRTGraph<State>::slotLive(int _index) {
    return slot_published[_index].load(std::memory_order_acquire) && !nodes[_index].deleted;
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
bool RRTGraph<State>::poolExhausted() {
    return pool_exhausted.load(std::memory_order_relaxed);
}

// Meaningful between rounds.  During a concurrent phase a slot is published before it is counted,
// so this can briefly lag a slot walk by one node per thread.
template <class State>
int RRTGraph<State>::size() {
    return nodes_size.load(std::memory_order_relaxed);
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
