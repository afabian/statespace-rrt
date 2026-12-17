#include "test_framework.h"
#include "toy_state_space.h"

#include "RRTGraph.h"

#include <set>

namespace {

    // Walks the live list and reports how many nodes are reachable, capping the walk so a cycle
    // or a resurrected node cannot hang the suite.
    template <class State>
    int traversable(RRTGraph<State>& graph, int cap = 100000) {
        int count = 0;
        std::set<Node<State>*> seen;
        for (Node<State>* p = graph.first(); p != nullptr && count <= cap; p = p->next) {
            if (!seen.insert(p).second) {
                return -1;   // revisited a node
            }
            count++;
        }
        return count;
    }
}

TEST(rrtgraph, empty_graph_has_no_nodes) {
    RRTGraph<ToyState> graph;
    CHECK_EQ(graph.size(), 0);
    CHECK(graph.first() == nullptr);
}

TEST(rrtgraph, added_nodes_are_reachable_and_counted) {
    RRTGraph<ToyState> graph;
    for (int i = 0; i < 10; i++) {
        ToyState s((double)i, 0);
        graph.addNode(&s);
    }
    CHECK_EQ(graph.size(), 10);
    CHECK_EQ(traversable(graph), 10);
}

TEST(rrtgraph, addNode_records_parent_and_cost) {
    RRTGraph<ToyState> graph;
    ToyState a(0, 0);
    Node<ToyState>* root = graph.addNode(&a);
    ToyState b(3, 4);
    Node<ToyState>* child = graph.addNode(&b, root, 5.0f);
    CHECK(child->parent == root);
    CHECK_NEAR(child->cost, 5.0f, 1e-6);
    CHECK_NEAR(child->state.x, 3.0, 1e-9);
}

TEST(rrtgraph, node_pointers_survive_many_inserts) {
    // The pool is reserved up front precisely so this holds; a reallocating container would
    // invalidate root here.
    RRTGraph<ToyState> graph;
    ToyState a(1, 2);
    Node<ToyState>* root = graph.addNode(&a);
    root->cost = 0;
    for (int i = 0; i < 5000; i++) {
        ToyState s((double)i, (double)i);
        graph.addNode(&s, root, (float)i);
    }
    CHECK_NEAR(root->state.x, 1.0, 1e-9);
    CHECK_NEAR(root->state.y, 2.0, 1e-9);
    CHECK(graph.first() == root);
}

TEST(rrtgraph, state_owning_heap_memory_round_trips) {
    // Against the old malloc'd pool this assigned a std::string over uninitialised bytes and
    // crashed.  This is the test that guards the engine's extensibility to richer state models.
    RRTGraph<ToyHeapState> graph;
    for (int i = 0; i < 200; i++) {
        ToyHeapState s((double)i, 0);
        graph.addNode(&s);
    }
    int checked = 0;
    for (Node<ToyHeapState>* p = graph.first(); p != nullptr; p = p->next) {
        CHECK(p->state.label == "toy:" + std::to_string(p->state.x));
        CHECK_EQ((int)p->state.payload.size(), 8);
        checked++;
    }
    CHECK_EQ(checked, 200);
}

TEST(rrtgraph, deleting_the_tail_keeps_later_inserts_reachable) {
    // Regression: delNode used to leave node_last pointing at the removed node, so the next
    // insert linked off an unlinked node and vanished from every traversal.
    RRTGraph<ToyState> graph;
    ToyState a(0, 0), b(1, 1), c(2, 2);
    Node<ToyState>* na = graph.addNode(&a);
    na->cost = 0;
    Node<ToyState>* nb = graph.addNode(&b, na, 1);
    graph.delNode(nb);
    Node<ToyState>* nc = graph.addNode(&c, na, 2);

    bool found = false;
    for (Node<ToyState>* p = graph.first(); p != nullptr; p = p->next) {
        if (p == nc) {
            found = true;
        }
    }
    CHECK_MSG(found, "node appended after deleting the tail is unreachable");
    CHECK_EQ(graph.size(), traversable(graph));
}

TEST(rrtgraph, deleting_the_head_moves_first) {
    // nb is deliberately not a child of na: deleting a node cascades to its subtree, which is
    // covered separately, and here the point is only that node_first advances.
    RRTGraph<ToyState> graph;
    ToyState a(0, 0), b(1, 1);
    Node<ToyState>* na = graph.addNode(&a);
    na->cost = 0;
    Node<ToyState>* nb = graph.addNode(&b);
    nb->cost = 1;
    graph.delNode(na);
    CHECK(graph.first() == nb);
    CHECK_EQ(graph.size(), 1);
    CHECK_EQ(traversable(graph), 1);
}

TEST(rrtgraph, deleting_a_parent_cascades_to_descendants) {
    RRTGraph<ToyState> graph;
    ToyState s(0, 0);
    Node<ToyState>* root = graph.addNode(&s);
    root->cost = 0;
    Node<ToyState>* a = graph.addNode(&s, root, 1);
    Node<ToyState>* b = graph.addNode(&s, a, 2);
    graph.addNode(&s, b, 3);

    graph.delNode(a);
    CHECK_MSG(graph.size() == 1, "deleting a node should remove its whole subtree");
    CHECK_EQ(traversable(graph), 1);
    CHECK(graph.first() == root);
}

TEST(rrtgraph, prev_and_next_stay_mirrored_after_deletions) {
    RRTGraph<ToyState> graph;
    ToyState s(0, 0);
    Node<ToyState>* root = graph.addNode(&s);
    root->cost = 0;
    std::vector<Node<ToyState>*> made;
    for (int i = 0; i < 40; i++) {
        made.push_back(graph.addNode(&s, root, (float)i));
    }
    for (size_t i = 0; i < made.size(); i += 3) {
        graph.delNode(made[i]);
    }
    for (Node<ToyState>* p = graph.first(); p != nullptr; p = p->next) {
        if (p->next != nullptr) {
            CHECK(p->next->prev == p);
        }
    }
    CHECK_EQ(graph.size(), traversable(graph));
}

TEST(rrtgraph, find_locates_a_stored_state) {
    RRTGraph<ToyState> graph;
    ToyState a(1, 1), b(2, 2), missing(9, 9);
    graph.addNode(&a);
    Node<ToyState>* nb = graph.addNode(&b);
    CHECK(graph.find(&b) == nb);
    CHECK(graph.find(&missing) == nullptr);
}

TEST(rrtgraph, randomised_pruning_preserves_every_invariant) {
    // Mirrors RRT::delete_high_cost_nodes, including advancing through node->next after the node
    // has been deleted, which is the idiom most likely to corrupt the list.
    srand(20240117);
    for (int trial = 0; trial < 200; trial++) {
        RRTGraph<ToyState> graph;
        ToyState s(0, 0);
        Node<ToyState>* root = graph.addNode(&s);
        root->cost = 0;
        std::vector<Node<ToyState>*> live;
        live.push_back(root);

        int n = 2 + rand() % 40;
        for (int i = 1; i < n; i++) {
            Node<ToyState>* parent = live[rand() % live.size()];
            live.push_back(graph.addNode(&s, parent, parent->cost + (float)(rand() % 10)));
        }

        float threshold = (float)(rand() % 30);
        for (Node<ToyState>* node = graph.first(); node != nullptr; node = node->next) {
            if (node->cost > threshold) {
                graph.delNode(node);
            }
        }

        int reachable = traversable(graph, n + 5);
        CHECK_MSG(reachable >= 0, "pruning produced a cycle or revisited a node");
        CHECK_MSG(graph.size() == reachable, "size() disagrees with traversable length");

        for (Node<ToyState>* p = graph.first(); p != nullptr; p = p->next) {
            CHECK_MSG(p->cost <= threshold, "a node above the threshold survived pruning");
        }
    }
}
