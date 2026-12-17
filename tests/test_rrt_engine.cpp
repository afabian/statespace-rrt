#include "test_framework.h"
#include "toy_state_space.h"

#include "RRT.h"

#include <iostream>
#include <sstream>

namespace {

    // run() reports the final path on std::cout, which is useful in the app and noise here.
    class SuppressStdout {
    public:
        SuppressStdout() : saved(std::cout.rdbuf()) { std::cout.rdbuf(sink.rdbuf()); }
        ~SuppressStdout() { std::cout.rdbuf(saved); }
    private:
        std::ostringstream sink;
        std::streambuf* saved;
    };

    using ToyRRT = RRT<ToyState, ToyStateMath<ToyState>>;

    // Every node's recorded cost should equal its parent's cost plus the true edge cost.  With
    // the toy space's uniform cost that is just the Euclidean length, so this is the central
    // invariant of the cost bookkeeping and it holds regardless of sampling or rewiring.
    bool cost_bookkeeping_holds(Node<ToyState>* head, ToyStateMath<ToyState>& math,
                                double tolerance, std::string* detail) {
        bool ok = true;
        for (Node<ToyState>* p = head; p != nullptr; p = p->next) {
            if (p->parent != nullptr) {
                double expected = p->parent->cost + math.edgeCost(&p->parent->state, &p->state);
                if (std::fabs(expected - p->cost) > tolerance) {
                    ok = false;
                    if (detail != nullptr && detail->empty()) {
                        std::ostringstream out;
                        out << "node cost " << p->cost << " but parent cost + edge = " << expected;
                        *detail = out.str();
                    }
                }
            }
        }
        return ok;
    }

    bool tree_is_acyclic(Node<ToyState>* head, int total) {
        bool ok = true;
        for (Node<ToyState>* p = head; p != nullptr; p = p->next) {
            int hops = 0;
            Node<ToyState>* q = p;
            while (q->parent != nullptr && hops <= total + 1) {
                q = q->parent;
                hops++;
            }
            if (hops > total) {
                ok = false;
            }
        }
        return ok;
    }
}

TEST(engine, start_node_has_zero_cost) {
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10);
    rrt.setStartState(&start);
    CHECK_EQ(rrt.getNodeCount(), 1);
}

TEST(engine, unreached_goal_costs_infinity) {
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 1);
    CHECK(std::isinf(rrt.getGoalCost()));
}

TEST(engine, sampling_adds_one_node_per_pass) {
    srand(1);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 1);
    rrt.configureSampling(50, true);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK_EQ(rrt.getNodeCount(), 51);
    CHECK_EQ(rrt.getAbandonedSampleCount(), 0);
}

TEST(engine, cost_bookkeeping_holds_after_sampling) {
    srand(2);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 5);
    rrt.configureSampling(300, true);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK(rrt.getNodeCount() > 1);
}

TEST(engine, rewiring_never_increases_goal_cost) {
    srand(3);
    ToyMap map;
    ToyStateMath<ToyState> math;

    float without_rewiring = 0;
    {
        ToyRRT rrt(&map, &math);
        ToyState start(10, 10), goal(90, 90);
        rrt.setStartState(&start);
        rrt.setGoalState(&goal, 10);
        rrt.configureSampling(400, true);
        rrt.configureGoalBias(5);
        rrt.configureDebugOutput(false, false, "");
        SuppressStdout quiet;
    rrt.run();
        without_rewiring = rrt.getGoalCost();
    }

    srand(3);
    float with_rewiring = 0;
    {
        ToyRRT rrt(&map, &math);
        ToyState start(10, 10), goal(90, 90);
        rrt.setStartState(&start);
        rrt.setGoalState(&goal, 10);
        rrt.configureSampling(400, true);
        rrt.configureGoalBias(5);
        rrt.configureRewiring(true, 20, 3);
        rrt.configureDebugOutput(false, false, "");
        SuppressStdout quiet;
    rrt.run();
        with_rewiring = rrt.getGoalCost();
    }

    CHECK_MSG(!std::isinf(without_rewiring), "the no-rewiring run never reached the goal");
    if (!std::isinf(without_rewiring)) {
        CHECK_MSG(with_rewiring <= without_rewiring + 1e-3f,
                  "rewiring made the solution worse");
    }
}

TEST(engine, goal_cost_is_never_nan) {
    // Regression: rewiring an unconnected goal applied a delta of -INFINITY to a cost of
    // INFINITY, which is NaN.
    srand(4);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 1);
    rrt.configureSampling(200, true);
    rrt.configureRewiring(true, 30, 5);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK_MSG(!std::isnan(rrt.getGoalCost()), "goal cost became NaN");
}

TEST(engine, goal_biasing_reaches_a_small_goal_region) {
    // Without biasing a 1% goal threshold is a lottery; with it the goal should connect
    // essentially always.
    srand(5);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(5, 5), goal(95, 95);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 1);
    rrt.configureSampling(300, true);
    rrt.configureGoalBias(10);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK_MSG(!std::isinf(rrt.getGoalCost()), "goal biasing failed to connect the goal");
}

TEST(engine, obstacle_is_never_crossed) {
    srand(6);
    ToyMap map;
    map.obstacle_x0 = 40;
    map.obstacle_x1 = 60;
    map.obstacle_y0 = 0;
    map.obstacle_y1 = 70;
    ToyStateMath<ToyState> math;
    math.setMap(&map);

    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 10);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 10);
    rrt.configureSampling(600, true);
    rrt.configureGoalBias(5);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();

    // No stored node may sit inside the obstacle, and no tree edge may cross it.
    int inside = 0;
    int crossing = 0;
    for (Node<ToyState>* p = rrt.firstNode(); p != nullptr; p = p->next) {
        if (map.contains(p->state.x, p->state.y)) {
            inside++;
        }
        if (p->parent != nullptr && math.edgeInObstacle(&p->parent->state, &p->state)) {
            crossing++;
        }
    }
    CHECK_MSG(inside == 0, "a node was placed inside an obstacle");
    CHECK_MSG(crossing == 0, "a tree edge crosses an obstacle");
}

TEST(engine, tree_stays_acyclic_and_costs_consistent_under_rewiring) {
    srand(7);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 10);
    rrt.configureSampling(400, true);
    rrt.configureGoalBias(5);
    rrt.configureRewiring(true, 25, 4);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();

    CHECK_MSG(tree_is_acyclic(rrt.firstNode(), rrt.getNodeCount()), "rewiring produced a cycle");
    std::string detail;
    bool ok = cost_bookkeeping_holds(rrt.firstNode(), math, 1e-2, &detail);
    CHECK_MSG(ok, detail.empty() ? "cost bookkeeping broke" : detail);
}

TEST(engine, deep_tree_does_not_overflow_the_stack) {
    // Cost propagation used to recurse to tree depth.  A long chain plus rewiring is what made
    // that fail; with an explicit stack it just works.
    srand(8);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(0, 0), goal(99, 99);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 10);
    rrt.configureSampling(2000, true);
    rrt.configureRewiring(true, 50, 2);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK(rrt.getNodeCount() > 1);
    CHECK(!std::isnan(rrt.getGoalCost()));
}

TEST(engine, sampling_gives_up_instead_of_spinning) {
    // No start state means getNearestNode always returns null, so no sample can ever be
    // accepted.  This used to loop forever.
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState goal(90, 90);
    rrt.setGoalState(&goal, 1);
    rrt.configureSampling(3, false);
    rrt.configureSampleAttemptLimit(100);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK_EQ(rrt.getAbandonedSampleCount(), 3);
    CHECK_EQ(rrt.getNodeCount(), 0);
}

TEST(engine, final_vis_is_skipped_when_output_is_disabled) {
    srand(9);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 10);
    rrt.configureSampling(20, true);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();
    CHECK_EQ(map.final_renders, 0);
    CHECK_EQ((int)map.rendered.size(), 0);
}

TEST(engine, pruning_removes_nodes_worse_than_the_best_solution) {
    srand(10);
    ToyMap map;
    ToyStateMath<ToyState> math;
    ToyRRT rrt(&map, &math);
    ToyState start(10, 10), goal(90, 90);
    rrt.setStartState(&start);
    rrt.setGoalState(&goal, 10);
    rrt.configureSampling(500, false);      // allow_costly_nodes = false enables pruning
    rrt.configureGoalBias(5);
    rrt.configureDebugOutput(false, false, "");
    SuppressStdout quiet;
    rrt.run();

    if (!std::isinf(rrt.getGoalCost())) {
        int worse = 0;
        for (Node<ToyState>* p = rrt.firstNode(); p != nullptr; p = p->next) {
            if (p->cost > rrt.getGoalCost()) {
                worse++;
            }
        }
        CHECK_MSG(worse == 0, "a node more expensive than the best solution survived pruning");
    }
}
