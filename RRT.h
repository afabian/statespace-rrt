#ifndef RRT_H
#define RRT_H

#include "RRTGraph.h"
#include <string>
#include <cmath>
#include <functional>
#include <vector>
#include <ostream>
#include <atomic>
#include <thread>

const float GOAL_THRESHOLD_PCT_DEFAULT = 1.0f;
const float NEIGHBORHOOD_THRESHOLD_PCT_DEFAULT = 1.0f;

// Rejection sampling needs a ceiling.  Acceptance can legitimately become very unlikely once a
// good solution exists and allow_costly_nodes is false, and is impossible outright if no start
// state was set or the map admits no clear edge, either of which used to spin forever.
const int SAMPLE_ATTEMPTS_MAX_DEFAULT = 100000;

// The engine is generic over a state space supplied as two cooperating types.  This is the whole
// contract: a plug-in that provides these compiles, and nothing else here is consulted.  Members a
// plug-in declares beyond this list are its own business and should not be public.
//
//   State
//     State()                                          default constructible
//     State(const State&), operator=                    copy constructible and assignable
//     std::string toString() const
//
//   StateMath
//     void   getBounds(State* minimums, State* maximums)  maximums are exclusive
//     State  getRandomState()
//     double distance(State* a, State* b)               metric used for goal proximity
//     double approx_distance(State* a, State* b)        cheap metric used to filter rewire
//                                                       candidates against a threshold derived
//                                                       from distance().  It may over-estimate,
//                                                       which only costs solution quality by
//                                                       skipping candidates that would have
//                                                       qualified; it must not under-estimate by
//                                                       so much that it admits most of the tree,
//                                                       because each admitted candidate then pays
//                                                       for a full edge walk.  2D returns
//                                                       Manhattan against a Euclidean threshold
//                                                       and so over-estimates by up to root two:
//                                                       making it exact was measured to improve
//                                                       the three 2D costs by 0.1 to 0.8 percent
//                                                       and to cost five times the runtime.
//     bool   edgeInObstacle(State* a, State* b)
//     float  edgeCost(State* a, State* b, State* b_updated = nullptr)
//                                                       must be non-negative: pruning and
//                                                       rewiring both assume cost does not
//                                                       decrease going down the tree.  When
//                                                       b_updated is non-null it must always
//                                                       be written, because the engine inserts
//                                                       *b_updated, not *b
//
//   Rewiring imposes one further requirement, and it is not visible from any single call: the
//   engine changes a node's parent without revisiting that node's state.  A plug-in whose state is
//   fully given by the sample, which is every one here except racer, is unaffected, because the
//   same state is reachable from whichever parent is cheapest.  A plug-in that derives part of the
//   state from the edge that reached it -- racer takes its speed and heading from the transition
//   -- has no valid rewiring at all: once the parent changes, the stored speed and heading
//   describe an arrival the new edge does not produce, and every edge leaving the node is framed
//   on it.  Such a plug-in must be configured with rewiring off.
//
// There is deliberately no Map in that list.  The engine used to hold one and drive a rendering
// pipeline through it, which meant every state space had to implement seven drawing methods
// whether or not anything looked at the result.  A map is now entirely the plug-in's own affair:
// the scenario hands it to the StateMath, and anything that wants to draw a run walks the finished
// tree through firstNode(), startNode() and goalNode() instead.
template <class State, class StateMath>
class RRT {

public:
    explicit RRT(StateMath* _state_math);
    void setStartState(State* state);
    void setGoalState(State* state, float _goal_threshold_pct);
    void configureSampling(int _passes, bool _allow_costly_nodes);
    void configureGoalBias(float _goal_bias_pct);
    // 1 runs everything on the calling thread and is reproducible.  Above 1 shares sampling and
    // any plug-in table building across that many threads, which is faster and NOT reproducible:
    // threads race to add nodes, so the tree depends on timing.  A StateMath used with more than
    // one thread must tolerate concurrent calls to its query methods.
    void configureThreads(int _threads);
    void configureSampleAttemptLimit(int _attempts);
    int getAbandonedSampleCount();
    void configureRewiring(bool _enabled, float _neighborhood_threshold_pct, int _passes);
    // Called during run() at a thinning cadence through sampling, and once per rewiring pass, with
    // a label naming the point reached.  It exists for a caller that wants intermediate states of
    // the tree; the engine draws nothing itself.  Installing no callback means no such work is
    // done, and is how a run stays quiet.
    void configureProgressCallback(std::function<void(const std::string& label)> callback);
    void run();
    void initRandomSamples();
    void addRandomSample();
    void clearDebugBuffer();
    void addDebugText(std::string text);
    std::string getDebugText();
    float getGoalCost();
    int getNodeCount();
    // Head of the node list, for walking the tree from outside the engine: tests use it to check
    // invariants, and an external renderer would use it instead of the addVis* push API.
    Node<State>* firstNode();
    Node<State>* startNode();
    // The goal is not one of the graph's nodes.  It lives in the engine so a run that never
    // reached it still records the closest attempt, which means anything walking the tree has to
    // be handed it separately.
    Node<State>* goalNode();
    void printFinalPath(std::ostream& out);
    // Returns how many nodes it moved to a cheaper parent.  Zero means the tree is converged for
    // this neighbourhood threshold: a pass that changes nothing cannot enable anything for the
    // next one either, so there is nothing left to find.
    int rewireAll();

private:
    // Naming convention: camelCase for the public API and for anything a plug-in or caller
    // interacts with, snake_case for internal helpers.
    Node<State>* getNearestNode(State* state);
    float calc_goal_distance_threshold();
    float calc_neighborhood_distance_threshold();
    void delete_high_cost_nodes(float cost_threshold);
    bool rewireNode(Node<State>* target);
    void addRandomSampleConcurrent();
    void noteAbandonedSample();
    void runSamplingParallel();
    void tryConnectGoal(Node<State>* newnode);
    void connectGoalForNewSlots(int from_slot);
    void build_child_index();
    void set_parent(Node<State>* child, Node<State>* parent);
    void apply_cost_delta(Node<State>* node, float cost_delta);
    void debugOutputSample(int iteration);
    void debugOutputRewire(int iteration);

    std::string debugText = "";
    StateMath* state_math = nullptr;

    RRTGraph<State> graph;

    // Reused across calls so propagating a cost change does not allocate; apply_cost_delta() is
    // called tens of thousands of times per rewiring pass.
    std::vector<Node<State>*> cost_delta_stack;

    Node<State>* start = nullptr;
    Node<State> goal;

    float goal_distance_threshold = 0;
    float neighborhood_distance_threshold = 0;

    bool allow_costly_nodes = false;

    int sampling_passes = 1;

    float goal_bias_pct = 0;

    int sample_attempts_max = SAMPLE_ATTEMPTS_MAX_DEFAULT;
    std::atomic<int> abandoned_samples;

    int thread_count = 1;

    bool rewiring_enabled = false;
    float rewiring_neighbor_threshold_pct = NEIGHBORHOOD_THRESHOLD_PCT_DEFAULT;
    int rewiring_passes = 1;

    float goal_threshold_pct = GOAL_THRESHOLD_PCT_DEFAULT;

    std::function<void(const std::string& label)> progress_callback;
};

#include "RRT.tpp"
#include "RRT_Sampling.tpp"
#include "RRT_Rewire.tpp"
#include "RRT_Output.tpp"

#endif
