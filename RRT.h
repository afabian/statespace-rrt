#ifndef RRT_H
#define RRT_H

#include "RRTGraph.h"
#include <string>
#include <cmath>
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

// The engine is generic over a state space supplied as three cooperating types.  This is the
// whole contract: a plug-in that provides these compiles, and nothing else here is consulted.
// Members a plug-in declares beyond this list are its own business and should not be public.
//
//   State
//     State()                                          default constructible
//     State(const State&), operator=                    copy constructible and assignable
//     std::string toString() const
//
//   StateMath
//     using MapType = <the Map type this plug-in pairs with>
//     void   setMap(MapType* map)
//     State  getRandomState()
//     double distance(State* a, State* b)               metric used for goal proximity
//     double approx_distance(State* a, State* b)        cheap metric used to filter rewire
//                                                       candidates; must agree in scale with
//                                                       distance(), since both are compared
//                                                       against thresholds derived from it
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
//   Map
//     void getBounds(State* minimums, State* maximums)  maximums are exclusive
//     void resetVis()
//     void addVisPoint(State* point, unsigned int color, bool big)
//     void addVisLine(State* a, State* b, unsigned int color)
//     void addGoalDetail(State* a, State* b)
//     void addDebugText(std::string text)
//     void renderVis(std::string filename_prefix)
//     void renderFinalVis(std::string filename_prefix)
//
// Map defaults to StateMath::MapType, so most instantiations need only two arguments.  It
// stays overridable for plug-ins that have not declared MapType yet.
template <class State, class StateMath, class Map = typename StateMath::MapType>
class RRT {

public:
    RRT(Map* _map, StateMath* _state_math);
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
    // Vis dimensions are not taken here: Map::configureVis has a different signature per
    // plug-in (MapRacer takes a speed, not a size), so the caller configures the map directly.
    void configureDebugOutput(bool _sampling, bool _rewire, std::string _filename_prefix);
    void run();
    void initRandomSamples();
    void addRandomSample();
    void renderVis();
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
    void rewireAll();

private:
    // Naming convention: camelCase for the public API and for anything a plug-in or caller
    // interacts with, snake_case for internal helpers.
    Node<State>* getNearestNode(State* state);
    float calc_goal_distance_threshold();
    float calc_neighborhood_distance_threshold();
    void delete_high_cost_nodes(float cost_threshold);
    void rewireNode(Node<State>* target);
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
    Map* map = nullptr;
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

    bool sampling_output_enabled = false;
    bool rewire_output_enabled = false;
    std::string debug_output_prefix = "";
};

#include "RRT.tpp"
#include "RRT_Sampling.tpp"
#include "RRT_Rewire.tpp"
#include "RRT_Output.tpp"

#endif
