#ifndef STATERACERMATH_H
#define STATERACERMATH_H

#include "StateRacer.h"
#include "MapRacer.h"
#include "ModelRacer.h"
#include "ModelRacerEdgeCost.h"
#include "StateRacerMathVis.h"
#include <string>
#include <atomic>
#include <thread>
#include <vector>

// Racer is a top-down racing game solver, where the car can accelerate, brake, coast, go straight or left or right.

class MapRacer;

class StateRacerMath {

public:
    // The Map this plug-in pairs with, which is what lets RRT<StateRacer, StateRacerMath> be
    // written with two arguments like every other scenario.  2d, 3d and floater all declared this;
    // racer did not, which is why its scenario was the only one spelling out all three.
    using MapType = MapRacer;

    StateRacerMath();

    void setMap(MapRacer* _map);
    // Forwarded to the map.  The engine needs the extent of the space to size its goal and
    // neighbourhood thresholds, and this is the only thing it still asks a plug-in about the map.
    void getBounds(StateRacer* minimums, StateRacer* maximums);
    void setMax(float _V_MAX, float _T_MAX);
    void setRes(int _LUT_V_RES, int _LUT_X_RES, int _LUT_Y_RES);
    void setSteps(int _V_STEPS, int _A_STEPS, int _S_STEPS, int _T_STEPS);
    void setLutSearchRadius(int _cells);
    // Threads used to build the transition table, and a declaration that this plug-in's query
    // methods may be called from that many threads at once.
    void setThreads(int _threads);

    void setModel(ModelRacer* _model);

    void setVis(std::string outputPath);

    bool pointInObstacle(StateRacer* point);
    bool edgeInObstacle(StateRacer* source, StateRacer* dest);

    ModelRacerEdgeCost* edgeCostObj(StateRacer* source, StateRacer* dest);
    float edgeCost(StateRacer* source, StateRacer* dest, StateRacer* dest_updated=nullptr);

    bool edgePath(StateRacer *source, StateRacer *dest, StateRacer p[], int pointCount);

    double distance(StateRacer* source, StateRacer* dest);
    double approx_distance(StateRacer* source, StateRacer* dest);

    void setRandomStateConstraints(StateRacer _minimums, StateRacer _maximums);
    StateRacer getRandomState();

    // lateral is across the car, forward is along it.  Note the index layout: LUT_X_RES bins
    // the lateral axis and LUT_Y_RES the forward one.
    int lutindex(float v0, float lateralf, float forwardf);

protected:
    void generateStateTransitionLUT();
    void generateSliceRange(int v0_lo, int v0_hi);
    void measureReachableExtents();
    // The model is scratch, not state: every use resets it first.  One copy per thread, so several
    // threads can simulate at once without standing on each other.  Copied from the configured
    // model on first use by each thread, which is safe because the configuration never changes
    // after setModel.
    ModelRacer& threadModel();
    ModelRacerEdgeCost* findNearestPopulated(float v0, float lateralf, float forwardf);

    StateRacer minimums, maximums;
    StateRacer scale, shift;

    // Collision samples per unit of arc length.  At 0.1 the check tested one point per ten units,
    // which stepped clean over any wall thinner than that: three edges of a completed lap passed
    // this test and were found blocked by a dense re-check.  One sample per unit matches the 2D
    // plug-ins and costs almost nothing, because edgePath integrates the same total duration
    // however many points it is asked for: only the pixel lookups scale.
    const float EDGE_WALK_SCALE = 1.0f;

    MapRacer* map = nullptr;
    ModelRacer* model = nullptr;

    float V_MAX = 10;
    float T_MAX = 10;

    // Extents of the region the table covers, set by measureReachableExtents() rather than
    // configured.  Forward starts at 0 because the model has no reverse, so nothing can ever end
    // up behind where it started; a symmetric box spent half this axis on states that cannot
    // exist.  Lateral stays symmetric but is far narrower than it is long, because steering
    // authority falls off as 1/(v+1) and the car barely deviates sideways.
    float lut_forward_max = 0;
    float lut_lateral_max = 0;

    // Counts samples the main sweep still finds outside the measured extents, so clipping is
    // reported rather than silent.
    std::atomic<long> lut_clipped_samples;

    int thread_count = 1;

    int LUT_V_RES = 100;
    int LUT_X_RES = 100;
    int LUT_Y_RES = 100;

    int V_STEPS = 100;
    int A_STEPS = 100;
    int S_STEPS = 100;
    int T_STEPS = 100;

    ModelRacerEdgeCost* lut = nullptr;

    // How far edgeCostObj() looks for a populated cell, in cells.  0 is exact-cell only, which is
    // what the table was originally queried with and misses about 99 times in 100, because the
    // table is a union of one-dimensional trajectory curves through a two-dimensional grid and is
    // only a few percent occupied.
    //
    // Widening it used to be unsound: the entry returned describes a transition ending up to
    // radius cells from the displacement asked for, and the node was recorded at the displacement
    // asked for, so a wider search bought reach by making every node a bigger lie.  That is no
    // longer the case.  edgeCost now stores the node where the returned transition actually ends,
    // so a cell that is near rather than exact costs only a sample that landed somewhere other
    // than where it was aimed, which is ordinary for a kinodynamic planner and not an error.
    //
    // The default is set by the scenario; 8 is what main.cpp uses, measured to cut draws per
    // accepted sample from about 3000 to about 200 and to be what lets the track be lapped at all.
    int lut_search_radius = 0;

    StateRacerMathVis vis;
};

#endif