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
    StateRacerMath();

    void setMap(MapRacer* _map);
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

    const float EDGE_WALK_SCALE = 0.1f;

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

    // How far edgeCostObj() looks for a populated cell, in cells.  0 means exact-cell only, which
    // is the original behaviour and the default: widening the search raises the hit rate against a
    // table that is only ~0.4% occupied, but the entry it returns describes a transition ending up
    // to radius*0.2 units from the displacement asked for, so the stored velocity and heading stop
    // corresponding exactly to the stored position.  Measured: widening it does NOT make the racer
    // scenario reach its goal, because that is blocked elsewhere (see findNearestPopulated).
    int lut_search_radius = 0;

    StateRacerMathVis vis;
};

#endif