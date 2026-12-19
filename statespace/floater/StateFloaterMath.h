#ifndef STATEFLOATERMATH_H
#define STATEFLOATERMATH_H

#include "StateFloater.h"
#include "MapFloater.h"
#include <motion/Motion1DPositionVelocityAccelSingleTimed.h>

// "Floater" is a sample system, with a hypothetical vehicle that moves forward
// at a constant rate (so we could say its position x equals time t), but
// is free to move vertically.  In the vertical (y) axis it has inertia, and commands
// acceleration between -max_accel and +max_accel.
//
// Maps are developed with obstacles in x-y space, so that the vehicle must
// time its acceleration commands to avoid the obstacle.
//
// Note that this is a symmetric double integrator with no gravity: nothing here applies a
// gravitational bias, and configureMotionPlanner() sets acceleration limits symmetric about
// zero.  A vehicle that really commanded thrust from 0 to 100 percent under gravity would have
// the asymmetric envelope [-g, thrust_max - g] instead, drifting down when idle.  Adding that
// would change the reachable set and every published path cost, so it is a model change, not a
// correction.

class MapFloater;

class StateFloaterMath {

public:
    // Lets RRT deduce its Map parameter, and makes the StateMath/Map pairing explicit.
    using MapType = MapFloater;

    StateFloaterMath(float _max_velocity, float _max_accel);

    void setMap(MapFloater* _map);
    // Forwarded to the map.  The engine needs the extent of the space to size its goal and
    // neighbourhood thresholds, and this is the only thing it still asks a plug-in about the map.
    void getBounds(StateFloater* minimums, StateFloater* maximums);

    bool edgeInObstacle(StateFloater* source, StateFloater* dest);

    float edgeCost(StateFloater* source, StateFloater* dest, StateFloater* dest_updated=nullptr);
    // A value that cannot exceed edgeCost, so rewiring can discard a candidate without paying the
    // motion solver.  Cost here is the integral of |acceleration| over the edge, and the integral
    // of a magnitude is at least the magnitude of the integral, which is exactly the change in
    // velocity the edge has to deliver.  Without this hook every candidate in the neighbourhood
    // paid for a full solve, which is why the scenario could only afford two rewiring passes.
    float edgeCostLowerBound(StateFloater* source, StateFloater* dest);

    void edgePath(StateFloater *source, StateFloater *dest, float t[], float p[], float a[], int pointCount);

    double distance(StateFloater* source, StateFloater* dest);
    double approx_distance(StateFloater* a, StateFloater* b);

    void setRandomStateConstraints(StateFloater _minimums, StateFloater _maximums);
    StateFloater getRandomState();

protected:
    // Only edgeInObstacle calls this; the engine never does.
    bool pointInObstacle(StateFloater* point);

    void configureMotionPlanner(Motion1DPositionVelocityAccelSingleTimed* motion, StateFloater* source, StateFloater* dest);

    StateFloater minimums, maximums;
    StateFloater scale, shift;

    const float EDGE_WALK_SCALE = 1.0f;

    MapFloater* map = nullptr;

    float max_velocity = 1;
    float max_accel = 1;

};

#endif