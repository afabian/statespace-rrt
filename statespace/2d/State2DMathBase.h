#ifndef STATE2DMATHBASE_H
#define STATE2DMATHBASE_H

#include "State2D.h"
#include "Map2D.h"

// Shared implementation for the 2D state-space math plug-ins.  The only thing they differ in
// is the per-pixel cost, so Derived supplies pointCost(State2D* point, float heading_rad) and
// is reached through CRTP, which keeps that call inlined inside the edge-walk loop.
//
// Derived must declare `friend class State2DMathBase<Derived>;` so the base can reach its
// protected pointCost.
//
// The RRT engine calls only setMap, getRandomState, distance, approx_distance,
// edgeInObstacle and edgeCost.  setCostScale is plug-in configuration the engine never
// touches, and everything protected is internal.
template <class Derived>
class State2DMathBase {

public:
    // Lets RRT deduce its Map parameter, and makes the StateMath/Map pairing explicit.
    using MapType = Map2D;

    void setMap(Map2D* _map);
    // Forwarded to the map.  The engine needs the extent of the space to size its goal and
    // neighbourhood thresholds, and this is the only thing it still asks a plug-in about the map.
    void getBounds(State2D* minimums, State2D* maximums);
    void setCostScale(float _cost_scale);

    bool edgeInObstacle(State2D* pointA, State2D* pointB);
    float edgeCost(State2D* pointA, State2D* pointB, State2D* pointB_updated = nullptr);

    // Optional engine hook.  Valid because pointCost() never returns less than 1.0 for either 2D
    // plug-in, so edgeCost()'s mean-cost-times-length is never below the length itself.  Uses the
    // same hypotf() edgeCost() uses, so the bound cannot exceed the cost through rounding.
    float edgeCostLowerBound(State2D* pointA, State2D* pointB);

    double distance(State2D* source, State2D* dest);
    double approx_distance(State2D* source, State2D* dest);

    void setRandomStateConstraints(State2D _minimums, State2D _maximums);
    State2D getRandomState();

protected:
    bool pointInObstacle(State2D* point);

    State2D minimums, maximums;
    State2D scale, shift;

    float cost_scale = 1;

    const float EDGE_WALK_SCALE = 1.0f;

    Map2D* map = nullptr;
};

#include "State2DMathBase.tpp"

#endif
