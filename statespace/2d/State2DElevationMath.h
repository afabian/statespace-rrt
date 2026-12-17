#ifndef STATE2DELEVATIONMATH_H
#define STATE2DELEVATIONMATH_H

#include "State2DMathBase.h"

// 2D state space where the map is terrain height rather than traversability, so cost comes
// from the slope encountered along the direction of travel.
class State2DElevationMath : public State2DMathBase<State2DElevationMath> {

public:
    State2DElevationMath();
    explicit State2DElevationMath(float _cost_scale);

protected:
    friend class State2DMathBase<State2DElevationMath>;

    float pointCost(State2D* point, float heading_rad);
};

#endif
