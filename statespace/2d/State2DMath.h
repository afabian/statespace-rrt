#ifndef STATE2DMATH_H
#define STATE2DMATH_H

#include "State2DMathBase.h"

// Flat 2D state space: cost per pixel rises as the map darkens.
class State2DMath : public State2DMathBase<State2DMath> {

public:
    State2DMath();
    explicit State2DMath(float _cost_scale);

protected:
    friend class State2DMathBase<State2DMath>;

    // heading_rad is unused here; it is part of the base's customization point because
    // State2DElevationMath needs it.
    float pointCost(State2D* point, float heading_rad);
};

#endif
