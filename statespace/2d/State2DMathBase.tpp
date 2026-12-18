#include "State2DMathBase.h"
#include "utils.h"

#include <cmath>
#include <cstdlib>

///////////////////////////////////////////////  SETUP  //////////////////////////////////////////////////

template <class Derived>
void State2DMathBase<Derived>::getBounds(State2D* minimums, State2D* maximums) {
    map->getBounds(minimums, maximums);
}

template <class Derived>
void State2DMathBase<Derived>::setMap(Map2D* _map) {
    map = _map;
    State2D _minimums, _maximums;
    map->getBounds(&_minimums, &_maximums);
    setRandomStateConstraints(_minimums, _maximums);
}

template <class Derived>
void State2DMathBase<Derived>::setCostScale(float _cost_scale) {
    cost_scale = _cost_scale;
}

////////////////////////////////////////  OBSTACLE DETECTION  ////////////////////////////////////////////

template <class Derived>
bool State2DMathBase<Derived>::pointInObstacle(State2D* point) {
    return map->getGrayscalePixel(point->x, point->y) < 0.01;
}

template <class Derived>
bool State2DMathBase<Derived>::edgeInObstacle(State2D* pointA, State2D* pointB) {
    State2D diff(pointB->x - pointA->x, pointB->y - pointA->y);
    float step = EDGE_WALK_SCALE / hypotf(diff.x, diff.y);
    for (float progress = 0; progress < 1; progress += step) {
        State2D point(pointA->x + diff.x * progress, pointA->y + diff.y * progress);
        if (pointInObstacle(&point)) {
            return true;
        }
    }
    return false;
}

/////////////////////////////////////////  COST CALCULATIONS  ////////////////////////////////////////////

template <class Derived>
float State2DMathBase<Derived>::edgeCost(State2D* pointA, State2D* pointB, State2D* pointB_updated) {
    float sum = 0;
    State2D diff(pointB->x - pointA->x, pointB->y - pointA->y);
    int iterations = 0;
    float length = hypotf(diff.x, diff.y);
    float step = EDGE_WALK_SCALE / length;
    float heading_rad = atan2f(diff.y, diff.x);
    for (float progress = 0; progress < 1; progress += step) {
        State2D point(pointA->x + diff.x * progress, pointA->y + diff.y * progress);
        sum += static_cast<Derived*>(this)->pointCost(&point, heading_rad);
        iterations++;
    }
    if (pointB_updated != nullptr) {
        *pointB_updated = *pointB;
    }
    return iterations == 0 ? 0 : sum / iterations * length;
}

template <class Derived>
float State2DMathBase<Derived>::edgeCostLowerBound(State2D* pointA, State2D* pointB) {
    return hypotf(pointB->x - pointA->x, pointB->y - pointA->y);
}

///////////////////////////////////////  DISTANCE CALCULATIONS  //////////////////////////////////////////

template <class Derived>
double State2DMathBase<Derived>::distance(State2D* source, State2D* dest) {
    double dx = dest->x - source->x;
    double dy = dest->y - source->y;
    return hypot(dx, dy);
}

template <class Derived>
double State2DMathBase<Derived>::approx_distance(State2D* source, State2D* dest) {
    return fabs(dest->x - source->x) + fabs(dest->y - source->y);
}

////////////////////////////////////////// SAMPLE GENERATION /////////////////////////////////////////////

template <class Derived>
void State2DMathBase<Derived>::setRandomStateConstraints(State2D _minimums, State2D _maximums) {
    minimums = _minimums;
    maximums = _maximums;
    // scale and shift are precomputed to make getRandomState() fast.  Dividing by RAND_MAX + 1
    // rather than RAND_MAX keeps the interval half-open, matching getBounds()'s exclusive
    // maximum: rrt_random() can return RAND_MAX, and a sample landing exactly on the maximum indexes
    // one past the end of the map.  The + 1.0 must stay floating point; RAND_MAX + 1 overflows.
    scale.x = (maximums.x - minimums.x) / (RAND_MAX + 1.0);
    scale.y = (maximums.y - minimums.y) / (RAND_MAX + 1.0);
    shift.x = minimums.x;
    shift.y = minimums.y;
}

template <class Derived>
State2D State2DMathBase<Derived>::getRandomState() {
    State2D output;
    output.x = (double)rrt_random() * scale.x + shift.x;
    output.y = (double)rrt_random() * scale.y + shift.y;
    return output;
}
