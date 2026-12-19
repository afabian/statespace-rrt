#include "StateFloaterMath.h"
#include "utils.h"
#include <cmath>
#include <iostream>
#include <vector>

///////////////////////////////////////////////  SETUP  //////////////////////////////////////////////////

StateFloaterMath::StateFloaterMath(float _max_velocity, float _max_accel) {
    max_velocity = _max_velocity;
    max_accel = _max_accel;
}

void StateFloaterMath::getBounds(StateFloater* minimums, StateFloater* maximums) {
    map->getBounds(minimums, maximums);
}

void StateFloaterMath::setMap(MapFloater *_map) {
    map = _map;
    StateFloater _minimums, _maximums;
    map->getBounds(&_minimums, &_maximums);
    _minimums.vy = -max_velocity;
    _maximums.vy = max_velocity;
    setRandomStateConstraints(_minimums, _maximums);
}

////////////////////////////////////////  OBSTACLE DETECTION  ////////////////////////////////////////////

bool StateFloaterMath::pointInObstacle(StateFloater *point) {
    float grayscale = map->getGrayscalePixel(point->t, point->y);
    return grayscale < 0.01;
}

bool StateFloaterMath::edgeInObstacle(StateFloater *source, StateFloater *dest) {
    bool in_obstacle = false;

    // Round up and add the closing sample, the same count addVisLine already uses, floored at
    // two so the endpoints are always sampled.  Truncating the time span instead left any edge
    // shorter than one time unit with zero sample points, so it was accepted without a single
    // collision check, and a span in [1, 2) produced one point, which made edgePath divide by
    // zero and poison the sample time with NaN.
    int points = (int)ceilf(dest->t - source->t) + 1;
    if (points < 2) {
        points = 2;
    }

    std::vector<float> t(points), p(points), a(points);
    edgePath(source, dest, t.data(), p.data(), a.data(), points);
    for (int i = 0; i < points; i++) {
        StateFloater point(t[i], p[i], 0);
        if (pointInObstacle(&point)) {
            in_obstacle = true;
            break;
        }
    }
    return in_obstacle;
}

/////////////////////////////////////////  COST CALCULATIONS  ////////////////////////////////////////////

float StateFloaterMath::edgeCost(StateFloater *source, StateFloater *dest, StateFloater *dest_updated) {

    // Written first and unconditionally: the engine inserts *dest_updated rather than *dest, so
    // leaving it unwritten on an impossible-geometry path would store an uninitialised state.
    if (dest_updated != nullptr) {
        *dest_updated = *dest;
    }

    // Time only runs forward, and a move that takes no time cannot change the state.
    bool geometry_possible = dest->t > source->t ||
                             (dest->t == source->t && dest->y == source->y && dest->vy == source->vy);
    if (!geometry_possible) {
        return INFINITY;
    }

    // the cost is the amount of energy/thrust it takes to move from the initial state to the final state
    // not all moves are possible, and impossible moves return infinity

    Motion1DPositionVelocityAccelSingleTimed motion;
    configureMotionPlanner(&motion, source, dest);
    motion.run_next_timestep();

    float t[8] = {0}, a[8] = {0}, j[8] = {0};
    motion.get_last_solution(t, a, j);

    // integrate the acceleration over time to calculate total energy spent

    float ai = 0;
    for (int i=1; i<8; i++) {
        float dt = t[i] - t[i-1];
        float asum = fabsf(a[i-1]) * dt;
        ai += asum;
    }

    // if no solution can be found we'll get a sum of zero
    if (ai == 0) ai = INFINITY;
    if (motion.get_error_code().value != 0) ai = INFINITY;

    // see if the timespan covered by the path matches the timespan between our source and dest
    float solution_time = t[3];
    float problem_time = dest->t - source->t;
    float time_ratio = problem_time == 0 ? 0 : solution_time / problem_time;
    if (time_ratio > 1.01f || time_ratio < 0.99f) ai = INFINITY;

    return ai;
}

float StateFloaterMath::edgeCostLowerBound(StateFloater *source, StateFloater *dest) {
    // Zero whenever the difference is not a finite number, which is always admissible and is what
    // a plug-in without this hook effectively returned.
    double change = dest->vy - source->vy;
    return std::isfinite(change) ? (float)fabs(change) : 0.0f;
}

void StateFloaterMath::edgePath(StateFloater *source, StateFloater *dest, float t[], float p[], float a[], int pointCount) {
    Motion1DPositionVelocityAccelSingleTimed motion;
    configureMotionPlanner(&motion, source, dest);
    motion.reset_state();
    // With at least two points this puts a sample on the source and on the destination, with the
    // rest spread evenly between.  One point is a degenerate request, from a zero-length edge, and
    // dividing by pointCount - 1 there would be a division by zero whose NaN reached the map.
    float dt = (pointCount > 1) ? (dest->t - source->t) / (pointCount - 1) : 0.0f;
    motion.configure_dt(dt);
    for (int i=0; i<pointCount; i++) {
        t[i] = source->t + i * dt;
        p[i] = motion.get_position();
        a[i] = motion.get_acceleration();
        motion.run_next_timestep();
    }
}

void StateFloaterMath::configureMotionPlanner(Motion1DPositionVelocityAccelSingleTimed *motion, StateFloater *source, StateFloater *dest) {
    motion->configure_velocity_limits(-max_velocity, max_velocity);
    motion->configure_acceleration_limits(-max_accel, max_accel);
    motion->configure_dt(0.1);

    motion->jump_to(source->y, source->vy);
    motion->set_target(dest->y, dest->vy);
    motion->set_arrival_time(dest->t - source->t);
}

///////////////////////////////////////  DISTANCE CALCULATIONS  //////////////////////////////////////////

double StateFloaterMath::distance(StateFloater *source, StateFloater *dest) {
    double dt = dest->t - source->t;
    double dy = dest->y - source->y;
    double dvy = dest->vy - source->vy;
    if (dvy == INFINITY || dvy == -INFINITY) dvy = 0;
    if (dt < 0) return INFINITY;
    double dist = sqrt(dt*dt + dy*dy + dvy*dvy);
    return dist;
}

// Cheap stand-in for distance(), used by the engine only to filter rewire candidates.  Returning
// 0 admits every node, so rewiring considers the whole graph and pays a motion solve per node per
// target.  That is the single largest cost in this plug-in, but it is deliberate, and the obvious
// fix is wrong here.
//
// Measured: replacing this with Manhattan over (t, y, vy), the convention the 2D and 3D plug-ins
// use, cut the run from 510s to 134s but drove the goal cost from 4.25 to 57.29, over thirteen
// times worse.  The reason is that t is time and every edge spans it, so cheap solutions are long
// gentle manoeuvres with a large dt, while the engine's neighbourhood threshold works out to about
// 58 over a t axis spanning 1000.  Any distance that charges for dt therefore excludes exactly the
// long-span edges that make a path cheap.
//
// A real fix measures only the axes where proximity matters, dropping t, and widens the threshold
// to suit; that changes results and needs validating against the oracle, so it is not a drop-in.
double StateFloaterMath::approx_distance(StateFloater *a, StateFloater *b) {
    return 0;
}

////////////////////////////////////////// SAMPLE GENERATION /////////////////////////////////////////////

void StateFloaterMath::setRandomStateConstraints(StateFloater _minimums, StateFloater _maximums) {
    minimums = _minimums;
    maximums = _maximums;
    // scale and shift are optimized to make getRandomState() fast
    scale.t = (maximums.t - minimums.t - 1) / RAND_MAX;
    scale.y = (maximums.y - minimums.y - 1) / RAND_MAX;
    scale.vy = (maximums.vy - minimums.vy) / RAND_MAX;
    shift.t = minimums.t;
    shift.y = minimums.y;
    shift.vy = minimums.vy;
}

StateFloater StateFloaterMath::getRandomState() {
    StateFloater output;
    output.t = (double)rrt_random() * scale.t + shift.t;
    output.y = (double)rrt_random() * scale.y + shift.y;
    output.vy = (double)rrt_random() * scale.vy + shift.vy;
    return output;
}
