#include "StateRacerMath.h"
#include <cmath>
#include <iostream>

using namespace std;

///////////////////////////////////////////////  SETUP  //////////////////////////////////////////////////

StateRacerMath::StateRacerMath() { }

void StateRacerMath::setMax(float _V_MAX, float _T_MAX, float _X_MAX, float _Y_MAX) {
    V_MAX = _V_MAX;
    T_MAX = _T_MAX;
    X_MAX = _X_MAX;
    Y_MAX = _Y_MAX;
}

void StateRacerMath::setRes(int _LUT_V_RES, int _LUT_X_RES, int _LUT_Y_RES) {
    LUT_V_RES = _LUT_V_RES;
    LUT_X_RES = _LUT_X_RES;
    LUT_Y_RES = _LUT_Y_RES;
}

void StateRacerMath::setSteps(int _V_STEPS, int _A_STEPS, int _S_STEPS, int _T_STEPS) {
    // Each is a divisor in generateStateTransitionLUT's sweeps, so none may be zero.
    V_STEPS = _V_STEPS < 1 ? 1 : _V_STEPS;
    A_STEPS = _A_STEPS < 1 ? 1 : _A_STEPS;
    S_STEPS = _S_STEPS < 1 ? 1 : _S_STEPS;
    T_STEPS = _T_STEPS < 1 ? 1 : _T_STEPS;
}

void StateRacerMath::setMap(MapRacer *_map) {
    map = _map;
    StateRacer _minimums, _maximums;
    map->getBounds(&_minimums, &_maximums);
    setRandomStateConstraints(_minimums, _maximums);
    if (model != nullptr && map != nullptr) {
        generateStateTransitionLUT();
    }
    map->setStateRacerMath(this);
}

void StateRacerMath::setModel(ModelRacer *_model) {
    model = _model;
    if (model != nullptr && map != nullptr) {
        generateStateTransitionLUT();
    }
}

void StateRacerMath::setLutSearchRadius(int _cells) {
    lut_search_radius = _cells < 0 ? 0 : _cells;
}

void StateRacerMath::setVis(std::string outputPath) {
    vis.setOutputPath(outputPath);
}

////////////////////////////////////////// MODEL SIMULATION //////////////////////////////////////////////

int StateRacerMath::lutindex(float v0, float dforwardf, float drightf) {
    int v0idx = int(v0 / V_MAX * float(LUT_V_RES));
    bool v0idx_ok = v0idx >= 0 && v0idx < LUT_V_RES;

    int dforwardidx = int((dforwardf + X_MAX) / (2 * X_MAX) * float(LUT_X_RES));
    bool dforwardidx_ok = dforwardidx >= 0 && dforwardidx < LUT_X_RES;

    int drightidx = int((drightf + Y_MAX) / (2 * Y_MAX) * float(LUT_Y_RES));
    bool drightidx_ok = drightidx >= 0 && drightidx < LUT_Y_RES;

    int idx = v0idx * LUT_X_RES * LUT_Y_RES
            + dforwardidx * LUT_Y_RES
            + drightidx;

    return v0idx_ok && dforwardidx_ok && drightidx_ok ? idx : -1;
}

void StateRacerMath::generateStateTransitionLUT() {
    // do forward simulations of the model, iterating over starting states and possible internal control input
    // to generate a map of output states vs. input states.
    // the main RRT loop will use this map to figure out if two states are connectable, and what the cost is.
    // the table is time, position, and heading invariant, so it looks up data based on initial velocity and final relative position
    // when an entry is found, that entry will provide the final velocity and relative heading

    delete [] lut;
    lut = new ModelRacerEdgeCost[LUT_V_RES * LUT_X_RES * LUT_Y_RES]{0};

    // The sweeps are driven by integer counters so their endpoints are exact.  Accumulating a float
    // step and testing `< 1` made the accel axis stop at 0.95, so the table held full braking but
    // never full throttle, and made the steering axis run 81 passes instead of 80 ending on
    // 0.999999, because 2/80 is not representable in binary and accumulated low.  Full throttle,
    // full braking and full lock either way are all authority the car has, so the control axes now
    // span [-1, +1] inclusive, which is STEPS+1 samples rather than STEPS.
    //
    // vi stops short of V_MAX deliberately: lutindex bins velocity as int(v / V_MAX * LUT_V_RES),
    // so V_MAX itself would index one past the last slice.  Each vi is the lower edge of its bin,
    // which means a query anywhere in a bin gets the transition computed for that bin's slowest
    // speed.
    const float dt = T_MAX / T_STEPS;
    for (int vstep = 0; vstep < V_STEPS; vstep++) {
        float vi = V_MAX * vstep / V_STEPS;
        for (int astep = 0; astep <= A_STEPS; astep++) {
            float accel = -1.0f + 2.0f * astep / A_STEPS;
            float gas = accel > 0 ? accel : 0;
            float brake = accel < 0 ? -accel : 0;
            for (int sstep = 0; sstep <= S_STEPS; sstep++) {
                float steering = -1.0f + 2.0f * sstep / S_STEPS;
                model->reset();
                model->setInitialState(vi);
                model->setControls(gas, brake, steering);
                for (int tstep = 0; tstep < T_STEPS; tstep++) {
                    float t = T_MAX * tstep / T_STEPS;
                    model->run(dt);
                    StateRacer final;
                    model->getState(&final);
                    int idx = lutindex(vi, final.x, final.y);
                    if (idx != -1) {
                        ModelRacerEdgeCost *cost = &lut[idx];
                        // multiple points can end up rounding to the same LUT index.  In that case keep the one with the lowest cost.
                        if (cost->cost == 0 || cost->cost > t) {
                            cost->brake = brake;
                            cost->gas = gas;
                            cost->steering = steering;
                            cost->dt = t;
                            cost->vf = final.v;
                            cost->hf = final.h;
                            cost->cost = t; // cost function is time
                        }

                        // todo: figure out how to turn these points into outlines of solid sections, and paint in those sections
                    }
                }
            }
        }
    }

    // todo: fill in gaps in the table???

    // Visualize
    vis.renderLUT(lut, LUT_V_RES, LUT_X_RES, LUT_Y_RES, V_MAX);

}

////////////////////////////////////////  OBSTACLE DETECTION  ////////////////////////////////////////////

bool StateRacerMath::pointInObstacle(StateRacer *point) {
    return map->getPixelIsObstacle(point->x, point->y);
}

bool StateRacerMath::edgeInObstacle(StateRacer *source, StateRacer *dest) {

    if (source == dest) return false;

    int dist = max(2, int(hypotf(dest->x - source->x, dest->y - source->y) * EDGE_WALK_SCALE));
    StateRacer* points = (StateRacer*)malloc(sizeof(StateRacer) * dist);
    bool path_found = edgePath(source, dest, points, dist);

    if (!path_found) return true;

    bool found = false;
    for (int i=0; i<dist; i++) {
        if (pointInObstacle(&points[i])) {
            found = true;
            break;
        }
    }

    free(points);

    return found;
}

/////////////////////////////////////////  COST CALCULATIONS  ////////////////////////////////////////////

ModelRacerEdgeCost* StateRacerMath::edgeCostObj(StateRacer *source, StateRacer *dest) {
    // tranform this segment so that it's origin is (0, 0) and its initial heading is 0
    // then look up the segment in the LUT

    double dx = dest->x - source->x;
    double dy = dest->y - source->y;
    double dist = hypot(dx, dy);

    float heading = atan2(dx, dy);
    float dHeading = heading - source->h;

    StateRacer dest_relative_to_origin;
    dest_relative_to_origin.x = dist * sin(dHeading);
    dest_relative_to_origin.y = dist * cos(dHeading);

    return findNearestPopulated(source->v, dest_relative_to_origin.x, dest_relative_to_origin.y);
}

// Finds the nearest populated cell to a query, searching outward a ring at a time and taking the
// first hit, which is the nearest by Chebyshev distance.  With lut_search_radius 0 this is exactly
// the original single-cell lookup.
//
// The table is a union of one-dimensional trajectory curves sampled through a two-dimensional
// displacement grid, so only about 0.4% of its cells are ever written and an exact-cell query
// misses roughly 99 times in 100.  That is survivable for sampling, which retries with a fresh
// candidate, and fatal for the goal connection, which gets one query per node: measured over the
// shipped scenario, none of the 1001 nodes built had an exact-cell edge to the goal even though
// 538 of them were inside the goal distance threshold.
//
// Widening the search was tried as a fix for that and measured not to work: with a radius of 16
// cells the racer scenario still reported no path, because the nearest populated cell to a goal
// query sits 100 to 199 cells away (20 to 40 units), not 16.  The goal lies behind the start line,
// and the model has no reverse, so nothing in the table ends up behind where it began.  Covering
// that distance would need a 201x201 cell scan per query on a path called millions of times.
//
// The search stays within one velocity slice: neighbouring slices describe a differently moving
// car, not a nearby endpoint.
ModelRacerEdgeCost* StateRacerMath::findNearestPopulated(float v0, float dforwardf, float drightf) {
    int v0idx = int(v0 / V_MAX * float(LUT_V_RES));
    int forward_centre = int((dforwardf + X_MAX) / (2 * X_MAX) * float(LUT_X_RES));
    int right_centre = int((drightf + Y_MAX) / (2 * Y_MAX) * float(LUT_Y_RES));

    ModelRacerEdgeCost* found = nullptr;

    if (v0idx >= 0 && v0idx < LUT_V_RES) {
        long slice = (long)v0idx * LUT_X_RES * LUT_Y_RES;
        for (int radius = 0; radius <= lut_search_radius && found == nullptr; radius++) {
            for (int dforward = -radius; dforward <= radius && found == nullptr; dforward++) {
                // Only the perimeter of this ring; everything inside was covered by a smaller one.
                int step = (dforward == -radius || dforward == radius) ? 1 : 2 * radius;
                for (int dright = -radius; dright <= radius && found == nullptr; dright += step) {
                    int forward = forward_centre + dforward;
                    int right = right_centre + dright;
                    if (forward >= 0 && forward < LUT_X_RES && right >= 0 && right < LUT_Y_RES) {
                        ModelRacerEdgeCost* cell = &lut[slice + (long)forward * LUT_Y_RES + right];
                        if (cell->cost != 0) {
                            found = cell;
                        }
                    }
                }
            }
        }
    }

    return found;
}

float StateRacerMath::edgeCost(StateRacer *source, StateRacer *dest, StateRacer *dest_updated) {
    ModelRacerEdgeCost* obj = edgeCostObj(source, dest);
    float output = INFINITY;
    if (obj) {
        output = obj->cost;
        if (dest_updated != nullptr) {
            // one of the ways edgeCost is called is when we're checking a new sampled state to see if we can connect it to an existing state.
            // in that case, we check to see if there's an existing state and set of controls that will to our current position, but not velocity and heading
            // if we find we, we reset our new sample's velocity and heading to what we end up with after reaching that state.
            *dest_updated = *dest;
            dest_updated->v = obj->vf;
            // hf is the heading the model ended on having started from h = 0, so it is relative to
            // whatever the car was already pointing: the absolute result is source->h + hf.  This
            // previously added the chord bearing from source to dest instead, which is unrelated to
            // the car's orientation, so every stored heading was wrong and became the frame for
            // every edge leaving that node.
            dest_updated->h = source->h + obj->hf;
        }
    }
    return output;
}

bool StateRacerMath::edgePath(StateRacer *source, StateRacer *dest, StateRacer p[], int pointCount) {
    ModelRacerEdgeCost* obj = edgeCostObj(source, dest);
    if (obj) {
        model->reset();
        model->setInitialState(source);
        model->setControls(obj->gas, obj->brake, obj->steering);
        float dt = obj->cost / float(pointCount);
        for (int i = 0; i < pointCount; i++) {
            model->run(dt);
            model->getState(&p[i]);
        }
    }
    return obj != nullptr;
}

///////////////////////////////////////  DISTANCE CALCULATIONS  //////////////////////////////////////////

double StateRacerMath::distance(StateRacer *source, StateRacer *dest) {
    // TODO: This is just a position distance, doesn't consider if vel+hdg make path possible or not
    // augment or replace with edgeCost() ???

    double dx = source->x - dest->x;
    double dy = source->y - dest->y;
    double dist = hypot(dx, dy);
    return dist;
}

double StateRacerMath::approx_distance(StateRacer *source, StateRacer *dest) {
    return fabs(dest->x - source->x) + fabs(dest->y - source->y);
}

////////////////////////////////////////// SAMPLE GENERATION /////////////////////////////////////////////

void StateRacerMath::setRandomStateConstraints(StateRacer _minimums, StateRacer _maximums) {
    minimums = _minimums;
    maximums = _maximums;
    // scale and shift are optimized to make getRandomState() fast
    // scale should always be divided by RAND_MAX to prepare for rand() being used as an input in getRandomState()
    scale.x = (maximums.x - minimums.x - 1) / RAND_MAX;
    scale.y = (maximums.y - minimums.y - 1) / RAND_MAX;
    scale.v = V_MAX  / RAND_MAX;
    scale.h = M_PI * 2  / RAND_MAX;
    shift.x = minimums.x;
    shift.y = minimums.y;
    shift.v = 0;
    shift.h = -M_PI;
}

StateRacer StateRacerMath::getRandomState() {
    StateRacer output;
    output.x = (double)rand() * scale.x + shift.x;
    output.y = (double)rand() * scale.y + shift.y;
    // V and H aren't generated for the sample, because our algorithm here is to generate x-y samples and then if they can be connected to a node by any V/H settings, use those
    //output.v = (double)rand() * scale.v + shift.v;
    //output.h = (double)rand() * scale.h + shift.h;
    output.v = 0;
    output.h = 0;
    return output;
}
