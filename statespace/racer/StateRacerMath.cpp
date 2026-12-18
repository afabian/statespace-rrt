#include "StateRacerMath.h"
#include "status.h"
#include "utils.h"
#include <cmath>
#include <iostream>

using namespace std;

///////////////////////////////////////////////  SETUP  //////////////////////////////////////////////////

StateRacerMath::StateRacerMath() : lut_clipped_samples(0) { }

void StateRacerMath::setThreads(int _threads) {
    thread_count = _threads < 1 ? 1 : _threads;
}

ModelRacer& StateRacerMath::threadModel() {
    thread_local ModelRacer scratch = *model;
    return scratch;
}

void StateRacerMath::setMax(float _V_MAX, float _T_MAX) {
    V_MAX = _V_MAX;
    T_MAX = _T_MAX;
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

void StateRacerMath::getBounds(StateRacer* minimums, StateRacer* maximums) {
    map->getBounds(minimums, maximums);
}

void StateRacerMath::setMap(MapRacer *_map) {
    map = _map;
    StateRacer _minimums, _maximums;
    map->getBounds(&_minimums, &_maximums);
    setRandomStateConstraints(_minimums, _maximums);
    if (model != nullptr && map != nullptr) {
        generateStateTransitionLUT();
    }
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

// Bins a relative displacement, expressed in the car's own frame, into the table.  The two axes
// get different ranges: lateral is symmetric about zero and narrow, forward runs from zero only,
// since nothing in the table can end up behind where it began.
int StateRacerMath::lutindex(float v0, float lateralf, float forwardf) {
    int v0idx = int(v0 / V_MAX * float(LUT_V_RES));
    bool v0idx_ok = v0idx >= 0 && v0idx < LUT_V_RES;

    int lateralidx = int((lateralf + lut_lateral_max) / (2 * lut_lateral_max) * float(LUT_X_RES));
    bool lateralidx_ok = lateralidx >= 0 && lateralidx < LUT_X_RES;

    int forwardidx = int(forwardf / lut_forward_max * float(LUT_Y_RES));
    bool forwardidx_ok = forwardidx >= 0 && forwardidx < LUT_Y_RES;

    int idx = v0idx * LUT_X_RES * LUT_Y_RES
            + lateralidx * LUT_Y_RES
            + forwardidx;

    return v0idx_ok && lateralidx_ok && forwardidx_ok ? idx : -1;
}

// Finds how far the car can actually get, so the table covers that and not a box twenty times
// larger.  Forward is bounded analytically by V_MAX * T_MAX, which no trajectory can exceed.
// Lateral falls out of the steering dynamics and has no closed form, so it is swept, but coarsely:
// the extremes come from the extreme controls, so a fraction of the control samples finds
// essentially the same bound, and a margin covers what a coarse sweep misses.  The main sweep
// counts anything still outside, so clipping is reported rather than silent.
void StateRacerMath::measureReachableExtents() {
    const int COARSE_V = 6, COARSE_A = 4, COARSE_S = 8;
    const float MARGIN = 1.15f;

    double lateral_reach = 0;
    const float dt = T_MAX / T_STEPS;

    for (int vstep = 0; vstep <= COARSE_V; vstep++) {
        float vi = V_MAX * vstep / (COARSE_V + 1);
        for (int astep = 0; astep <= COARSE_A; astep++) {
            float accel = -1.0f + 2.0f * astep / COARSE_A;
            float gas = accel > 0 ? accel : 0;
            float brake = accel < 0 ? -accel : 0;
            for (int sstep = 0; sstep <= COARSE_S; sstep++) {
                float steering = -1.0f + 2.0f * sstep / COARSE_S;
                ModelRacer& sim = threadModel();
                sim.reset();
                sim.setInitialState(vi);
                sim.setControls(gas, brake, steering);
                for (int tstep = 0; tstep < T_STEPS; tstep++) {
                    sim.run(dt);
                    StateRacer reached;
                    sim.getState(&reached);
                    double lateral = fabs(reached.x);
                    if (lateral > lateral_reach) {
                        lateral_reach = lateral;
                    }
                }
            }
        }
    }

    lut_forward_max = V_MAX * T_MAX;
    lut_lateral_max = lateral_reach * MARGIN;

    // A degenerate model that never turns would leave this at zero and make the lateral bin a
    // division by zero.
    if (lut_lateral_max <= 0) {
        lut_lateral_max = 1;
    }

    std::cout << "LUT extents: forward [0, " << lut_forward_max << "], lateral +/- "
              << lut_lateral_max << " (lateral measured " << lateral_reach << ")" << std::endl;
}

void StateRacerMath::generateStateTransitionLUT() {
    // do forward simulations of the model, iterating over starting states and possible internal control input
    // to generate a map of output states vs. input states.
    // the main RRT loop will use this map to figure out if two states are connectable, and what the cost is.
    // the table is time, position, and heading invariant, so it looks up data based on initial velocity and final relative position
    // when an entry is found, that entry will provide the final velocity and relative heading

    measureReachableExtents();
    lut_clipped_samples = 0;

    delete [] lut;
    lut = new ModelRacerEdgeCost[LUT_V_RES * LUT_X_RES * LUT_Y_RES]{0};

    // Counted in control sweeps rather than velocity slices: with as few as twenty slices, and
    // threads taking a range each, a per-slice count would jump in visible steps.
    status_phase("transition table", (long)V_STEPS * (A_STEPS + 1));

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
    // One range of velocity slices per thread.  A given starting velocity writes only into its own
    // slice, so the ranges never touch the same cell and no synchronisation is needed beyond the
    // clipped-sample counter.
    if (thread_count <= 1) {
        generateSliceRange(0, LUT_V_RES);
    }
    else {
        std::vector<std::thread> workers;
        for (int t = 0; t < thread_count; t++) {
            int lo = LUT_V_RES * t / thread_count;
            int hi = LUT_V_RES * (t + 1) / thread_count;
            if (hi > lo) {
                workers.push_back(std::thread([this, lo, hi]() { generateSliceRange(lo, hi); }));
            }
        }
        for (size_t t = 0; t < workers.size(); t++) {
            workers[t].join();
        }
    }

    if (lut_clipped_samples > 0) {
        status_clear();
        std::cout << "LUT: " << lut_clipped_samples
                  << " simulated endpoints fell outside the measured extents and were discarded"
                  << std::endl;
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

    bool found = false;

    if (source != dest) {
        // An edge the model cannot produce counts as blocked, which is what refuses it.
        ModelRacerEdgeCost* obj = edgeCostObj(source, dest);
        found = obj == nullptr;

        if (!found) {
            // Sampled along how far the car travels, not along the straight line between the
            // endpoints.  A tightly curved transition can come back almost to where it started,
            // so the chord understates the path by an unbounded factor, and the check was
            // stepping over whatever the arc went through on the way round.  Travel is bounded
            // above by the duration times the faster of the two end speeds, since the model
            // accelerates monotonically between them under constant controls.
            double travel = obj->cost * max((double)source->v, (double)obj->vf);
            int dist = max(2, int(travel * EDGE_WALK_SCALE));

            // A vector rather than malloc: the early return on an unsolvable edge leaked the
            // buffer, which is the common case here, since most queries find no transition at all.
            std::vector<StateRacer> points((size_t)dist);
            found = !edgePath(source, dest, points.data(), dist);
            for (int i = 0; i < dist && !found; i++) {
                if (pointInObstacle(&points[(size_t)i])) {
                    found = true;
                }
            }
        }
    }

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
// Widening the search does not by itself connect the goal.  The goal lies behind the start line
// and the model has no reverse, so nothing in the table ends up behind where it began: the nearest
// populated cell to a goal query from a node near the start sits 100 to 199 cells away, and
// covering that would need a 201x201 scan per query on a path called millions of times.  What
// widening it does do is let the tree get round the circuit and approach the goal from in front,
// after which the goal query is short and an ordinary radius answers it.
//
// The search stays within one velocity slice: neighbouring slices describe a differently moving
// car, not a nearby endpoint.
ModelRacerEdgeCost* StateRacerMath::findNearestPopulated(float v0, float lateralf, float forwardf) {
    int v0idx = int(v0 / V_MAX * float(LUT_V_RES));
    int lateral_centre = int((lateralf + lut_lateral_max) / (2 * lut_lateral_max) * float(LUT_X_RES));
    int forward_centre = int(forwardf / lut_forward_max * float(LUT_Y_RES));

    ModelRacerEdgeCost* found = nullptr;

    if (v0idx >= 0 && v0idx < LUT_V_RES) {
        long slice = (long)v0idx * LUT_X_RES * LUT_Y_RES;
        for (int radius = 0; radius <= lut_search_radius && found == nullptr; radius++) {
            for (int dlateral = -radius; dlateral <= radius && found == nullptr; dlateral++) {
                // Only the perimeter of this ring; everything inside was covered by a smaller one.
                int step = (dlateral == -radius || dlateral == radius) ? 1 : 2 * radius;
                for (int dforward = -radius; dforward <= radius && found == nullptr; dforward += step) {
                    int lateral = lateral_centre + dlateral;
                    int forward = forward_centre + dforward;
                    if (lateral >= 0 && lateral < LUT_X_RES && forward >= 0 && forward < LUT_Y_RES) {
                        ModelRacerEdgeCost* cell = &lut[slice + (long)lateral * LUT_Y_RES + forward];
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
            // Where the stored transition ends, not where the sample asked.  The table answers a
            // query with the nearest populated cell, so those differ, and taking the requested
            // position recorded the car at a place the controls do not reach: the arc the
            // collision check walks ended somewhere else, and every edge leaving the node was
            // framed on a position and heading the car was never in.
            //
            // The car's frame has yf along its heading and xf across it, and heading 0 is +y, so
            // forward is (sin h, cos h) and right is (cos h, -sin h).
            double forward_x = sin(source->h);
            double forward_y = cos(source->h);
            dest_updated->x = source->x + obj->xf * forward_y + obj->yf * forward_x;
            dest_updated->y = source->y - obj->xf * forward_x + obj->yf * forward_y;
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
        ModelRacer& sim = threadModel();
        sim.reset();
        sim.setInitialState(source);
        sim.setControls(obj->gas, obj->brake, obj->steering);
        float dt = obj->cost / float(pointCount);
        for (int i = 0; i < pointCount; i++) {
            sim.run(dt);
            sim.getState(&p[i]);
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
    // scale should always be divided by RAND_MAX to prepare for rrt_random() being used as an input in getRandomState()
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
    output.x = (double)rrt_random() * scale.x + shift.x;
    output.y = (double)rrt_random() * scale.y + shift.y;
    // V and H aren't generated for the sample, because our algorithm here is to generate x-y samples and then if they can be connected to a node by any V/H settings, use those
    //output.v = (double)rrt_random() * scale.v + shift.v;
    //output.h = (double)rrt_random() * scale.h + shift.h;
    output.v = 0;
    output.h = 0;
    return output;
}

// Builds the slices in [v0_lo, v0_hi).  Called once on the calling thread when single-threaded, or
// once per thread over disjoint ranges otherwise.
void StateRacerMath::generateSliceRange(int v0_lo, int v0_hi) {
    const float dt = T_MAX / T_STEPS;
    for (int vstep = 0; vstep < V_STEPS; vstep++) {
        // The half step puts each sampled velocity at the centre of the bin it lands in rather
        // than its lower edge.  A query anywhere in the bin is answered with this transition, so
        // the worst mismatch between the velocity asked about and the one simulated is half a bin
        // either way instead of a whole bin below.
        float vi = V_MAX * (vstep + 0.5f) / V_STEPS;
        int slice = int(vi / V_MAX * float(LUT_V_RES));
        if (slice >= v0_lo && slice < v0_hi) {
        for (int astep = 0; astep <= A_STEPS; astep++) {
            status_advance(1);
            float accel = -1.0f + 2.0f * astep / A_STEPS;
            float gas = accel > 0 ? accel : 0;
            float brake = accel < 0 ? -accel : 0;
            for (int sstep = 0; sstep <= S_STEPS; sstep++) {
                float steering = -1.0f + 2.0f * sstep / S_STEPS;
                ModelRacer& sim = threadModel();
                sim.reset();
                sim.setInitialState(vi);
                sim.setControls(gas, brake, steering);
                for (int tstep = 0; tstep < T_STEPS; tstep++) {
                    sim.run(dt);
                    StateRacer final;
                    sim.getState(&final);
                    // After the step, not before: t is the time at which the state just read was
                    // reached.  Reading it first recorded every entry one step short, which made
                    // edgePath simulate less than the transition it was describing, and made the
                    // first step of every sweep record a duration of zero, which is the sentinel
                    // for an empty cell.
                    float t = T_MAX * (tstep + 1) / T_STEPS;
                    // final.x is lateral and final.y forward: the model starts at h = 0 and so
                    // drives along +y.
                    int idx = lutindex(vi, final.x, final.y);
                    if (idx == -1) {
                        lut_clipped_samples.fetch_add(1);
                    }
                    else {
                        ModelRacerEdgeCost *cost = &lut[idx];
                        // multiple points can end up rounding to the same LUT index.  In that case keep the one with the lowest cost.
                        if (cost->cost == 0 || cost->cost > t) {
                            cost->brake = brake;
                            cost->gas = gas;
                            cost->steering = steering;
                            cost->dt = t;
                            cost->vf = final.v;
                            cost->hf = final.h;
                            cost->xf = final.x;
                            cost->yf = final.y;
                            cost->cost = t; // cost function is time
                        }

                        // todo: figure out how to turn these points into outlines of solid sections, and paint in those sections
                    }
                }
            }
        }
    }
    }
}
