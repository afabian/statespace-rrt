#include "State3DMath.h"
#include "utils.h"
#include <cmath>

///////////////////////////////////////////////  SETUP  //////////////////////////////////////////////////

State3DMath::State3DMath() {
    cost_scale = 1;
}

State3DMath::State3DMath(float scale) {
    cost_scale = scale;
}

void State3DMath::getObstacleBoxes(std::vector<float>* out) const {
    out->clear();
    out->reserve((size_t)map->object_count * 6);
    for (int i = 0; i < map->object_count; i++) {
        out->push_back((float)map->objects[i].bound_lower.x);
        out->push_back((float)map->objects[i].bound_lower.y);
        out->push_back((float)map->objects[i].bound_lower.z);
        out->push_back((float)map->objects[i].bound_upper.x);
        out->push_back((float)map->objects[i].bound_upper.y);
        out->push_back((float)map->objects[i].bound_upper.z);
    }
}

void State3DMath::getBounds(State3D* minimums, State3D* maximums) {
    map->getBounds(minimums, maximums);
}

void State3DMath::setMap(Map3D *_map) {
    map = _map;
    State3D _minimums, _maximums;
    map->getBounds(&_minimums, &_maximums);
    setRandomStateConstraints(_minimums, _maximums);
}

void State3DMath::setCostScale(float _scale) {
    cost_scale = _scale;
}

////////////////////////////////////////  OBSTACLE DETECTION  ////////////////////////////////////////////

bool State3DMath::pointInObstacle(State3D *point) {
    for (int i=0; i<map->object_count; i++) {
        bool x_inside = point->x > map->objects[i].bound_lower.x && point->x < map->objects[i].bound_upper.x;
        bool y_inside = point->y > map->objects[i].bound_lower.y && point->y < map->objects[i].bound_upper.y;
        bool z_inside = point->z > map->objects[i].bound_lower.z && point->z < map->objects[i].bound_upper.z;
        if (x_inside && y_inside && z_inside) {
            return true;
        }
    }
    return false;
}

// Whether the point is within the map border.  Matches pointCost's test; a point exactly on the
// border counts as inside, as it always has.
bool State3DMath::insideBorder(State3D *point) {
    return point->x >= map->border.bound_lower.x && point->x <= map->border.bound_upper.x
        && point->y >= map->border.bound_lower.y && point->y <= map->border.bound_upper.y
        && point->z >= map->border.bound_lower.z && point->z <= map->border.bound_upper.z;
}

// Exact segment versus axis-aligned box, by the slab method: clip the segment's parameter range
// against each pair of faces in turn and see whether anything survives.  Touching a face is not a
// hit, which is the same strict-interior convention pointInObstacle uses.
bool State3DMath::segmentHitsBox(State3D *pointA, State3D *pointB, const Map3DObject& box) {
    double from[3] = { pointA->x, pointA->y, pointA->z };
    double along[3] = { pointB->x - pointA->x, pointB->y - pointA->y, pointB->z - pointA->z };
    double lower[3] = { box.bound_lower.x, box.bound_lower.y, box.bound_lower.z };
    double upper[3] = { box.bound_upper.x, box.bound_upper.y, box.bound_upper.z };

    // enter and exit only ever move towards each other, so once an axis has ruled the segment out
    // no later axis can rule it back in and the loop needs no early exit.
    double enter = 0.0;
    double exit = 1.0;
    for (int axis = 0; axis < 3; axis++) {
        if (fabs(along[axis]) < SEGMENT_PARALLEL_EPSILON) {
            // Parallel to these two faces: either all of the segment lies between them or none.
            if (from[axis] <= lower[axis] || from[axis] >= upper[axis]) {
                enter = 1.0;
                exit = 0.0;
            }
        }
        else {
            double first = (lower[axis] - from[axis]) / along[axis];
            double second = (upper[axis] - from[axis]) / along[axis];
            if (first > second) {
                double swap = first;
                first = second;
                second = swap;
            }
            if (first > enter) enter = first;
            if (second < exit) exit = second;
        }
    }

    return exit > enter;
}

// Exact rather than sampled.  The obstacles are axis-aligned boxes, so a segment either passes
// through one or it does not, and asking directly is cheaper than walking the edge as well as
// being immune to the step size.
//
// The walk this replaces tested one point per unit of length, so it missed any excursion shorter
// than that.  On the pinned 20001-sample run two of the final path's fourteen edges passed 0.48 and
// 0.33 units through an obstacle and were reported clear: both clipped a corner where two faces
// meet, between consecutive samples.
bool State3DMath::edgeInObstacle(State3D *pointA, State3D *pointB) {
    // The border is convex, so a segment with both ends inside it is inside it everywhere.
    bool blocked = !insideBorder(pointA) || !insideBorder(pointB);
    for (int i = 0; i < map->object_count && !blocked; i++) {
        blocked = segmentHitsBox(pointA, pointB, map->objects[i]);
    }
    return blocked;
}

/////////////////////////////////////////  COST CALCULATIONS  ////////////////////////////////////////////

float State3DMath::pointCost(State3D *point) {
    // Each axis is tested against its own bound.  The y and z upper-bound tests previously both
    // compared point->x, so a point above the border in y or z was reported as free.
    bool outside =
        point->x < map->border.bound_lower.x || point->x > map->border.bound_upper.x ||
        point->y < map->border.bound_lower.y || point->y > map->border.bound_upper.y ||
        point->z < map->border.bound_lower.z || point->z > map->border.bound_upper.z;
    float cost = 1;
    if (outside || pointInObstacle(point)) {
        cost = INFINITY;
    }
    return cost;
}

// Length when the edge is clear and infinite when it is not, which is what the sampled version
// computed: every clear point cost exactly 1, so the mean was 1 and the result was the length.
// Sharing edgeInObstacle's exact test keeps the two from disagreeing, which they would have done
// as soon as one of them became exact.
float State3DMath::edgeCost(State3D *pointA, State3D *pointB, State3D *pointB_updated) {
    if (pointB_updated != nullptr) {
        *pointB_updated = *pointB;
    }
    State3D diff(pointB->x - pointA->x, pointB->y - pointA->y, pointB->z - pointA->z);
    float length = sqrtf(diff.x*diff.x + diff.y*diff.y + diff.z*diff.z);
    return edgeInObstacle(pointA, pointB) ? INFINITY : length;
}

///////////////////////////////////////  DISTANCE CALCULATIONS  //////////////////////////////////////////

double State3DMath::distance(State3D* a, State3D* b) {
    double dx = a->x - b->x;
    double dy = a->y - b->y;
    double dz = a->z - b->z;
    double dist = sqrt(dx*dx + dy*dy + dz*dz);
    return dist;
}

double State3DMath::approx_distance(State3D* a, State3D* b) {
    return fabs(a->x - b->x) + fabs(a->y - b->y) + fabs(a->z - b->z);
}

////////////////////////////////////////// SAMPLE GENERATION /////////////////////////////////////////////

void State3DMath::setRandomStateConstraints(State3D _minimums, State3D _maximums) {
    minimums = _minimums;
    maximums = _maximums;
    // scale and shift are optimized to make getRandomState() fast
    scale.x = (maximums.x - minimums.x) / RAND_MAX;
    scale.y = (maximums.y - minimums.y) / RAND_MAX;
    scale.z = (maximums.z - minimums.z) / RAND_MAX;
    shift.x = minimums.x;
    shift.y = minimums.y;
    shift.z = minimums.z;
}

State3D State3DMath::getRandomState() {
    State3D output;
    output.x = (double)rrt_random() * scale.x + shift.x;
    output.y = (double)rrt_random() * scale.y + shift.y;
    output.z = (double)rrt_random() * scale.z + shift.z;
    return output;
}
