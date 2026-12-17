#ifndef TOY_STATE_SPACE_H
#define TOY_STATE_SPACE_H

#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

// A minimal state space for exercising the engine itself.  The point is that engine tests should
// not depend on decoding a 1000x1000 PNG: this one is a unit square with a configurable
// rectangular obstacle and a uniform cost, so expected costs are computable by hand and a whole
// run finishes in milliseconds.
//
// It also doubles as a check that the documented contract is sufficient.  If the engine ever
// starts calling something not listed in RRT.h's contract block, this fails to compile, which is
// exactly the signal a new plug-in author would want.

class ToyState {
public:
    double x = 0;
    double y = 0;

    ToyState() = default;
    ToyState(double _x, double _y) : x(_x), y(_y) {}

    std::string toString() const {
        return "(" + std::to_string(x) + "," + std::to_string(y) + ")";
    }
    bool operator==(const ToyState& other) const { return x == other.x && y == other.y; }
};

// A State that owns heap memory, used to prove the node pool constructs and destroys properly.
// Any plug-in whose state is not plain arithmetic looks like this.
class ToyHeapState {
public:
    double x = 0;
    double y = 0;
    std::string label;
    std::vector<double> payload;

    ToyHeapState() = default;
    ToyHeapState(double _x, double _y)
        : x(_x), y(_y), label("toy:" + std::to_string(_x)), payload(8, _x) {}

    std::string toString() const { return label; }
    bool operator==(const ToyHeapState& other) const { return x == other.x && y == other.y; }
};

class ToyMap {
public:
    // Bounds are exclusive at the maximum, matching the Map contract.
    double width = 100.0;
    double height = 100.0;

    // Axis-aligned obstacle; empty by default.
    double obstacle_x0 = 0, obstacle_y0 = 0, obstacle_x1 = -1, obstacle_y1 = -1;

    int vis_points = 0;
    int vis_lines = 0;
    int vis_resets = 0;
    int final_renders = 0;
    std::vector<std::string> rendered;

    bool contains(double x, double y) const {
        return x >= obstacle_x0 && x <= obstacle_x1 && y >= obstacle_y0 && y <= obstacle_y1;
    }

    template <class State>
    void getBounds(State* minimums, State* maximums) {
        minimums->x = 0;
        minimums->y = 0;
        maximums->x = width;
        maximums->y = height;
    }

    void resetVis() { vis_resets++; }
    template <class State> void addVisPoint(State*, unsigned int, bool) { vis_points++; }
    template <class State> void addVisLine(State*, State*, unsigned int) { vis_lines++; }
    template <class State> void addGoalDetail(State*, State*) {}
    void addDebugText(std::string) {}
    void renderVis(std::string prefix) { rendered.push_back(prefix); }
    void renderFinalVis(std::string) { final_renders++; }
};

template <class State>
class ToyStateMath {
public:
    using MapType = ToyMap;

    void setMap(ToyMap* _map) { map = _map; }

    State getRandomState() {
        State out;
        out.x = (double)rand() / ((double)RAND_MAX + 1.0) * map->width;
        out.y = (double)rand() / ((double)RAND_MAX + 1.0) * map->height;
        return out;
    }

    double distance(State* a, State* b) {
        return std::hypot(b->x - a->x, b->y - a->y);
    }

    double approx_distance(State* a, State* b) {
        return std::fabs(b->x - a->x) + std::fabs(b->y - a->y);
    }

    bool edgeInObstacle(State* a, State* b) {
        bool blocked = false;
        double length = distance(a, b);
        int steps = (int)length + 1;
        for (int i = 0; i <= steps; i++) {
            double t = (steps == 0) ? 0.0 : (double)i / steps;
            if (map->contains(a->x + (b->x - a->x) * t, a->y + (b->y - a->y) * t)) {
                blocked = true;
            }
        }
        return blocked;
    }

    // Uniform cost, so an edge costs exactly its Euclidean length.  That makes every expected
    // cost in the engine tests a hand-checkable number.
    float edgeCost(State* a, State* b, State* b_updated = nullptr) {
        if (b_updated != nullptr) {
            *b_updated = *b;
        }
        return (float)distance(a, b);
    }

    float edgeCostLowerBound(State* a, State* b) { return (float)distance(a, b); }

private:
    ToyMap* map = nullptr;
};

#endif
