#include "test_framework.h"

#include "statespace/2d/State2D.h"
#include "statespace/2d/State2DMath.h"
#include "statespace/2d/State2DElevationMath.h"
#include "statespace/2d/Map2D.h"

#include <cstdlib>

namespace {
    // Tests run from the repository root so the relative map paths in main.cpp also work here.
    const char* WALLS = "maps/2d/walls.png";
}

TEST(state2d, default_construction_is_zeroed) {
    State2D s;
    CHECK_NEAR(s.x, 0.0, 1e-12);
    CHECK_NEAR(s.y, 0.0, 1e-12);
}

TEST(state2d, set_and_equality) {
    State2D a(3, 4);
    State2D b;
    b.set(a);
    CHECK(a == b);
    b.set(5, 6);
    CHECK(!(a == b));
    CHECK_NEAR(b.x, 5.0, 1e-12);
    CHECK_NEAR(b.y, 6.0, 1e-12);
}

TEST(state2d, equality_is_const_callable) {
    const State2D a(1, 2);
    const State2D b(1, 2);
    CHECK(a == b);
    CHECK(a.toString() == std::string("(1.000000,2.000000)"));
}

TEST(map2d, bounds_match_image_size_and_are_exclusive) {
    Map2D map(WALLS);
    State2D lo, hi;
    map.getBounds(&lo, &hi);
    CHECK_NEAR(lo.x, 0.0, 1e-12);
    CHECK_NEAR(lo.y, 0.0, 1e-12);
    CHECK_NEAR(hi.x, 1470.0, 1e-12);
    CHECK_NEAR(hi.y, 1140.0, 1e-12);
    // Exclusive maximum: the last valid pixel index is one below it.
    float last = map.getGrayscalePixel((int)hi.x - 1, (int)hi.y - 1);
    CHECK(last >= 0.0f && last <= 1.0f);
}

TEST(map2d, grayscale_is_normalised) {
    Map2D map(WALLS);
    bool in_range = true;
    for (int y = 0; y < 1140; y += 37) {
        for (int x = 0; x < 1470; x += 41) {
            float v = map.getGrayscalePixel(x, y);
            if (!(v >= 0.0f && v <= 1.0f)) {
                in_range = false;
            }
        }
    }
    CHECK_MSG(in_range, "grayscale sample outside [0,1]");
}

TEST(state2dmath, distance_is_euclidean) {
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    State2D a(0, 0), b(3, 4);
    CHECK_NEAR(math.distance(&a, &b), 5.0, 1e-9);
    CHECK_NEAR(math.distance(&b, &a), 5.0, 1e-9);
    CHECK_NEAR(math.distance(&a, &a), 0.0, 1e-12);
}

TEST(state2dmath, approx_distance_is_manhattan_and_bounds_euclidean) {
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    State2D a(0, 0), b(3, 4);
    CHECK_NEAR(math.approx_distance(&a, &b), 7.0, 1e-9);
    // L1 >= L2 always, which is why it cannot serve as a lower bound on cost.
    CHECK(math.approx_distance(&a, &b) >= math.distance(&a, &b));
}

TEST(state2dmath, random_states_stay_inside_the_map) {
    // Regression: the sampler divided by RAND_MAX rather than RAND_MAX + 1, so a sample could
    // land exactly on the exclusive maximum and index one past the end of the grayscale buffer.
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    srand(1234);
    bool all_inside = true;
    for (int i = 0; i < 200000; i++) {
        State2D s = math.getRandomState();
        if (!(s.x >= 0.0 && s.x < 1470.0 && s.y >= 0.0 && s.y < 1140.0)) {
            all_inside = false;
        }
    }
    CHECK_MSG(all_inside, "a random sample landed outside the half-open map bounds");
}

TEST(state2dmath, edge_cost_is_at_least_the_edge_length) {
    // The engine's rewiring shortcut depends on this: pointCost never returns below 1.0, so an
    // edge never costs less than its Euclidean length.
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    srand(99);
    bool bound_holds = true;
    for (int i = 0; i < 2000; i++) {
        State2D a = math.getRandomState();
        State2D b = math.getRandomState();
        float cost = math.edgeCost(&a, &b);
        float length = (float)math.distance(&a, &b);
        if (std::isfinite(cost) && cost + 1e-3f < length) {
            bound_holds = false;
        }
    }
    CHECK_MSG(bound_holds, "edgeCost fell below the edge length, breaking the rewire lower bound");
}

TEST(state2dmath, lower_bound_never_exceeds_the_true_cost) {
    // If this ever fails, rewiring silently discards valid improvements.
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    srand(100);
    bool admissible = true;
    for (int i = 0; i < 2000; i++) {
        State2D a = math.getRandomState();
        State2D b = math.getRandomState();
        float cost = math.edgeCost(&a, &b);
        float bound = math.edgeCostLowerBound(&a, &b);
        if (std::isfinite(cost) && bound > cost + 1e-3f) {
            admissible = false;
        }
    }
    CHECK_MSG(admissible, "edgeCostLowerBound exceeded edgeCost");
}

TEST(state2dmath, zero_length_edge_is_handled) {
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    State2D a(100, 100);
    State2D b(100, 100);
    float cost = math.edgeCost(&a, &b);
    CHECK_MSG(!std::isnan(cost), "a zero-length edge produced NaN");
    CHECK_NEAR(math.distance(&a, &b), 0.0, 1e-12);
    CHECK_NEAR(math.edgeCostLowerBound(&a, &b), 0.0f, 1e-6);
}

TEST(state2dmath, edge_cost_writes_the_out_parameter) {
    // The engine inserts *b_updated, not *b, so a plug-in must always write it.
    Map2D map(WALLS);
    State2DMath math(1);
    math.setMap(&map);
    State2D a(50, 50), b(70, 70);
    State2D updated(-1, -1);
    math.edgeCost(&a, &b, &updated);
    CHECK(updated == b);
}

// pointCost is protected; a derived probe reads it without widening the plug-in's surface.
namespace {
    class ElevationProbe : public State2DElevationMath {
    public:
        explicit ElevationProbe(float scale) : State2DElevationMath(scale) {}
        float costAt(State2D* point, float heading_rad) { return pointCost(point, heading_rad); }
    };
}

TEST(elevationmath, slope_cost_is_the_gradient_projected_onto_the_heading) {
    // Regression: this summed |dx*cos| + |dy*sin|, which cannot cancel, so crossing a saddle
    // where one component climbs while the other descends was charged as two climbs.  The
    // directional slope is |dx*cos + dy*sin|.
    //
    // Note that reversal symmetry does NOT discriminate between the two formulas, since both are
    // invariant under heading + pi.  So compare against the gradient computed independently from
    // the map's public pixel accessor.
    const float scale = 1000.0f;
    Map2D map("maps/2d/elevation.png");
    ElevationProbe math(scale);
    math.setMap(&map);

    srand(7);
    bool matches_projection = true;
    int compared = 0;
    for (int i = 0; i < 400; i++) {
        int x = 1 + rand() % 600;
        int y = 1 + rand() % 500;
        float dx = map.getGrayscalePixel(x, y) - map.getGrayscalePixel(x - 1, y);
        float dy = map.getGrayscalePixel(x, y) - map.getGrayscalePixel(x, y - 1);
        float heading_rad = (float)(rand() % 628) / 100.0f;

        State2D point(x, y);
        float actual = math.costAt(&point, heading_rad);
        float expected = 1.0f + scale * std::fabs(dx * std::cos(heading_rad) +
                                                  dy * std::sin(heading_rad));
        if (std::fabs(actual - expected) > 1e-2f) {
            matches_projection = false;
        }
        compared++;
    }
    CHECK_EQ(compared, 400);
    CHECK_MSG(matches_projection, "pointCost does not equal 1 + scale * |gradient . heading|");
}

TEST(elevationmath, travelling_across_the_slope_costs_nothing_extra) {
    // The discriminating case.  Perpendicular to the gradient the directional slope is zero, so
    // the cost is the flat-ground 1.0.  The old sum-of-absolute-components formula stayed
    // positive here, which is precisely the saddle over-charging.
    const float scale = 1000.0f;
    Map2D map("maps/2d/elevation.png");
    ElevationProbe math(scale);
    math.setMap(&map);

    srand(11);
    bool flat_across_slope = true;
    int tested = 0;
    for (int i = 0; i < 2000 && tested < 100; i++) {
        int x = 1 + rand() % 600;
        int y = 1 + rand() % 500;
        float dx = map.getGrayscalePixel(x, y) - map.getGrayscalePixel(x - 1, y);
        float dy = map.getGrayscalePixel(x, y) - map.getGrayscalePixel(x, y - 1);
        float magnitude = std::hypot(dx, dy);
        if (magnitude > 1e-3f) {
            // Heading at right angles to the gradient.
            float across_rad = std::atan2(dy, dx) + (float)M_PI_2;
            State2D point(x, y);
            if (std::fabs(math.costAt(&point, across_rad) - 1.0f) > 1e-2f) {
                flat_across_slope = false;
            }
            tested++;
        }
    }
    CHECK_MSG(tested > 0, "found no sloped pixels to test");
    CHECK_MSG(flat_across_slope, "moving perpendicular to the gradient still incurred slope cost");
}

TEST(elevationmath, flat_terrain_costs_the_edge_length) {
    // On flat ground the slope term vanishes, so pointCost is exactly 1.0 and the edge costs its
    // length.  field.png has large uniform regions.
    Map2D map("maps/2d/field.png");
    State2DElevationMath math(1000);
    math.setMap(&map);
    State2D a(500, 500), b(520, 500);
    float cost = math.edgeCost(&a, &b);
    CHECK(std::isfinite(cost));
    CHECK(cost >= (float)math.distance(&a, &b) - 1e-3f);
}
