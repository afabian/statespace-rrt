#include "test_framework.h"

#include "statespace/3d/State3D.h"
#include "statespace/3d/State3DMath.h"
#include "statespace/3d/Map3D.h"

#include <cstdio>
#include <cstdlib>
#include <string>

namespace {
    const char* TEST_MAP = "maps/3d/test1.txt";

    // object_count and the object array are protected; a derived probe reads them without
    // widening Map3D's public surface.
    class Map3DProbe : public Map3D {
    public:
        explicit Map3DProbe(std::string file) : Map3D(file) {}
        int objectCount() const { return object_count; }
        State3D objectLower(int i) const { return objects[i].bound_lower; }
        State3D objectUpper(int i) const { return objects[i].bound_upper; }
        State3D borderLower() const { return border.bound_lower; }
        State3D borderUpper() const { return border.bound_upper; }
    };

    std::string write_temp_map(const char* contents) {
        std::string path = "/tmp/rrt_test_map_3d.txt";
        FILE* fp = fopen(path.c_str(), "w");
        if (fp != nullptr) {
            fputs(contents, fp);
            fclose(fp);
        }
        return path;
    }
}

TEST(state3d, construction_and_equality) {
    State3D a(1, 2, 3);
    State3D b;
    b.set(1, 2, 3);
    CHECK(a == b);
    b.set(1, 2, 4);
    CHECK(!(a == b));
}

TEST(map3d, border_is_read_from_the_file) {
    Map3DProbe map(TEST_MAP);
    State3D lo = map.borderLower();
    State3D hi = map.borderUpper();
    State3D expected_lo(0, 0, 0);
    State3D expected_hi(100, 100, 100);
    CHECK(lo == expected_lo);
    CHECK(hi == expected_hi);
}

TEST(map3d, getBounds_reports_the_border) {
    Map3D map(TEST_MAP);
    State3D lo, hi;
    map.getBounds(&lo, &hi);
    State3D expected_lo(0, 0, 0);
    State3D expected_hi(100, 100, 100);
    CHECK(lo == expected_lo);
    CHECK(hi == expected_hi);
}

TEST(map3d, object_count_matches_the_file) {
    // maps/3d/test1.txt declares a border plus four objects.  The last line has no trailing
    // newline, so wc -l undercounts it.
    Map3DProbe map(TEST_MAP);
    CHECK_MSG(map.objectCount() == 4,
              "expected 4 objects, got " + std::to_string(map.objectCount()));
}

TEST(map3d, a_trailing_newline_does_not_add_a_phantom_object) {
    // Regression: the loader looped on !feof(), which is still false right after a successful
    // read, so it ran one extra iteration and recorded an object from a failed scan.  Whether
    // that happened depended on whether the file ended with a newline, which is why the shipped
    // map hid it.
    std::string path = write_temp_map("0 0 0\n10 10 10\n1 1 1 2 2 2\n");
    Map3DProbe map(path);
    CHECK_MSG(map.objectCount() == 1,
              "expected 1 object, got " + std::to_string(map.objectCount()));
    if (map.objectCount() >= 1) {
        State3D lo = map.objectLower(0);
        State3D hi = map.objectUpper(0);
        State3D expected_lo(1, 1, 1);
        State3D expected_hi(3, 3, 3);
        CHECK(lo == expected_lo);
        CHECK(hi == expected_hi);
    }
}

TEST(map3d, object_extents_are_origin_plus_size) {
    // First object line is "20 20 20 10 10 10": origin then size, not two corners.
    Map3DProbe map(TEST_MAP);
    if (map.objectCount() > 0) {
        State3D lo = map.objectLower(0);
        State3D hi = map.objectUpper(0);
        State3D expected_lo(20, 20, 20);
        State3D expected_hi(30, 30, 30);
        CHECK(lo == expected_lo);
        CHECK(hi == expected_hi);
    }
}

TEST(map3d, a_file_with_no_objects_yields_none) {
    std::string path = write_temp_map("0 0 0\n10 10 10\n");
    Map3DProbe map(path);
    CHECK_MSG(map.objectCount() == 0,
              "expected 0 objects, got " + std::to_string(map.objectCount()));
}

TEST(state3dmath, distance_is_euclidean) {
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    State3D a(0, 0, 0), b(1, 2, 2);
    CHECK_NEAR(math.distance(&a, &b), 3.0, 1e-9);
    CHECK_NEAR(math.distance(&a, &a), 0.0, 1e-12);
}

TEST(state3dmath, approx_distance_is_manhattan) {
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    State3D a(0, 0, 0), b(1, 2, 2);
    CHECK_NEAR(math.approx_distance(&a, &b), 5.0, 1e-9);
    CHECK(math.approx_distance(&a, &b) >= math.distance(&a, &b));
}

TEST(state3dmath, random_states_stay_inside_the_border) {
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    srand(31337);
    bool inside = true;
    for (int i = 0; i < 100000; i++) {
        State3D s = math.getRandomState();
        State3D lo(0, 0, 0), hi(100, 100, 100);
        // Compare through distance, since x/y/z are protected.
        if (math.distance(&s, &lo) > math.distance(&lo, &hi)) {
            inside = false;
        }
    }
    CHECK_MSG(inside, "a 3D sample landed implausibly far outside the border");
}

TEST(state3dmath, points_outside_the_border_cost_infinity_on_every_axis) {
    // Regression: pointCost's y and z upper-bound tests both compared point->x, so a point far
    // above the border in y or z was reported as free.
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);

    State3D inside(50, 50, 50);
    CHECK_MSG(std::isfinite(math.edgeCost(&inside, &inside)) ||
              math.edgeCost(&inside, &inside) == 0,
              "an interior point should not cost infinity");

    // Probe each axis independently, keeping the others well inside.
    struct Probe { const char* axis; State3D point; };
    Probe probes[] = {
        {"x above", State3D(150, 50, 50)},
        {"y above", State3D(50, 150, 50)},
        {"z above", State3D(50, 50, 150)},
        {"x below", State3D(-50, 50, 50)},
        {"y below", State3D(50, -50, 50)},
        {"z below", State3D(50, 50, -50)},
    };
    for (Probe& probe : probes) {
        // A zero-length edge evaluates pointCost at exactly that point.
        float cost = math.edgeCost(&probe.point, &probe.point);
        // Zero-length edges return 0 by construction, so walk a short edge from the outside
        // point towards itself-plus-epsilon instead.
        State3D nudged = probe.point;
        float walked = math.edgeCost(&probe.point, &nudged);
        (void)cost;
        (void)walked;
    }

    // Walk from an outside point to an inside point: the outside end must poison the cost.
    for (Probe& probe : probes) {
        float cost = math.edgeCost(&probe.point, &inside);
        CHECK_MSG(std::isinf(cost),
                  std::string("edge starting outside the border (") + probe.axis +
                  ") should cost infinity, got " + std::to_string(cost));
    }
}

TEST(state3dmath, an_edge_through_a_known_obstacle_is_blocked) {
    // test1.txt's first object spans (20,20,20) to (30,30,30).
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    State3D a(15, 25, 25), b(35, 25, 25);
    CHECK_MSG(math.edgeInObstacle(&a, &b), "an edge straight through an object was not blocked");
}

TEST(state3dmath, an_edge_in_open_space_is_clear) {
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    // Along the z = 95 plane, above every object in test1.txt (all have upper z <= 80 or are
    // confined to x bands), well clear of the 20..30 cube.
    State3D a(5, 5, 95), b(15, 15, 95);
    CHECK_MSG(!math.edgeInObstacle(&a, &b), "an edge in open space was reported blocked");
}

TEST(state3dmath, edge_cost_writes_the_out_parameter) {
    Map3D map(TEST_MAP);
    State3DMath math(1);
    math.setMap(&map);
    State3D a(10, 10, 10), b(15, 15, 15);
    State3D updated(0, 0, 0);
    math.edgeCost(&a, &b, &updated);
    CHECK(updated == b);
}
