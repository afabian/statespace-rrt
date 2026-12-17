#include "test_framework.h"

#include "utils.h"

#include <cstdio>
#include <string>
#include <sys/stat.h>

TEST(utils, min_and_max_pick_the_right_value) {
    CHECK_EQ(min(3, 7), 3);
    CHECK_EQ(max(3, 7), 7);
    CHECK_NEAR(min(1.5f, -2.5f), -2.5f, 1e-9);
    CHECK_NEAR(max(1.5, -2.5), 1.5, 1e-9);
    CHECK_EQ(min(4, 4), 4);
}

TEST(utils, minmax_clamps_to_the_range) {
    CHECK_NEAR(minmax(5.0f, 0.0f, 10.0f), 5.0f, 1e-9);
    CHECK_NEAR(minmax(-1.0f, 0.0f, 10.0f), 0.0f, 1e-9);
    CHECK_NEAR(minmax(11.0f, 0.0f, 10.0f), 10.0f, 1e-9);
    CHECK_NEAR(minmax(0.0, 0.0, 10.0), 0.0, 1e-12);
    CHECK_NEAR(minmax(10.0, 0.0, 10.0), 10.0, 1e-12);
}

TEST(utils, sign_splits_at_zero) {
    CHECK_NEAR(sign(-0.5f), -1.0f, 1e-9);
    CHECK_NEAR(sign(0.5f), 1.0f, 1e-9);
    CHECK_EQ(sign(-3), -1);
    CHECK_EQ(sign(3), 1);
    // Zero is treated as positive by this implementation; pinned so a change is deliberate.
    CHECK_EQ(sign(0), 1);
    CHECK_NEAR(sign(0.0f), 1.0f, 1e-9);
}

TEST(utils, mkpath_creates_nested_directories) {
    std::string base = "/tmp/rrt_mkpath_test";
    std::string deep = base + "/a/b/c";
    // Clean up anything a previous run left behind.
    system(("rm -rf " + base).c_str());

    int rc = mkpath(deep.c_str(), S_IRWXU);
    CHECK_EQ(rc, 0);

    struct stat sb;
    CHECK_MSG(stat(deep.c_str(), &sb) == 0, "mkpath did not create the full path");
    if (stat(deep.c_str(), &sb) == 0) {
        CHECK_MSG(S_ISDIR(sb.st_mode), "mkpath created something that is not a directory");
    }

    // Re-running on an existing path is a no-op, not an error.
    CHECK_EQ(mkpath(deep.c_str(), S_IRWXU), 0);

    system(("rm -rf " + base).c_str());
}

TEST(utils, mkpath_rejects_a_null_path) {
    CHECK_EQ(mkpath(nullptr, S_IRWXU), 1);
}

TEST(utils, mkpath_handles_a_long_path) {
    // Regression: this used to strcpy into a fixed char[1024] with no length check.
    std::string base = "/tmp/rrt_mkpath_long";
    system(("rm -rf " + base).c_str());
    std::string path = base;
    for (int i = 0; i < 40; i++) {
        path += "/segment_" + std::to_string(i) + "_padding_to_make_this_path_long";
    }
    CHECK(path.size() > 1024);
    // Depth limits mean this may legitimately fail; what must not happen is a buffer overrun,
    // which the sanitizer build catches.
    mkpath(path.c_str(), S_IRWXU);
    system(("rm -rf " + base).c_str());
}
