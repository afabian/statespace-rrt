#include "utils.h"

#include <cstring>
#include <cerrno>
#include <string>
#include <libgen.h>
#include <atomic>
#include <cstdlib>

int mkpath(const char* dir, mode_t mode) {
    struct stat sb;

    if (!dir) {
        errno = EINVAL;
        return 1;
    }

    if (!stat(dir, &sb))
        return 0;

    // dirname() may modify its argument, so it gets a copy.  std::string rather than a fixed
    // buffer because the previous strcpy into char[1024] had no length check.
    std::string dircopy(dir);
    mkpath(dirname(&dircopy[0]), mode);

#ifdef __MINGW32__
    return mkdir(dir);
#else
    return mkdir(dir, mode);
#endif

}

namespace {
    // Atomic rather than a plain bool.  It is only written while every worker is joined, so in
    // practice no thread could observe a torn or stale value, but a plain bool written by one
    // thread and read by others is still a data race by the letter of the memory model, and that
    // is not a thing to leave resting on an invariant a later change could break.
    std::atomic<bool> rrt_random_parallel(false);
    unsigned int rrt_random_base_seed = 1;
    std::atomic<unsigned int> rrt_random_next_thread(0);

    // xorshift32: small, fast, and good enough for choosing sample positions.  One state per
    // thread, so no two threads share a sequence.
    thread_local unsigned int rrt_random_state = 0;
}

void rrt_random_begin_parallel_phase(unsigned int base_seed) {
    rrt_random_base_seed = base_seed;
    rrt_random_next_thread.store(0);
    rrt_random_parallel.store(true, std::memory_order_relaxed);
}

void rrt_random_end_parallel_phase() {
    rrt_random_parallel.store(false, std::memory_order_relaxed);
}

int rrt_random() {
    int value = 0;
    if (rrt_random_parallel.load(std::memory_order_relaxed)) {
        if (rrt_random_state == 0) {
            // Seeded on first use by each thread.  The ordinal keeps the sequences apart; which
            // thread gets which ordinal is itself timing dependent, which is fine because a
            // parallel run is not reproducible regardless.
            unsigned int ordinal = rrt_random_next_thread.fetch_add(1);
            rrt_random_state = (rrt_random_base_seed + 1) * 2654435761u + ordinal * 40503u;
            if (rrt_random_state == 0) {
                rrt_random_state = 1;
            }
        }
        rrt_random_state ^= rrt_random_state << 13;
        rrt_random_state ^= rrt_random_state >> 17;
        rrt_random_state ^= rrt_random_state << 5;
        value = (int)(rrt_random_state & (unsigned int)RAND_MAX);
    }
    else {
        value = rand();
    }
    return value;
}
