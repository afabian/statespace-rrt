#include "status.h"

#include <atomic>
#include <chrono>
#include <cstdio>
#include <mutex>
#include <thread>
#include <sys/ioctl.h>
#include <unistd.h>

using namespace std::chrono;

namespace {

// How often the line is rewritten.  Once a second is slow enough that the terminal is not doing
// the work and fast enough that a phase never looks stalled.
const milliseconds REDRAW_INTERVAL(1000);

const int FALLBACK_COLUMNS = 80;

std::atomic<bool> status_on(false);
std::atomic<long> units_done(0);

// Everything below is written only under draw_lock.  units_done is separate because advancing is
// on the caller's hot path and must not contend on a mutex.
std::mutex draw_lock;
std::string scenario_name = "";
std::string operation_name = "";
long units_total = 0;
std::function<std::string()> detail_provider;
steady_clock::time_point phase_started;
size_t last_drawn_width = 0;

// Whether a phase is running.  The ticker below redraws only while one is, so that a line erased
// by status_finish stays erased and does not reappear over the results.
bool phase_active = false;

// When the next redraw becomes due, on the steady clock.  Atomic and read before the mutex so
// that the common case on the caller's hot path is an add, a clock read and a load, with no lock
// operation at all.
std::atomic<long long> next_draw_ns(0);

long long steady_now_ns() {
    return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

// Progress at the previous redraw, for estimating the current rate rather than the average one.
// Work per unit is not constant: sampling slows as the tree grows, because finding the nearest
// node is a scan over it, so an average across the whole phase promises a finish it then misses.
long units_at_last_draw = 0;
long long last_draw_ns = 0;
double smoothed_rate_per_s = 0;

int terminal_columns() {
    struct winsize size;
    int columns = FALLBACK_COLUMNS;
    if (ioctl(STDERR_FILENO, TIOCGWINSZ, &size) == 0 && size.ws_col > 20) {
        columns = size.ws_col;
    }
    return columns;
}

std::string format_seconds(double seconds) {
    char buffer[32];
    if (seconds < 60.0) {
        snprintf(buffer, sizeof(buffer), "%.1fs", seconds);
    }
    else if (seconds < 3600.0) {
        snprintf(buffer, sizeof(buffer), "%dm%02ds", (int)(seconds / 60), (int)seconds % 60);
    }
    else {
        snprintf(buffer, sizeof(buffer), "%dh%02dm", (int)(seconds / 3600),
                 (int)(seconds / 60) % 60);
    }
    return std::string(buffer);
}

std::string format_count(long value) {
    char buffer[32];
    snprintf(buffer, sizeof(buffer), "%ld", value);
    return std::string(buffer);
}

// Writes the line and blanks whatever of the previous one was longer, leaving the cursor back at
// column 0 so the next write starts in the same place.  Caller holds draw_lock.
void draw_locked(const std::string& text) {
    fputc('\r', stderr);
    fwrite(text.data(), 1, text.size(), stderr);
    for (size_t i = text.size(); i < last_drawn_width; i++) {
        fputc(' ', stderr);
    }
    fputc('\r', stderr);
    fflush(stderr);
    last_drawn_width = text.size();
}

// Caller holds draw_lock.
void compose_and_draw_locked() {
    steady_clock::time_point now = steady_clock::now();
    double elapsed_s = duration_cast<milliseconds>(now - phase_started).count() / 1000.0;
    long done = units_done.load(std::memory_order_relaxed);

    long long now_ns = steady_now_ns();
    if (last_draw_ns > 0 && now_ns > last_draw_ns && done > units_at_last_draw) {
        double window_s = (double)(now_ns - last_draw_ns) / 1e9;
        double rate_per_s = (double)(done - units_at_last_draw) / window_s;
        smoothed_rate_per_s = smoothed_rate_per_s > 0
                            ? smoothed_rate_per_s * 0.4 + rate_per_s * 0.6
                            : rate_per_s;
    }
    units_at_last_draw = done;
    last_draw_ns = now_ns;

    // What is being done and how far through it we are.
    std::string head = scenario_name;
    if (!operation_name.empty()) {
        head += head.empty() ? "" : "  ";
        head += operation_name;
    }
    if (units_total > 0) {
        long shown = done > units_total ? units_total : done;
        head += "  " + format_count(shown) + "/" + format_count(units_total);
        head += "  " + format_count((long)(100.0 * shown / units_total)) + "%";
    }
    else if (done > 0) {
        head += "  " + format_count(done);
    }

    std::string tail = "  " + format_seconds(elapsed_s);

    std::string detail = "";
    if (detail_provider) {
        detail = detail_provider();
    }

    // An estimate is worth showing only once there is enough of the phase behind us to base one on,
    // and not at all once it is finished.
    std::string eta = "";
    if (units_total > 0 && done < units_total && smoothed_rate_per_s > 0 && elapsed_s > 1.0) {
        double remaining_s = (double)(units_total - done) / smoothed_rate_per_s;
        eta = " eta " + format_seconds(remaining_s);
    }

    // The line must not wrap: a wrapped line leaves the cursor on a second row, and the carriage
    // return then rewrites only that row and leaves the first behind as debris.  Rather than cut
    // the text at the margin, which lops the end off whichever field happens to be last, the
    // optional fields come off whole, widest first.
    size_t limit = (size_t)terminal_columns() - 1;
    std::string line = head + (detail.empty() ? "" : "  " + detail) + tail + eta;
    if (line.size() > limit) {
        line = head + tail + eta;
    }
    if (line.size() > limit) {
        line = head + tail;
    }
    if (line.size() > limit) {
        line.resize(limit);
    }

    next_draw_ns.store(steady_now_ns() + duration_cast<nanoseconds>(REDRAW_INTERVAL).count(),
                       std::memory_order_relaxed);
    draw_locked(line);
}

void redraw_if_due() {
    if (steady_now_ns() >= next_draw_ns.load(std::memory_order_relaxed)) {
        std::unique_lock<std::mutex> hold(draw_lock, std::try_to_lock);
        if (hold.owns_lock() && phase_active
         && steady_now_ns() >= next_draw_ns.load(std::memory_order_relaxed)) {
            compose_and_draw_locked();
        }
    }
}

// Redraws on a timer as well as on progress, so the elapsed time keeps moving through a step that
// reports nothing: one long rewiring pass, or the wait on ffmpeg while it stitches the frames.
// Without it the line freezes for exactly the stretches where a reader most wants to know the
// program is still alive.
class Ticker {

public:
    void start() {
        bool was_started = false;
        if (started.compare_exchange_strong(was_started, true)) {
            worker = std::thread([this]() { this->loop(); });
        }
    }

    ~Ticker() {
        stopping.store(true, std::memory_order_relaxed);
        if (worker.joinable()) {
            worker.join();
        }
    }

private:
    void loop() {
        // Two atomic flags and a short sleep, rather than a mutex and a condition variable: the
        // thread has nothing to wait on, only a deadline to check, and the lock the first version
        // held across its wait was double-locked by the destructor at exit, which ThreadSanitizer
        // reported along with the race on the stop flag that followed from it.
        while (!stopping.load(std::memory_order_relaxed)) {
            // Well inside the redraw interval, so a redraw that falls due mid-sleep is not held
            // back by much of another one, and short enough that exiting is not perceptibly
            // delayed by waiting for this thread to notice.
            std::this_thread::sleep_for(milliseconds(50));
            redraw_if_due();
        }
    }

    std::thread worker;
    std::atomic<bool> started{false};
    std::atomic<bool> stopping{false};

};

// Function-local so it is constructed on first use and destroyed at exit, which joins the thread
// without the caller having to remember to.
Ticker& ticker() {
    static Ticker instance;
    return instance;
}

}

void status_enable(bool enabled) {
    bool on = enabled && isatty(STDERR_FILENO) != 0;
    status_on.store(on, std::memory_order_relaxed);
    if (on) {
        ticker().start();
    }
}

void status_begin(const std::string& scenario) {
    if (status_on.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> hold(draw_lock);
        scenario_name = scenario;
        operation_name = "";
        units_total = 0;
        detail_provider = nullptr;
        units_done.store(0, std::memory_order_relaxed);
        phase_started = steady_clock::now();
        next_draw_ns.store(0, std::memory_order_relaxed);
        units_at_last_draw = 0;
        last_draw_ns = 0;
        smoothed_rate_per_s = 0;
    }
}

void status_phase(const std::string& operation, long total_units) {
    if (status_on.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> hold(draw_lock);
        operation_name = operation;
        units_total = total_units < 0 ? 0 : total_units;
        detail_provider = nullptr;
        units_done.store(0, std::memory_order_relaxed);
        phase_started = steady_clock::now();
        units_at_last_draw = 0;
        last_draw_ns = 0;
        smoothed_rate_per_s = 0;
        phase_active = true;
        compose_and_draw_locked();
    }
}

void status_advance(long units) {
    if (status_on.load(std::memory_order_relaxed)) {
        units_done.fetch_add(units, std::memory_order_relaxed);

        // The lock is reached only on the call that finds a redraw due, and a second thread
        // arriving at the same moment either fails the try or sees the refreshed deadline.
        redraw_if_due();
    }
}

void status_detail(std::function<std::string()> provider) {
    if (status_on.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> hold(draw_lock);
        detail_provider = provider;
    }
}

void status_clear() {
    if (status_on.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> hold(draw_lock);
        if (last_drawn_width > 0) {
            draw_locked("");
            last_drawn_width = 0;
        }
        // Due again at once, so the line comes back under whatever the caller is about to print
        // rather than waiting out the rest of the interval.
        next_draw_ns.store(0, std::memory_order_relaxed);
    }
}

void status_finish() {
    if (status_on.load(std::memory_order_relaxed)) {
        std::lock_guard<std::mutex> hold(draw_lock);
        if (last_drawn_width > 0) {
            draw_locked("");
            last_drawn_width = 0;
        }
        phase_active = false;
        operation_name = "";
        units_total = 0;
        detail_provider = nullptr;
    }
}
