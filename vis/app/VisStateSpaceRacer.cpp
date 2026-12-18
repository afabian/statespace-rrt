#include "VisStateSpace.h"

#include <cmath>
#include <cstdio>

namespace {

const double RAD_TO_DEG = 57.29577951308232;

// Over this much separation between where a transition really ends and where its node says it
// ends, the tree is no longer a path the car could drive.  One plot unit is one map pixel.
const double DRIFT_REPORT_UNITS = 1.0;

// Heading is measured from +y, clockwise towards +x, matching ModelRacer's integration.
void headingVector(double heading, double* dx, double* dy) {
    *dx = sin(heading);
    *dy = cos(heading);
}

// How far the exported arc for the transition into this node ends from the node itself.  Returns
// false when the node has no incoming geometry, which is the root and anything unattached.
bool transitionDrift(const VisData& data, int node, double* drift,
                     float* end_x, float* end_y) {
    bool found = false;
    if (node >= 0 && node < (int)data.edge_of_node.size()) {
        int32_t index = data.edge_of_node[(size_t)node];
        if (index >= 0 && index < (int32_t)data.edges.size()) {
            const VisEdge& edge = data.edges[(size_t)index];
            if (edge.point_count >= 2) {
                size_t last = ((size_t)edge.first_point + edge.point_count - 1) * 2;
                if (last + 1 < data.edge_points.size()) {
                    float x = data.edge_points[last];
                    float y = data.edge_points[last + 1];
                    double dx = x - data.nodes[(size_t)node].x;
                    double dy = y - data.nodes[(size_t)node].y;
                    *drift = sqrt(dx * dx + dy * dy);
                    *end_x = x;
                    *end_y = y;
                    found = true;
                }
            }
        }
    }
    return found;
}

// The racer's extra dimensions are a speed and a heading, and its transitions are constant-control
// arcs looked up in a table rather than solved exactly.  Both of those make for things worth
// showing that the common layer cannot know about: which way each node faces, and how far the arc
// that was actually simulated ends from the node it was recorded against.
class VisRacerExt : public VisStateSpaceExt {

public:
    const char* name() const override { return "racer"; }

    void describeNode(const VisData& data, int node, std::vector<std::string>& lines) const override {
        if (node < 0 || node >= (int)data.nodes.size()) {
            return;
        }

        char buffer[160];
        int speed_field = data.fieldIndex("v");
        int heading_field = data.fieldIndex("h");
        const float* values = data.fieldsOf(node);

        if (values != nullptr && heading_field >= 0) {
            double heading = values[heading_field];
            snprintf(buffer, sizeof(buffer), "heading: %.1f deg (%.4f rad)",
                     fmod(heading * RAD_TO_DEG, 360.0), heading);
            lines.push_back(buffer);
        }

        int parent = data.nodes[(size_t)node].parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            // Cost is cumulative time for this state space, so the difference across an edge is
            // how long the car spends on it.
            double duration = (double)data.nodes[(size_t)node].cost - data.nodes[(size_t)parent].cost;
            snprintf(buffer, sizeof(buffer), "edge duration: %.4f s", duration);
            lines.push_back(buffer);

            const float* parent_values = data.fieldsOf(parent);
            if (values != nullptr && parent_values != nullptr && heading_field >= 0) {
                double turn = (values[heading_field] - parent_values[heading_field]) * RAD_TO_DEG;
                snprintf(buffer, sizeof(buffer), "edge turn: %.2f deg", turn);
                lines.push_back(buffer);
                if (duration > 0) {
                    snprintf(buffer, sizeof(buffer), "yaw rate: %.2f deg/s", turn / duration);
                    lines.push_back(buffer);
                }
            }
            if (values != nullptr && parent_values != nullptr && speed_field >= 0 && duration > 0) {
                double accel = (values[speed_field] - parent_values[speed_field]) / duration;
                snprintf(buffer, sizeof(buffer), "mean accel: %.3f units/s2", accel);
                lines.push_back(buffer);
            }

            double drift = 0;
            float end_x = 0;
            float end_y = 0;
            if (transitionDrift(data, node, &drift, &end_x, &end_y)) {
                snprintf(buffer, sizeof(buffer), "transition drift: %.3f units", drift);
                lines.push_back(buffer);
                snprintf(buffer, sizeof(buffer), "  arc ends at %.2f, %.2f", end_x, end_y);
                lines.push_back(buffer);
            }
        }
    }

    void describeRun(const VisData& data, std::vector<std::string>& lines) const override {
        double total = 0;
        double worst = 0;
        int worst_node = -1;
        long counted = 0;
        long over = 0;

        for (size_t i = 0; i < data.nodes.size(); i++) {
            double drift = 0;
            float end_x = 0;
            float end_y = 0;
            if (transitionDrift(data, (int)i, &drift, &end_x, &end_y)) {
                counted++;
                total += drift;
                if (drift > DRIFT_REPORT_UNITS) over++;
                if (drift > worst) {
                    worst = drift;
                    worst_node = (int)i;
                }
            }
        }

        char buffer[200];
        if (counted > 0) {
            snprintf(buffer, sizeof(buffer), "transition drift: mean %.3f, max %.3f (node %d)",
                     total / (double)counted, worst, worst_node);
            lines.push_back(buffer);
            snprintf(buffer, sizeof(buffer), "  over %.0f unit: %ld of %ld edges (%.1f%%)",
                     DRIFT_REPORT_UNITS, over, counted, 100.0 * (double)over / (double)counted);
            lines.push_back(buffer);
        }

        long path_over = 0;
        double path_worst = 0;
        for (size_t i = 0; i < data.path.size(); i++) {
            double drift = 0;
            float end_x = 0;
            float end_y = 0;
            if (transitionDrift(data, data.path[i], &drift, &end_x, &end_y)) {
                if (drift > DRIFT_REPORT_UNITS) path_over++;
                if (drift > path_worst) path_worst = drift;
            }
        }
        if (!data.path.empty()) {
            snprintf(buffer, sizeof(buffer), "  on the final path: %ld over, worst %.3f",
                     path_over, path_worst);
            lines.push_back(buffer);
        }
    }

    int overlayCount() const override { return 2; }

    const char* overlayName(int index) const override {
        const char* names[] = { "Heading ticks", "Transition drift" };
        return index >= 0 && index < 2 ? names[index] : "";
    }

    const char* overlayHelp(int index) const override {
        const char* help[] = {
            "A tick from each node along its heading, so the direction the car faces is visible\n"
            "independently of the arc that got it there.",
            "A segment from where each transition's simulated arc really ends to the node it was\n"
            "recorded against.  Brighter means further.  A tree full of these is not a path the\n"
            "car can drive, however continuous the nodes look."
        };
        return index >= 0 && index < 2 ? help[index] : "";
    }

    void buildOverlay(const VisData& data, int index, double scale, VisGeometry& out) const override {
        if (index == 0) {
            buildHeadingTicks(data, scale, out);
        }
        else if (index == 1) {
            buildDrift(data, out);
        }
    }

private:
    void buildHeadingTicks(const VisData& data, double scale, VisGeometry& out) const {
        int heading_field = data.fieldIndex("h");
        if (heading_field < 0) {
            return;
        }
        out.reserveVertices(data.nodes.size() * 2);
        for (size_t i = 0; i < data.nodes.size(); i++) {
            const float* values = data.fieldsOf((int)i);
            if (values != nullptr) {
                double dx = 0;
                double dy = 0;
                headingVector(values[heading_field], &dx, &dy);
                out.segment(data.nodes[i].x, data.nodes[i].y,
                            (float)(data.nodes[i].x + dx * scale),
                            (float)(data.nodes[i].y + dy * scale),
                            visRGBA(90, 200, 255, 200));
            }
        }
    }

    void buildDrift(const VisData& data, VisGeometry& out) const {
        // Scaled against the worst drift in the run, so the brightest segments are the worst ones
        // here rather than relative to a threshold picked in advance.
        double worst = 0;
        for (size_t i = 0; i < data.nodes.size(); i++) {
            double drift = 0;
            float end_x = 0;
            float end_y = 0;
            if (transitionDrift(data, (int)i, &drift, &end_x, &end_y) && drift > worst) {
                worst = drift;
            }
        }
        if (!(worst > 0)) {
            return;
        }

        out.reserveVertices(data.nodes.size() * 2);
        for (size_t i = 0; i < data.nodes.size(); i++) {
            double drift = 0;
            float end_x = 0;
            float end_y = 0;
            if (transitionDrift(data, (int)i, &drift, &end_x, &end_y)) {
                double ratio = drift / worst;
                int level = (int)(60 + 195 * ratio);
                if (level > 255) level = 255;
                out.segment(end_x, end_y, data.nodes[i].x, data.nodes[i].y,
                            visRGBA(255, 255 - level, 40, 160 + level / 3));
            }
        }
    }

};

}

VisStateSpaceExt* visCreateRacerExt() {
    return new VisRacerExt();
}
