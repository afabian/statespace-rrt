#include "VisStateSpace.h"

#include <cmath>
#include <cstdio>

namespace {

// Floater's horizontal axis is time, so a node's vertical velocity is a slope on the plot rather
// than a direction.  That is the one thing the common layer cannot read correctly on its own: a
// velocity drawn as an arrow would point somewhere meaningless, while drawn as a slope it lies
// along the curve the solver is about to follow.
class VisFloaterExt : public VisStateSpaceExt {

public:
    const char* name() const override { return "floater"; }

    void describeNode(const VisData& data, int node, std::vector<std::string>& lines) const override {
        if (node < 0 || node >= (int)data.nodes.size()) {
            return;
        }

        char buffer[160];
        int velocity_field = data.fieldIndex("vy");
        const float* values = data.fieldsOf(node);

        int parent = data.nodes[(size_t)node].parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            double duration = (double)data.nodes[(size_t)node].x - data.nodes[(size_t)parent].x;
            double travel = (double)data.nodes[(size_t)node].y - data.nodes[(size_t)parent].y;
            snprintf(buffer, sizeof(buffer), "edge duration: %.4f", duration);
            lines.push_back(buffer);
            snprintf(buffer, sizeof(buffer), "edge travel: %.4f", travel);
            lines.push_back(buffer);

            const float* parent_values = data.fieldsOf(parent);
            if (values != nullptr && parent_values != nullptr && velocity_field >= 0 && duration > 0) {
                double accel = (values[velocity_field] - parent_values[velocity_field]) / duration;
                snprintf(buffer, sizeof(buffer), "mean accel: %.4f", accel);
                lines.push_back(buffer);
                snprintf(buffer, sizeof(buffer), "mean velocity: %.4f", travel / duration);
                lines.push_back(buffer);
            }
        }
    }

    int overlayCount() const override { return 1; }

    const char* overlayName(int index) const override {
        return index == 0 ? "Velocity slopes" : "";
    }

    const char* overlayHelp(int index) const override {
        return index == 0
            ? "A short segment through each node with slope equal to its velocity.  Because the\n"
              "horizontal axis is time, that segment is the tangent of the trajectory, so a node\n"
              "whose tick does not line up with its edges is one the solver had to fight."
            : "";
    }

    void buildOverlay(const VisData& data, int index, double scale, VisGeometry& out) const override {
        int velocity_field = data.fieldIndex("vy");
        if (index != 0 || velocity_field < 0) {
            return;
        }

        out.reserveVertices(data.nodes.size() * 2);
        for (size_t i = 0; i < data.nodes.size(); i++) {
            const float* values = data.fieldsOf((int)i);
            if (values != nullptr && std::isfinite(values[velocity_field])) {
                // Half a tick each side, so the node sits in the middle of its own tangent.
                double half = scale * 0.5;
                out.segment((float)(data.nodes[i].x - half),
                            (float)(data.nodes[i].y - half * values[velocity_field]),
                            (float)(data.nodes[i].x + half),
                            (float)(data.nodes[i].y + half * values[velocity_field]),
                            visRGBA(255, 190, 70, 200));
            }
        }
    }

};

}

VisStateSpaceExt* visCreateFloaterExt() {
    return new VisFloaterExt();
}
