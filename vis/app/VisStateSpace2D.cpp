#include "VisStateSpace.h"

#include <cmath>
#include <cstdio>

namespace {

// 2D is the case the common layer already covers: a node is a position, an edge is the line
// between two of them, and the cost ramp needs no interpretation.  What is left worth saying is
// the relationship between an edge's length and what it cost, which is how the elevation variant's
// terrain penalty becomes visible: on flat ground cost per unit is the configured scale, and a
// climb shows up as a multiple of it.
class Vis2DExt : public VisStateSpaceExt {

public:
    const char* name() const override { return "2d"; }

    void describeNode(const VisData& data, int node, std::vector<std::string>& lines) const override {
        if (node < 0 || node >= (int)data.nodes.size()) {
            return;
        }
        int parent = data.nodes[(size_t)node].parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            double dx = data.nodes[(size_t)node].x - data.nodes[(size_t)parent].x;
            double dy = data.nodes[(size_t)node].y - data.nodes[(size_t)parent].y;
            double length = sqrt(dx * dx + dy * dy);
            double edge_cost = (double)data.nodes[(size_t)node].cost - data.nodes[(size_t)parent].cost;

            char buffer[128];
            snprintf(buffer, sizeof(buffer), "edge length: %.3f", length);
            lines.push_back(buffer);
            snprintf(buffer, sizeof(buffer), "edge cost: %.4f", edge_cost);
            lines.push_back(buffer);
            if (length > 0) {
                snprintf(buffer, sizeof(buffer), "cost per unit: %.4f", edge_cost / length);
                lines.push_back(buffer);
            }
        }
    }

};

}

VisStateSpaceExt* visCreate2DExt() {
    return new Vis2DExt();
}
