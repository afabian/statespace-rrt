#include "VisStateSpace.h"

#include <cmath>
#include <cstdio>

namespace {

// 3D is the state space whose map is geometry rather than an image, and the only one the viewer
// shows with an orbit camera.  What the common layer cannot say on its own is how a node sits
// relative to the obstacles: on a flat plot you can see that for yourself, but in a perspective
// view a node can look clear of a box and be inside it.
class Vis3DExt : public VisStateSpaceExt {

public:
    const char* name() const override { return "3d"; }

    void describeNode(const VisData& data, int node, std::vector<std::string>& lines) const override {
        if (node < 0 || node >= (int)data.nodes.size()) {
            return;
        }
        const VisNode& at = data.nodes[(size_t)node];

        char buffer[160];
        snprintf(buffer, sizeof(buffer), "z: %.4f", at.z);
        lines.push_back(buffer);

        int parent = at.parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            const VisNode& from = data.nodes[(size_t)parent];
            double length = sqrt((at.x - from.x) * (at.x - from.x)
                               + (at.y - from.y) * (at.y - from.y)
                               + (at.z - from.z) * (at.z - from.z));
            snprintf(buffer, sizeof(buffer), "edge length: %.4f", length);
            lines.push_back(buffer);
            double edge_cost = (double)at.cost - from.cost;
            snprintf(buffer, sizeof(buffer), "edge cost: %.4f", edge_cost);
            lines.push_back(buffer);
            // Cost is the length for a clear edge, so anything else means the two disagree.
            if (length > 0) {
                snprintf(buffer, sizeof(buffer), "cost per unit: %.4f", edge_cost / length);
                lines.push_back(buffer);
            }
        }

        // How much room the node has.  A node inside a box should not exist, so seeing one is
        // worth more than the number itself.
        double clearance = boxClearance(data, at.x, at.y, at.z);
        if (std::isfinite(clearance)) {
            if (clearance < 0) {
                snprintf(buffer, sizeof(buffer), "INSIDE an obstacle by %.4f", -clearance);
            }
            else {
                snprintf(buffer, sizeof(buffer), "clear of obstacles by %.4f", clearance);
            }
            lines.push_back(buffer);
        }
    }

    void describeRun(const VisData& data, std::vector<std::string>& lines) const override {
        char buffer[160];
        snprintf(buffer, sizeof(buffer), "obstacle boxes: %d", (int)(data.boxes.size() / 6));
        lines.push_back(buffer);

        long inside = 0;
        for (size_t i = 0; i < data.nodes.size(); i++) {
            if (boxClearance(data, data.nodes[i].x, data.nodes[i].y, data.nodes[i].z) < 0) {
                inside++;
            }
        }
        snprintf(buffer, sizeof(buffer), "nodes inside an obstacle: %ld", inside);
        lines.push_back(buffer);
    }

    int overlayCount() const override { return 1; }

    const char* overlayName(int index) const override {
        return index == 0 ? "Obstacle faces" : "";
    }

    const char* overlayHelp(int index) const override {
        return index == 0
            ? "A cross on each face of every obstacle box.  The wireframe alone can be hard to read\n"
              "end-on, where a box collapses to a rectangle and it stops being clear which way it\n"
              "extends."
            : "";
    }

    void buildOverlay(const VisData& data, int index, double, VisGeometry& out) const override {
        if (index != 0) {
            return;
        }
        const uint32_t FACE = visRGBA(90, 110, 140, 150);
        for (size_t at = 0; at + 5 < data.boxes.size(); at += 6) {
            float lo[3] = { data.boxes[at], data.boxes[at + 1], data.boxes[at + 2] };
            float hi[3] = { data.boxes[at + 3], data.boxes[at + 4], data.boxes[at + 5] };
            for (int axis = 0; axis < 3; axis++) {
                int u = (axis + 1) % 3;
                int v = (axis + 2) % 3;
                for (int side = 0; side < 2; side++) {
                    float a[3], b[3];
                    for (int i = 0; i < 3; i++) {
                        a[i] = lo[i];
                        b[i] = lo[i];
                    }
                    a[axis] = side ? hi[axis] : lo[axis];
                    b[axis] = a[axis];
                    // Both diagonals of this face.
                    a[u] = lo[u]; a[v] = lo[v];
                    b[u] = hi[u]; b[v] = hi[v];
                    out.segment(a[0], a[1], a[2], b[0], b[1], b[2], FACE);
                    a[u] = lo[u]; a[v] = hi[v];
                    b[u] = hi[u]; b[v] = lo[v];
                    out.segment(a[0], a[1], a[2], b[0], b[1], b[2], FACE);
                }
            }
        }
    }

private:
    // Signed distance to the nearest box surface: negative inside one, positive outside, and
    // infinite when the run carries no boxes at all.
    static double boxClearance(const VisData& data, double x, double y, double z) {
        double best = INFINITY;
        double point[3] = { x, y, z };

        for (size_t at = 0; at + 5 < data.boxes.size(); at += 6) {
            double gap[3];
            bool inside = true;
            for (int axis = 0; axis < 3; axis++) {
                double lo = data.boxes[at + axis];
                double hi = data.boxes[at + 3 + axis];
                // Distance outside this pair of faces, or the negative of the room to spare.
                gap[axis] = (point[axis] < lo) ? lo - point[axis]
                          : (point[axis] > hi) ? point[axis] - hi
                          : -((point[axis] - lo) < (hi - point[axis]) ? point[axis] - lo
                                                                     : hi - point[axis]);
                if (gap[axis] > 0) {
                    inside = false;
                }
            }

            double distance = 0;
            if (inside) {
                // Deepest penetration is the least negative gap, which is the nearest face.
                double nearest = gap[0];
                if (gap[1] > nearest) nearest = gap[1];
                if (gap[2] > nearest) nearest = gap[2];
                distance = nearest;
            }
            else {
                double sum = 0;
                for (int axis = 0; axis < 3; axis++) {
                    double outside = gap[axis] > 0 ? gap[axis] : 0;
                    sum += outside * outside;
                }
                distance = sqrt(sum);
            }

            if (distance < best) {
                best = distance;
            }
        }
        return best;
    }

};

}

VisStateSpaceExt* visCreate3DExt() {
    return new Vis3DExt();
}
