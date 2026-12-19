#ifndef STATE2DVISTRAITS_H
#define STATE2DVISTRAITS_H

#include "State2D.h"
#include "../../vis/VisTraits.h"

// How a 2D run is described to the viewer.  This is the simple case and is worth reading first:
// the state is already the plot, there is nothing to publish beyond the cost the common layer
// records for every state space, and a transition is the straight line between its endpoints.
template <>
struct VisTraits<State2D> {

    static const char* name() { return "2d"; }

    static void describe(VisData& data) {
        data.meta["axis_x_label"] = "x";
        data.meta["axis_y_label"] = "y";
    }

    static void plane(const State2D& state, float* x, float* y, float* z) {
        *x = (float)state.x;
        *y = (float)state.y;
        *z = 0.0f;
    }

    static void values(const State2D&, float*) {}

    // The map is an image, so there is no geometry to add.
    template <class StateMath>
    static void scene(StateMath*, VisData&) {}

    template <class StateMath>
    static void edgeGeometry(StateMath*, const State2D& parent, const State2D& child,
                             int, std::vector<float>& out_xy) {
        visAppendChord((float)parent.x, (float)parent.y, (float)child.x, (float)child.y, out_xy);
    }

};

#endif
