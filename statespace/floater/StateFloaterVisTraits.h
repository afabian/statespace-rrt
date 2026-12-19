#ifndef STATEFLOATERVISTRAITS_H
#define STATEFLOATERVISTRAITS_H

#include "StateFloater.h"
#include "../../vis/VisTraits.h"

#include <cmath>
#include <vector>

// How a floater run is described to the viewer.  The plot axes are the reason this trait exists:
// floater's state is (t, y, vy) and the horizontal axis is time, not a second position, so a
// viewer that assumed state x maps to plot x would draw the wrong picture.  Transitions come from
// the plug-in's motion solver, which makes them curves in the t-y plane.
template <>
struct VisTraits<StateFloater> {

    static const char* name() { return "floater"; }

    static void describe(VisData& data) {
        data.meta["axis_x_label"] = "t";
        data.meta["axis_y_label"] = "y";

        VisField velocity;
        velocity.name = "vy";
        velocity.unit = "units/s";
        velocity.kind = "speed";
        data.fields.push_back(velocity);
    }

    static void plane(const StateFloater& state, float* x, float* y, float* z) {
        *x = (float)state.t;
        *y = (float)state.y;
        *z = 0.0f;
    }

    static void values(const StateFloater& state, float* out) {
        out[0] = (float)state.vy;
    }

    template <class StateMath>
    static void scene(StateMath*, VisData&) {}

    template <class StateMath>
    static void edgeGeometry(StateMath* math, const StateFloater& parent, const StateFloater& child,
                             int samples, std::vector<float>& out_xy) {
        StateFloater source = parent;
        StateFloater dest = child;
        std::vector<float> time((size_t)samples);
        std::vector<float> position((size_t)samples);
        std::vector<float> accel((size_t)samples);

        math->edgePath(&source, &dest, time.data(), position.data(), accel.data(), samples);

        // An edge whose geometry the solver could not produce still has endpoints worth drawing.
        // Its cost is already INFINITY, so it is not on any path, but it is part of the tree.
        bool solved = true;
        for (int i = 0; i < samples; i++) {
            if (!std::isfinite(time[(size_t)i]) || !std::isfinite(position[(size_t)i])) {
                solved = false;
            }
        }

        if (solved) {
            for (int i = 0; i < samples; i++) {
                out_xy.push_back(time[(size_t)i]);
                out_xy.push_back(position[(size_t)i]);
            }
        }
        else {
            visAppendChord((float)parent.t, (float)parent.y, (float)child.t, (float)child.y, out_xy);
        }
    }

};

#endif
