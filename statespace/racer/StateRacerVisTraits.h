#ifndef STATERACERVISTRAITS_H
#define STATERACERVISTRAITS_H

#include "StateRacer.h"
#include "../../vis/VisTraits.h"

#include <cmath>
#include <vector>

// How a racer run is described to the viewer.  Two things make it more than the 2D case: a node
// carries a speed and a heading as well as a position, and a transition is a constant-control arc
// rather than a line, so the geometry has to come from the plug-in's own simulator.
template <>
struct VisTraits<StateRacer> {

    static const char* name() { return "racer"; }

    static void describe(VisData& data) {
        data.meta["axis_x_label"] = "x";
        data.meta["axis_y_label"] = "y";
        // The car's y grows upward, unlike the 2D and floater plots, so the viewer draws larger y
        // higher up the window and the coordinate readout keeps showing the state's own y.
        data.meta["plot_y_up"] = "1";

        VisField speed;
        speed.name = "v";
        speed.unit = "units/s";
        speed.kind = "speed";
        data.fields.push_back(speed);

        VisField heading;
        heading.name = "h";
        heading.unit = "rad";
        heading.kind = "angle_rad";
        data.fields.push_back(heading);
    }

    static void plane(const StateRacer& state, float* x, float* y, float* z) {
        *x = (float)state.x;
        *y = (float)state.y;
        *z = 0.0f;
    }

    static void values(const StateRacer& state, float* out) {
        out[0] = (float)state.v;
        out[1] = (float)state.h;
    }

    template <class StateMath>
    static void scene(StateMath*, VisData&) {}

    // edgePath integrates the stored controls forward and samples the result, so the last point is
    // where the car actually ends up.  That is deliberately not snapped to the child node: the two
    // differ, because the transition table is consulted by cell rather than exactly, and seeing
    // the gap is the point of plotting the real arc instead of a chord.
    template <class StateMath>
    static void edgeGeometry(StateMath* math, const StateRacer& parent, const StateRacer& child,
                             int samples, std::vector<float>& out_xy) {
        StateRacer source = parent;
        StateRacer dest = child;
        std::vector<StateRacer> path((size_t)samples);

        out_xy.push_back((float)parent.x);
        out_xy.push_back((float)parent.y);

        bool solved = math->edgePath(&source, &dest, path.data(), samples);
        for (int i = 0; solved && i < samples; i++) {
            if (!std::isfinite(path[(size_t)i].x) || !std::isfinite(path[(size_t)i].y)) {
                solved = false;
            }
        }

        if (solved) {
            for (int i = 0; i < samples; i++) {
                out_xy.push_back((float)path[(size_t)i].x);
                out_xy.push_back((float)path[(size_t)i].y);
            }
        }
        else {
            out_xy.push_back((float)child.x);
            out_xy.push_back((float)child.y);
        }
    }

};

#endif
