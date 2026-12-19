#ifndef STATE3DVISTRAITS_H
#define STATE3DVISTRAITS_H

#include "State3D.h"
#include "../../vis/VisTraits.h"

#include <vector>

// How a 3D run is described to the viewer.  This is the only state space with three coordinates and
// the only one whose map is geometry rather than an image: the obstacles are axis-aligned boxes, so
// they are handed over as boxes and the viewer draws them rather than sampling a picture of them.
template <>
struct VisTraits<State3D> {

    static const char* name() { return "3d"; }

    static void describe(VisData& data) {
        data.meta["axis_x_label"] = "x";
        data.meta["axis_y_label"] = "y";
        data.meta["axis_z_label"] = "z";
        // Three coordinates per node and per edge point, which is what makes the viewer give this
        // run an orbit camera rather than a pan-and-zoom one.
        data.dimensions = 3;
        data.setMetaNumber("dimensions", 3);
    }

    static void plane(const State3D& state, float* x, float* y, float* z) {
        *x = (float)state.x;
        *y = (float)state.y;
        *z = (float)state.z;
    }

    static void values(const State3D&, float*) {}

    // The obstacles.  State3DMath exposes them rather than the viewer reaching through to the map.
    template <class StateMath>
    static void scene(StateMath* math, VisData& data) {
        math->getObstacleBoxes(&data.boxes);
    }

    // Transitions are straight lines in 3D: the cost is the length and nothing curves.
    template <class StateMath>
    static void edgeGeometry(StateMath*, const State3D& parent, const State3D& child,
                             int, std::vector<float>& out_xyz) {
        visAppendChord3((float)parent.x, (float)parent.y, (float)parent.z,
                        (float)child.x, (float)child.y, (float)child.z, out_xyz);
    }

};

#endif
