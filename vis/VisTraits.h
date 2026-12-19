#ifndef VISTRAITS_H
#define VISTRAITS_H

#include "RRTVisFile.h"
#include <vector>

// The state-space half of the exporter.  The engine walks the graph and knows nothing about what
// a state means; this says where a node of a particular state space sits on a 2D plot, what else
// is worth recording about it, and what shape the transition into it traces.
//
// A specialization provides:
//
//   static const char* name()
//       Which viewer extension to attach: "2d", "racer", "floater".
//
//   static void describe(VisData& data)
//       Declares the per-node fields in data.fields and any scenario metadata the viewer needs,
//       notably axis_x_label and axis_y_label.  Called once, before any node is visited.
//
//   static void plane(const State& state, float* x, float* y, float* z)
//       The node's position in the plot.  Not always the state's own coordinates: floater plots
//       time across.  A two-dimensional state space writes zero to z, and the viewer's camera for
//       such a run ignores it.
//
//   static void values(const State& state, float* out)
//       One float per declared field, in declaration order.
//
//   template <class StateMath>
//   static void scene(StateMath* math, VisData& data)
//       Adds the fixed geometry a run should be drawn against, for a state space whose map is
//       geometry rather than an image: 3D fills data.boxes with its obstacles.  The ones with an
//       image map have nothing to add and leave this empty.
//
//   template <class StateMath>
//   static void edgeGeometry(StateMath* math, const State& parent, const State& child,
//                            int samples, std::vector<float>& out_xy)
//       Appends the shape of the transition from parent to child as interleaved plot x,y, first
//       point on parent.  A state space whose transitions are straight appends the two endpoints
//       and ignores samples.  It is a member template because each plug-in's path solver has its
//       own signature, so only the trait can call it.
//
//       The last point is wherever that solver ends, which is NOT required to be the child.  The
//       two differ in racer, and drawing where the vehicle really arrives rather than where the
//       node claims it arrived is the reason the geometry is exported at all.
//
// There is deliberately no primary definition.  A state space that has not been taught to export
// fails to compile where it is exported, rather than quietly producing a file with no geometry.
template <class State>
struct VisTraits;

// Appends the two endpoints of a straight transition.  Shared by every trait whose edges are
// line segments, which is all of them except the ones that integrate a vehicle model.
inline void visAppendChord(float parent_x, float parent_y, float child_x, float child_y,
                           std::vector<float>& out_xy) {
    out_xy.push_back(parent_x);
    out_xy.push_back(parent_y);
    out_xy.push_back(child_x);
    out_xy.push_back(child_y);
}

// The same for a run with three coordinates per point.
inline void visAppendChord3(float parent_x, float parent_y, float parent_z,
                            float child_x, float child_y, float child_z,
                            std::vector<float>& out_xyz) {
    out_xyz.push_back(parent_x);
    out_xyz.push_back(parent_y);
    out_xyz.push_back(parent_z);
    out_xyz.push_back(child_x);
    out_xyz.push_back(child_y);
    out_xyz.push_back(child_z);
}

#endif
