#ifndef VISSTATESPACE_H
#define VISSTATESPACE_H

#include "VisCanvas.h"
#include "../RRTVisFile.h"

#include <string>
#include <vector>

// The state-space half of the viewer.  Everything the common layer can do it does for every run:
// the map, the tree, the path, picking, the cost ramp, the layer toggles.  An extension adds only
// what needs to know what a state means.
//
// Three hooks, in rough order of how often they earn their keep:
//
//   describeNode   extra lines in the detail panel for one node, such as the speed and heading
//                  racer carries, or the acceleration floater's incoming edge implies
//   overlays       extra geometry the user can switch on, built in plot coordinates
//   describeRun    whole-run figures for the summary panel, including diagnostics that only make
//                  sense for one state space
//
// A run whose state space has no extension still displays; it just gets the common layer alone,
// which is what 2D wants and is the reason that extension is nearly empty.
class VisStateSpaceExt {

public:
    virtual ~VisStateSpaceExt() {}

    virtual const char* name() const = 0;

    virtual void describeNode(const VisData& data, int node, std::vector<std::string>& lines) const;
    virtual void describeRun(const VisData& data, std::vector<std::string>& lines) const;

    virtual int overlayCount() const;
    virtual const char* overlayName(int index) const;
    virtual const char* overlayHelp(int index) const;
    // Appends plot-space geometry for one overlay.  Called when the overlay is switched on or its
    // scale changes, not once per frame, so it can afford to walk the whole graph.  scale is the
    // user's size control in plot units, for overlays that draw a fixed-length mark per node.
    virtual void buildOverlay(const VisData& data, int index, double scale, VisGeometry& out) const;
    // Whether this overlay draws points rather than line segments.
    virtual bool overlayIsPoints(int index) const;

};

// Returns the extension matching the file's statespace key, or the fallback that provides the
// common layer alone.  The caller owns the result.
VisStateSpaceExt* visCreateStateSpaceExt(const std::string& statespace);

#endif
