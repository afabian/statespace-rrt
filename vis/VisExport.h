#ifndef VISEXPORT_H
#define VISEXPORT_H

#include "RRTVisFile.h"
#include "VisTraits.h"
#include "../RRT.h"

#include <string>

// How the run's map image lines up with the plot, and where to put the file.  The affine is given
// here rather than read from the Map because each Map class keeps its own convention private:
// 2D and floater index rows top-down, racer flips them, and only the scenario knows which.
struct VisExportOptions {
    std::string path = "";              // output .rrtvis file
    std::string scenario = "";          // free text, shown in the viewer title
    std::string map_png = "";           // embedded if it loads; omitted with a warning if not

    // Plot coordinates of image pixel (0,0), and plot units per pixel column and row.  A negative
    // step flips that axis, which is how racer's +y-up map is described.
    float map_origin_x = 0;
    float map_origin_y = 0;
    float map_step_x = 1;
    float map_step_y = 1;

    // Points per edge polyline, for state spaces that integrate a model.  2 is a straight chord.
    int edge_samples = 2;
};

// Writes the whole run: the map, every live node with its parent and cost, the geometry of every
// edge, and the final path.  Returns false with error set if the file could not be written; a map
// that fails to load is not an error, since the graph is still worth looking at.
template <class State, class StateMath, class Map>
bool visExport(RRT<State, StateMath, Map>* rrt, StateMath* state_math,
               const VisExportOptions& options, std::string* error);

#include "VisExport.tpp"

#endif
