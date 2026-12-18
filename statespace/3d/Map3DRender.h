#ifndef MAP3DRENDER_H
#define MAP3DRENDER_H

#include "Map3D.h"

#include <string>

// Draws a run into a Map3D.  This used to live in the engine, which walked the tree and pushed it
// into whatever Map it had been given.  Every state space therefore had to implement seven drawing
// methods, and three of the four only did so because the engine insisted.  3D keeps a renderer
// because it is the one state space the interactive viewer cannot show: the viewer plots two
// dimensions, and the HTML scene Map3D writes is how a 3D run gets looked at.
//
// Templated on the engine type rather than including RRT.h, so the 3D state space does not depend
// on the engine at all; it only needs something that can be walked.
template <class Rrt>
void map3dRenderRun(Rrt* rrt, Map3D* map, const std::string& filename_prefix) {
    map->resetVis();

    for (auto* node = rrt->firstNode(); node != nullptr; node = node->next) {
        if (node->parent != nullptr) {
            map->addVisLine(&node->parent->state, &node->state, 0xffffffff);
        }
    }

    for (auto* node = rrt->firstNode(); node != nullptr; node = node->next) {
        map->addVisPoint(&node->state, 0x00006600, true);
    }

    auto* goal = rrt->goalNode();
    if (goal != nullptr && goal->parent != nullptr) {
        // Bounded by the node count: a cycle in the parent chain would otherwise spin here, and a
        // tree big enough for that to matter is exactly where it would be hardest to notice.
        auto* start = rrt->startNode();
        auto* node = goal;
        int guard = 0;
        while (node != start && node->parent != nullptr && guard <= rrt->getNodeCount()) {
            map->addVisLine(&node->parent->state, &node->state, 0x00ff0000);
            map->addGoalDetail(&node->parent->state, &node->state);
            node = node->parent;
            guard++;
        }
    }

    map->addDebugText(rrt->getDebugText());
    map->renderVis(filename_prefix);
}

#endif
