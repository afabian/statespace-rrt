#ifndef VISEXPORT_TPP
#define VISEXPORT_TPP

#include "VisPng.h"
#include "../status.h"

#include <cmath>
#include <iostream>
#include <unordered_map>

template <class State, class StateMath>
bool visExport(RRT<State, StateMath>* rrt, StateMath* state_math,
               const VisExportOptions& options, std::string* error) {

    typedef VisTraits<State> Traits;

    VisData data;
    Traits::describe(data);
    Traits::scene(state_math, data);
    data.field_stride = (uint32_t)data.fields.size();
    data.meta["statespace"] = Traits::name();
    data.meta["scenario"] = options.scenario;
    data.setMetaNumber("map_origin_x", options.map_origin_x);
    data.setMetaNumber("map_origin_y", options.map_origin_y);
    data.setMetaNumber("map_step_x", options.map_step_x);
    data.setMetaNumber("map_step_y", options.map_step_y);

    if (!options.map_png.empty()) {
        std::string map_error = "";
        if (!visLoadPngRGBA(options.map_png, &data.map_width, &data.map_height, &data.map_rgba, &map_error)) {
            // The graph is the point of the file; a map that will not load costs context, not the
            // export.  Say so rather than shipping a silently blank backdrop.
            std::cerr << "visExport: " << map_error << ", writing without a map image" << std::endl;
            data.map_width = 0;
            data.map_height = 0;
            data.map_rgba.clear();
        }
    }

    int samples = options.edge_samples < 2 ? 2 : options.edge_samples;

    // Every node the engine still holds, in list order, plus the goal, which lives outside the
    // graph so that a run which never reached it still has somewhere to record the attempt.
    std::unordered_map<const Node<State>*, int32_t> id_of;
    std::vector<Node<State>*> ordered;
    for (Node<State>* node = rrt->firstNode(); node != nullptr; node = node->next) {
        id_of[node] = (int32_t)ordered.size();
        ordered.push_back(node);
    }
    Node<State>* goal = rrt->goalNode();
    if (goal != nullptr && id_of.find(goal) == id_of.end()) {
        id_of[goal] = (int32_t)ordered.size();
        ordered.push_back(goal);
    }

    data.nodes.resize(ordered.size());
    data.node_fields.resize(ordered.size() * data.field_stride);

    for (size_t i = 0; i < ordered.size(); i++) {
        Node<State>* node = ordered[i];
        VisNode& out = data.nodes[i];
        out.id = (int32_t)i;
        out.cost = node->cost;
        Traits::plane(node->state, &out.x, &out.y, &out.z);
        if (data.field_stride > 0) {
            Traits::values(node->state, &data.node_fields[i * data.field_stride]);
        }

        typename std::unordered_map<const Node<State>*, int32_t>::const_iterator parent
            = id_of.find(node->parent);
        out.parent = parent == id_of.end() ? -1 : parent->second;
    }

    // Edge geometry is the slow part of an export: a state space that integrates a model runs its
    // solver once per edge, which at a few hundred thousand of them is worth reporting.
    status_phase("viewer file", (long)ordered.size());

    for (size_t i = 0; i < ordered.size(); i++) {
        status_advance(1);
        if (data.nodes[i].parent >= 0) {
            VisEdge edge;
            edge.node = (int32_t)i;
            edge.first_point = (uint32_t)(data.edge_points.size() / (size_t)data.dimensions);
            Traits::edgeGeometry(state_math,
                                 ordered[(size_t)data.nodes[i].parent]->state,
                                 ordered[i]->state,
                                 samples, data.edge_points);
            edge.point_count =
                (uint32_t)(data.edge_points.size() / (size_t)data.dimensions) - edge.first_point;
            if (edge.point_count >= 2) {
                data.edges.push_back(edge);
            }
            else {
                // A trait that produced nothing usable would otherwise leave a stub in the buffer
                // that no edge refers to.
                data.edge_points.resize((size_t)edge.first_point * (size_t)data.dimensions);
            }
        }
    }

    Node<State>* start = rrt->startNode();
    if (start != nullptr && id_of.find(start) != id_of.end()) {
        data.setMetaNumber("start_node", id_of[start]);
    }
    if (goal != nullptr) {
        data.setMetaNumber("goal_node", id_of[goal]);
        if (goal->parent != nullptr) {
            // Walk up from the goal and reverse, so the stored path reads start to goal.  The
            // bound is the node count: a cycle in the parent chain would otherwise hang the
            // exporter, and a graph big enough to matter is exactly where that is hardest to see.
            std::vector<int32_t> reversed;
            Node<State>* node = goal;
            size_t guard = 0;
            while (node != nullptr && guard <= ordered.size()) {
                typename std::unordered_map<const Node<State>*, int32_t>::const_iterator at
                    = id_of.find(node);
                if (at == id_of.end()) break;
                reversed.push_back(at->second);
                node = node->parent;
                guard++;
            }
            data.path.assign(reversed.rbegin(), reversed.rend());
        }
    }

    data.setMetaNumber("goal_cost", rrt->getGoalCost());
    data.setMetaNumber("node_count", rrt->getNodeCount());
    data.setMetaNumber("exported_nodes", (double)data.nodes.size());
    data.setMetaNumber("exported_edges", (double)data.edges.size());
    data.setMetaNumber("path_length", (double)data.path.size());

    bool saved = data.save(options.path, error);
    status_finish();
    return saved;
}

#endif
