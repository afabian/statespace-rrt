#ifndef VISAPP_H
#define VISAPP_H

#include "VisCamera.h"
#include "VisCanvas.h"
#include "VisStateSpace.h"
#include "../RRTVisFile.h"

#include <string>
#include <vector>

// What a node's colour is taken from.  Cost is the one that earns its keep: a tree coloured by
// cost shows at a glance which branches are cheap and where the expensive detours are, which is
// most of what reading an RRT result consists of.
enum VisColorMode {
    VIS_COLOR_FLAT = 0,
    VIS_COLOR_COST,
    VIS_COLOR_DEPTH,
    VIS_COLOR_FIELD
};

// Edges are polylines for state spaces that integrate a model, and two-point chords for the rest.
// Drawing every polyline point is right when the arcs are big enough on screen to tell apart and
// wasteful when the whole graph is a few hundred pixels across, so this is switchable and defaults
// to deciding per frame from the zoom.
enum VisEdgeDetail {
    VIS_EDGE_AUTO = 0,
    VIS_EDGE_ARCS,
    VIS_EDGE_CHORDS
};

const int VIS_MAX_OVERLAYS = 8;

class VisApp {

public:
    bool load(const std::string& filename, std::string* error);
    bool initGraphics(std::string* error);
    void shutdownGraphics();

    // One frame: the ImGui panels, then the plot.  Split because ImGui has to run before the view
    // rectangle is known, and the view rectangle is what the plot is drawn into.
    void buildUI();
    void render(int window_w, int window_h);

    // Returns true if the event was consumed by the plot rather than the UI.
    void handleWheel(float mouse_x, float mouse_y, float ticks);
    void handleDrag(float dx, float dy);
    void handleClick(float mouse_x, float mouse_y);
    void handleKey(int sdl_keycode);
    void setMousePosition(float x, float y, bool over_plot);
    // Drawable pixels per ImGui point.  Mouse positions and the panel width arrive in ImGui's
    // units while the plot is drawn in drawable pixels, and on a scaled display those differ.
    void setPixelScale(float scale);

    // Asks for the whole run to be framed on the next frame.  It cannot happen immediately,
    // because the view rectangle is only known once ImGui has laid the panel out, and fitting
    // against the default rectangle put the entire plot inside one pixel.
    void fitView();

    bool wantsQuit() const { return quit; }

private:
    void applyFit();
    void deriveTopology();
    void deriveRanges();
    void rebuildGraphGeometry();
    void rebuildPathGeometry();
    void rebuildSelectionGeometry();
    void rebuildMarkerGeometry();
    void rebuildBoxGeometry();
    // Appends one edge's stored geometry, reading two or three coordinates per point according to
    // the run.  Every caller went through the two-coordinate helper before, which silently dropped
    // the third and drew a three-dimensional tree flat.
    void appendEdge(VisGeometry& out, int32_t edge_index, uint32_t color) const;
    void rebuildOverlay(int index);
    void rebuildAllOverlays();

    uint32_t colorForNode(int node) const;
    double colorValue(int node) const;
    bool colorRange(double* low, double* high) const;

    int pickNode(float mouse_x, float mouse_y) const;
    void selectNode(int node);

    void uiLayers();
    void uiColor();
    void uiSelection();
    void uiRun();
    void uiHelp();
    void uiColorBar();

    VisData data;
    VisStateSpaceExt* ext = nullptr;
    VisCamera camera;
    VisCanvas canvas;

    VisMapTexture map_texture;
    VisVertexBuffer edge_arcs;
    VisVertexBuffer edge_chords;
    VisVertexBuffer node_points;
    VisVertexBuffer path_lines;
    VisVertexBuffer selection_lines;
    VisVertexBuffer marker_lines;
    VisVertexBuffer box_lines;
    VisVertexBuffer overlay_buffers[VIS_MAX_OVERLAYS];

    // Per-node topology the file does not carry, derived once on load.
    std::vector<int32_t> depth;
    std::vector<int32_t> child_count;
    std::vector<unsigned char> on_path;

    // The extension's run summary walks the whole graph, and the graph never changes, so it is
    // computed once rather than on every frame of the panel.
    std::vector<std::string> run_lines;

    double cost_low = 0;
    double cost_high = 1;
    std::vector<float> field_low;
    std::vector<float> field_high;
    int32_t depth_high = 1;

    // Layer switches.
    bool show_map = true;
    bool show_edges = true;
    bool show_nodes = true;
    bool show_path = true;
    bool show_markers = true;
    bool show_boxes = true;
    bool show_selection = true;
    unsigned char overlay_on[VIS_MAX_OVERLAYS] = { 0 };

    float map_opacity = 1.0f;
    float edge_alpha = 0.55f;
    float node_size = 2.5f;
    float path_width = 3.0f;
    float overlay_scale = 8.0f;
    bool overlay_scale_dirty = false;

    VisColorMode color_mode = VIS_COLOR_COST;
    VisEdgeDetail edge_detail = VIS_EDGE_AUTO;
    int color_field = 0;
    bool color_clamp_to_finite = true;
    bool geometry_dirty = true;

    bool fit_pending = true;
    int selected = -1;
    int hovered = -1;
    int goto_node = 0;

    float mouse_plot_x = 0;
    float mouse_plot_y = 0;
    bool mouse_over_plot = false;

    // The window size the last frame used, so picking can project through the same matrix the
    // renderer did rather than keeping its own idea of the transform.
    float window_width = 1;
    float window_height = 1;

    float panel_width = 340.0f;
    float pixel_scale = 1.0f;
    bool quit = false;

    // Reported in the run panel, because the edge count alone does not say whether the view is
    // showing every arc or the simplified form.
    size_t drawn_segments = 0;

};

#endif
