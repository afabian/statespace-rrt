#include "VisApp.h"

#include "../../third_party/imgui/imgui.h"

#include <SDL2/SDL_keycode.h>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

// Five stops of a perceptually ordered ramp.  Any monotone ramp would do for ordering, but one
// that also changes lightness stays readable where the tree is dense enough that adjacent edges
// overlap, which is most of an RRT result.
uint32_t visRamp(double t) {
    const double stops[5][3] = {
        {  68,   1,  84 },
        {  59,  82, 139 },
        {  33, 145, 140 },
        {  94, 201,  98 },
        { 253, 231,  37 },
    };

    if (!(t > 0)) t = 0;
    if (t > 1) t = 1;

    double position = t * 4.0;
    int low = (int)position;
    if (low > 3) low = 3;
    double blend = position - low;

    int r = (int)(stops[low][0] + (stops[low + 1][0] - stops[low][0]) * blend);
    int g = (int)(stops[low][1] + (stops[low + 1][1] - stops[low][1]) * blend);
    int b = (int)(stops[low][2] + (stops[low + 1][2] - stops[low][2]) * blend);
    return visRGBA(r, g, b, 255);
}

const uint32_t COLOR_UNREACHED = visRGBA(150, 60, 160, 255);
const uint32_t COLOR_FLAT_NODE = visRGBA(210, 215, 225, 255);
const uint32_t COLOR_PATH = visRGBA(255, 70, 70, 255);
const uint32_t COLOR_SELECTION = visRGBA(80, 255, 160, 255);
const uint32_t COLOR_START = visRGBA(90, 255, 110, 255);
const uint32_t COLOR_GOAL = visRGBA(255, 210, 60, 255);

// Which image pixel a plot coordinate falls in.  Pixel i spans origin + step*i to
// origin + step*(i+1), so with a negative step that interval is the other way round and rounding
// down lands one pixel past the one the planner would have read.
int pixelIndex(double value, double origin, double step) {
    int index = -1;
    if (step > 0) {
        index = (int)floor((value - origin) / step);
    }
    else if (step < 0) {
        index = (int)ceil((value - origin) / step) - 1;
    }
    return index;
}

void crossMark(VisGeometry& out, float x, float y, float z, float size, uint32_t color) {
    out.segment(x - size, y, z, x + size, y, z, color);
    out.segment(x, y - size, z, x, y + size, z, color);
    out.segment(x, y, z - size, x, y, z + size, color);
    out.segment(x - size, y - size, z, x + size, y + size, z, color);
    out.segment(x - size, y + size, z, x + size, y - size, z, color);
}

}

bool VisApp::load(const std::string& filename, std::string* error) {
    if (!data.load(filename, error)) {
        return false;
    }

    delete ext;
    ext = visCreateStateSpaceExt(data.metaString("statespace", ""));

    camera.flip_y = data.metaNumber("plot_y_up", 0) != 0;
    // Three coordinates means there is no single plane to pan across, so the camera orbits.
    camera.orbit = data.dimensions >= 3;

    deriveTopology();
    deriveRanges();

    run_lines.clear();
    ext->describeRun(data, run_lines);

    selected = -1;
    hovered = -1;
    geometry_dirty = true;
    return true;
}

void VisApp::setPixelScale(float scale) {
    pixel_scale = scale > 0 ? scale : 1.0f;
}

void VisApp::deriveTopology() {
    size_t count = data.nodes.size();
    depth.assign(count, -1);
    child_count.assign(count, 0);
    on_path.assign(count, 0);

    for (size_t i = 0; i < count; i++) {
        int32_t parent = data.nodes[i].parent;
        if (parent >= 0 && parent < (int32_t)count) {
            child_count[(size_t)parent]++;
        }
    }

    // Depth by walking to an ancestor whose depth is already known, then filling the chain back
    // down.  Every node is touched a constant number of times, and the step counter stops a parent
    // chain that loops from hanging the load.
    std::vector<int32_t> chain;
    for (size_t i = 0; i < count; i++) {
        if (depth[i] >= 0) {
            continue;
        }
        chain.clear();
        int32_t at = (int32_t)i;
        size_t steps = 0;
        while (at >= 0 && at < (int32_t)count && depth[(size_t)at] < 0 && steps <= count) {
            chain.push_back(at);
            at = data.nodes[(size_t)at].parent;
            steps++;
        }
        int32_t base = (at >= 0 && at < (int32_t)count && depth[(size_t)at] >= 0) ? depth[(size_t)at] : -1;
        for (size_t c = chain.size(); c > 0; c--) {
            base++;
            depth[(size_t)chain[c - 1]] = base;
        }
    }

    for (size_t i = 0; i < data.path.size(); i++) {
        int32_t node = data.path[i];
        if (node >= 0 && node < (int32_t)count) {
            on_path[(size_t)node] = 1;
        }
    }
}

void VisApp::deriveRanges() {
    cost_low = INFINITY;
    cost_high = -INFINITY;
    depth_high = 1;
    for (size_t i = 0; i < data.nodes.size(); i++) {
        float cost = data.nodes[i].cost;
        if (std::isfinite(cost)) {
            if (cost < cost_low) cost_low = cost;
            if (cost > cost_high) cost_high = cost;
        }
        if (depth[i] > depth_high) depth_high = depth[i];
    }
    if (!(cost_low < cost_high)) {
        cost_low = 0;
        cost_high = 1;
    }

    field_low.assign(data.fields.size(), 0);
    field_high.assign(data.fields.size(), 1);
    for (size_t f = 0; f < data.fields.size(); f++) {
        float low = INFINITY;
        float high = -INFINITY;
        for (size_t i = 0; i < data.nodes.size(); i++) {
            const float* values = data.fieldsOf((int)i);
            if (values != nullptr && std::isfinite(values[f])) {
                if (values[f] < low) low = values[f];
                if (values[f] > high) high = values[f];
            }
        }
        if (low < high) {
            field_low[f] = low;
            field_high[f] = high;
        }
    }

    if (color_field >= (int)data.fields.size()) {
        color_field = 0;
    }
}

bool VisApp::initGraphics(std::string* error) {
    if (!canvas.init(error)) {
        return false;
    }
    if (data.map_width > 0 && data.map_height > 0) {
        map_texture.create(data.map_width, data.map_height, data.map_rgba.data());
    }
    rebuildGraphGeometry();
    rebuildPathGeometry();
    rebuildMarkerGeometry();
    rebuildBoxGeometry();
    rebuildAllOverlays();
    return true;
}

void VisApp::shutdownGraphics() {
    for (int i = 0; i < VIS_MAX_OVERLAYS; i++) {
        overlay_buffers[i].release();
    }
    box_lines.release();
    marker_lines.release();
    selection_lines.release();
    path_lines.release();
    node_points.release();
    edge_chords.release();
    edge_arcs.release();
    map_texture.release();
    canvas.shutdown();
    delete ext;
    ext = nullptr;
}

double VisApp::colorValue(int node) const {
    double value = 0;
    if (node >= 0 && node < (int)data.nodes.size()) {
        if (color_mode == VIS_COLOR_COST) {
            value = data.nodes[(size_t)node].cost;
        }
        else if (color_mode == VIS_COLOR_DEPTH) {
            value = depth[(size_t)node];
        }
        else if (color_mode == VIS_COLOR_FIELD) {
            const float* values = data.fieldsOf(node);
            value = (values != nullptr && color_field < (int)data.fields.size())
                  ? values[color_field] : 0.0;
        }
    }
    return value;
}

bool VisApp::colorRange(double* low, double* high) const {
    bool ranged = true;
    if (color_mode == VIS_COLOR_COST) {
        *low = cost_low;
        *high = cost_high;
    }
    else if (color_mode == VIS_COLOR_DEPTH) {
        *low = 0;
        *high = depth_high;
    }
    else if (color_mode == VIS_COLOR_FIELD && color_field < (int)data.fields.size()) {
        *low = field_low[(size_t)color_field];
        *high = field_high[(size_t)color_field];
    }
    else {
        *low = 0;
        *high = 1;
        ranged = false;
    }
    return ranged;
}

uint32_t VisApp::colorForNode(int node) const {
    uint32_t color = COLOR_FLAT_NODE;
    if (color_mode != VIS_COLOR_FLAT) {
        double low = 0;
        double high = 1;
        colorRange(&low, &high);
        double value = colorValue(node);
        if (!std::isfinite(value)) {
            // A node the engine never managed to cost is not at either end of the ramp; giving it
            // a colour off the ramp entirely is what makes an unreachable branch visible instead
            // of looking like the most expensive one.
            color = COLOR_UNREACHED;
        }
        else {
            double span = high - low;
            color = visRamp(span > 0 ? (value - low) / span : 0.5);
        }
    }
    return color;
}

void VisApp::rebuildGraphGeometry() {
    VisGeometry arcs;
    VisGeometry chords;
    VisGeometry points;

    points.reserveVertices(data.nodes.size());
    for (size_t i = 0; i < data.nodes.size(); i++) {
        points.point(data.nodes[i].x, data.nodes[i].y, data.nodes[i].z, colorForNode((int)i));
    }

    size_t arc_vertices = 0;
    for (size_t i = 0; i < data.edges.size(); i++) {
        arc_vertices += data.edges[i].point_count > 0 ? (data.edges[i].point_count - 1) * 2 : 0;
    }
    arcs.reserveVertices(arc_vertices);
    chords.reserveVertices(data.edges.size() * 2);

    for (size_t i = 0; i < data.edges.size(); i++) {
        const VisEdge& edge = data.edges[i];
        int node = edge.node;
        if (node < 0 || node >= (int)data.nodes.size()) {
            continue;
        }
        uint32_t color = colorForNode(node);

        appendEdge(arcs, (int32_t)i, color);

        int parent = data.nodes[(size_t)node].parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            chords.segment(data.nodes[(size_t)parent].x, data.nodes[(size_t)parent].y,
                           data.nodes[(size_t)parent].z,
                           data.nodes[(size_t)node].x, data.nodes[(size_t)node].y,
                           data.nodes[(size_t)node].z, color);
        }
    }

    edge_arcs.upload(arcs);
    edge_chords.upload(chords);
    node_points.upload(points);
    geometry_dirty = false;
}

void VisApp::rebuildPathGeometry() {
    VisGeometry geometry;
    for (size_t i = 0; i < data.path.size(); i++) {
        int node = data.path[i];
        if (node < 0 || node >= (int)data.nodes.size()) {
            continue;
        }
        int32_t index = node < (int)data.edge_of_node.size() ? data.edge_of_node[(size_t)node] : -1;
        appendEdge(geometry, index, COLOR_PATH);
    }
    path_lines.upload(geometry);
}

void VisApp::rebuildSelectionGeometry() {
    VisGeometry geometry;
    int node = selected;
    size_t steps = 0;
    while (node >= 0 && node < (int)data.nodes.size() && steps <= data.nodes.size()) {
        int32_t index = node < (int)data.edge_of_node.size() ? data.edge_of_node[(size_t)node] : -1;
        appendEdge(geometry, index, COLOR_SELECTION);
        node = data.nodes[(size_t)node].parent;
        steps++;
    }
    selection_lines.upload(geometry);
}

void VisApp::rebuildMarkerGeometry() {
    VisGeometry geometry;

    float x_min = 0, y_min = 0, z_min = 0;
    float x_max = 1, y_max = 1, z_max = 1;
    data.plotBounds(&x_min, &y_min, &z_min, &x_max, &y_max, &z_max);
    float size = (float)(hypot(x_max - x_min, y_max - y_min) * 0.012);

    int start = (int)data.metaNumber("start_node", -1);
    int goal = (int)data.metaNumber("goal_node", -1);
    if (start >= 0 && start < (int)data.nodes.size()) {
        crossMark(geometry, data.nodes[(size_t)start].x, data.nodes[(size_t)start].y,
                  data.nodes[(size_t)start].z, size, COLOR_START);
    }
    if (goal >= 0 && goal < (int)data.nodes.size()) {
        crossMark(geometry, data.nodes[(size_t)goal].x, data.nodes[(size_t)goal].y,
                  data.nodes[(size_t)goal].z, size, COLOR_GOAL);
    }

    marker_lines.upload(geometry);
}

// Twelve edges per obstacle box.  Drawn as a wireframe rather than solid, because a solid box
// hides the part of the tree behind it, which is usually the part worth looking at.
void VisApp::rebuildBoxGeometry() {
    VisGeometry geometry;
    const uint32_t EDGE = visRGBA(120, 140, 170, 220);

    for (size_t at = 0; at + 5 < data.boxes.size(); at += 6) {
        float lo[3] = { data.boxes[at], data.boxes[at + 1], data.boxes[at + 2] };
        float hi[3] = { data.boxes[at + 3], data.boxes[at + 4], data.boxes[at + 5] };

        // The eight corners, indexed so that bit 0 is x, bit 1 is y and bit 2 is z.  Two corners
        // are joined by an edge when they differ in exactly one bit.
        for (int corner = 0; corner < 8; corner++) {
            for (int axis = 0; axis < 3; axis++) {
                int other = corner ^ (1 << axis);
                if (other > corner) {
                    float a[3], b[3];
                    for (int i = 0; i < 3; i++) {
                        a[i] = (corner & (1 << i)) ? hi[i] : lo[i];
                        b[i] = (other & (1 << i)) ? hi[i] : lo[i];
                    }
                    geometry.segment(a[0], a[1], a[2], b[0], b[1], b[2], EDGE);
                }
            }
        }
    }

    box_lines.upload(geometry);
}

void VisApp::appendEdge(VisGeometry& out, int32_t edge_index, uint32_t color) const {
    if (edge_index < 0 || edge_index >= (int32_t)data.edges.size()) {
        return;
    }
    const VisEdge& edge = data.edges[(size_t)edge_index];
    size_t stride = (size_t)data.dimensions;
    size_t first = (size_t)edge.first_point * stride;
    if (first + (size_t)edge.point_count * stride <= data.edge_points.size()) {
        if (stride >= 3) {
            out.polyline(&data.edge_points[first], edge.point_count, color);
        }
        else {
            out.polyline2d(&data.edge_points[first], edge.point_count, color);
        }
    }
}

void VisApp::rebuildOverlay(int index) {
    if (index < 0 || index >= VIS_MAX_OVERLAYS || ext == nullptr) {
        return;
    }
    VisGeometry geometry;
    if (overlay_on[index] != 0 && index < ext->overlayCount()) {
        ext->buildOverlay(data, index, overlay_scale, geometry);
    }
    overlay_buffers[index].upload(geometry);
}

void VisApp::rebuildAllOverlays() {
    for (int i = 0; i < VIS_MAX_OVERLAYS; i++) {
        rebuildOverlay(i);
    }
}

int VisApp::pickNode(float mouse_x, float mouse_y) const {
    // Projected through the same transform the renderer used, rather than inverted into plot
    // space: inverting is ill-defined for a perspective view, and projecting works unchanged in
    // both modes.  A linear scan is enough; 200k nodes is well under a millisecond.
    float want_x = mouse_x * pixel_scale;
    float want_y = mouse_y * pixel_scale;
    const float REACH_PIXELS = 14.0f;

    float best = REACH_PIXELS * REACH_PIXELS;
    int found = -1;

    for (size_t i = 0; i < data.nodes.size(); i++) {
        float screen_x = 0;
        float screen_y = 0;
        bool visible = false;
        camera.project(data.nodes[i].x, data.nodes[i].y, data.nodes[i].z,
                       window_width, window_height, &screen_x, &screen_y, &visible);
        if (visible) {
            float dx = screen_x - want_x;
            float dy = screen_y - want_y;
            float distance = dx * dx + dy * dy;
            if (distance < best) {
                best = distance;
                found = (int)i;
            }
        }
    }
    return found;
}

void VisApp::selectNode(int node) {
    selected = node;
    goto_node = node >= 0 ? node : 0;
    rebuildSelectionGeometry();
}

void VisApp::fitView() {
    fit_pending = true;
}

void VisApp::applyFit() {
    float x_min = 0, y_min = 0, z_min = 0;
    float x_max = 1, y_max = 1, z_max = 1;
    data.plotBounds(&x_min, &y_min, &z_min, &x_max, &y_max, &z_max);
    if (camera.orbit) {
        camera.fitOrbit(x_min, y_min, z_min, x_max, y_max, z_max, 0.15);
    }
    else {
        camera.fit(x_min, y_min, x_max, y_max, 0.04);
    }
}

void VisApp::handleWheel(float mouse_x, float mouse_y, float ticks) {
    if (ticks != 0) {
        if (camera.orbit) {
            camera.dollyBy(pow(1.18, ticks));
        }
        else {
            camera.zoomAt(mouse_x * pixel_scale, mouse_y * pixel_scale, pow(1.18, ticks));
        }
    }
}

void VisApp::handleDrag(float dx, float dy) {
    if (camera.orbit) {
        camera.orbitPixels(dx * pixel_scale, dy * pixel_scale);
    }
    else {
        camera.panPixels(dx * pixel_scale, dy * pixel_scale);
    }
}

void VisApp::handleClick(float mouse_x, float mouse_y) {
    selectNode(pickNode(mouse_x, mouse_y));
}

void VisApp::setMousePosition(float x, float y, bool over_plot) {
    double plot_x = 0;
    double plot_y = 0;
    camera.screenToPlot(x * pixel_scale, y * pixel_scale, &plot_x, &plot_y);
    mouse_plot_x = (float)plot_x;
    mouse_plot_y = (float)plot_y;
    mouse_over_plot = over_plot;
    hovered = over_plot ? pickNode(x, y) : -1;
}

void VisApp::handleKey(int sdl_keycode) {
    if (sdl_keycode == SDLK_f) {
        fitView();
    }
    else if (sdl_keycode == SDLK_ESCAPE) {
        selectNode(-1);
    }
    else if (sdl_keycode == SDLK_q) {
        quit = true;
    }
    else if (sdl_keycode == SDLK_p && selected >= 0 && selected < (int)data.nodes.size()) {
        // Bounded at both ends, like every other place a parent index is followed here: the index
        // comes from the file, and -1 is only one of the ways it can fail to name a node.
        int parent = data.nodes[(size_t)selected].parent;
        if (parent >= 0 && parent < (int)data.nodes.size()) {
            selectNode(parent);
            camera.center_x = data.nodes[(size_t)parent].x;
            camera.center_y = data.nodes[(size_t)parent].y;
        }
    }
}

void VisApp::render(int window_w, int window_h) {
    window_width = (float)window_w;
    window_height = (float)window_h;
    camera.setView(panel_width * pixel_scale, 0,
                   (float)window_w - panel_width * pixel_scale, (float)window_h);

    if (fit_pending) {
        applyFit();
        fit_pending = false;
    }

    if (geometry_dirty) {
        rebuildGraphGeometry();
    }

    float matrix[16];
    camera.clipMatrix(matrix, (float)window_w, (float)window_h);
    canvas.setTransform(matrix);

    glViewport(0, 0, window_w, window_h);
    // Depth only matters when the view can see one part of the scene through another, which is to
    // say when it is orbiting.  A flat plot draws in layer order on purpose.
    if (camera.orbit) {
        glEnable(GL_DEPTH_TEST);
        glClear(GL_DEPTH_BUFFER_BIT);
    }
    else {
        glDisable(GL_DEPTH_TEST);
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_PROGRAM_POINT_SIZE);
    glEnable(GL_SCISSOR_TEST);
    glScissor((GLint)camera.view_x, 0, (GLsizei)camera.view_w, (GLsizei)camera.view_h);

    if (show_map && map_texture.valid()) {
        float origin_x = (float)data.metaNumber("map_origin_x", 0);
        float origin_y = (float)data.metaNumber("map_origin_y", 0);
        float step_x = (float)data.metaNumber("map_step_x", 1);
        float step_y = (float)data.metaNumber("map_step_y", 1);
        canvas.drawMap(map_texture, origin_x, origin_y,
                       origin_x + step_x * data.map_width,
                       origin_y + step_y * data.map_height, map_opacity);
    }

    drawn_segments = 0;
    if (show_edges) {
        // Below about a pixel of arc per polyline step there is nothing in the full geometry the
        // chords do not already say, and the chords are a tenth of the vertices.
        bool arcs = edge_detail == VIS_EDGE_ARCS;
        if (edge_detail == VIS_EDGE_AUTO) {
            arcs = camera.scale < 0.35;
        }
        const VisVertexBuffer& buffer = arcs ? edge_arcs : edge_chords;
        canvas.drawGeometry(buffer, GL_LINES, 1.0f, 1.0f, edge_alpha);
        drawn_segments = (size_t)buffer.vertexCount() / 2;
    }

    for (int i = 0; i < VIS_MAX_OVERLAYS; i++) {
        if (overlay_on[i] != 0) {
            GLenum mode = (ext != nullptr && ext->overlayIsPoints(i)) ? GL_POINTS : GL_LINES;
            canvas.drawGeometry(overlay_buffers[i], mode, 1.0f, node_size + 1.0f);
        }
    }

    if (show_nodes) {
        canvas.drawGeometry(node_points, GL_POINTS, 1.0f, node_size);
    }
    if (show_path) {
        canvas.drawGeometry(path_lines, GL_LINES, path_width, 1.0f);
    }
    if (show_selection) {
        canvas.drawGeometry(selection_lines, GL_LINES, path_width, 1.0f);
    }
    if (show_markers) {
        canvas.drawGeometry(marker_lines, GL_LINES, 2.0f, 1.0f);
    }
    if (show_boxes) {
        canvas.drawGeometry(box_lines, GL_LINES, 1.0f, 1.0f);
    }

    glDisable(GL_SCISSOR_TEST);
}

void VisApp::buildUI() {
    ImGuiIO& io = ImGui::GetIO();

    ImGui::SetNextWindowPos(ImVec2(0, 0));
    ImGui::SetNextWindowSize(ImVec2(panel_width, io.DisplaySize.y));
    ImGui::Begin("rrtvis", nullptr,
                 ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize
                 | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse
                 | ImGuiWindowFlags_NoBringToFrontOnFocus);

    ImGui::TextUnformatted(data.metaString("scenario", "run").c_str());
    ImGui::SameLine();
    ImGui::TextDisabled("(%s)", ext != nullptr ? ext->name() : "no extension");
    ImGui::Separator();

    uiLayers();
    uiColor();
    uiSelection();
    uiRun();
    uiHelp();

    ImGui::End();
}

void VisApp::uiLayers() {
    if (!ImGui::CollapsingHeader("Layers", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    ImGui::Checkbox("Map", &show_map);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(110);
    ImGui::SliderFloat("##mapopacity", &map_opacity, 0.0f, 1.0f, "%.2f");

    ImGui::Checkbox("Edges", &show_edges);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(110);
    ImGui::SliderFloat("##edgealpha", &edge_alpha, 0.05f, 1.0f, "%.2f");

    const char* detail_names[] = { "auto", "arcs", "chords" };
    int detail = (int)edge_detail;
    ImGui::SetNextItemWidth(120);
    if (ImGui::Combo("detail", &detail, detail_names, 3)) {
        edge_detail = (VisEdgeDetail)detail;
    }

    ImGui::Checkbox("Nodes", &show_nodes);
    ImGui::SameLine();
    ImGui::SetNextItemWidth(110);
    ImGui::SliderFloat("##nodesize", &node_size, 1.0f, 10.0f, "%.1f px");

    ImGui::Checkbox("Final path", &show_path);
    ImGui::Checkbox("Selected branch", &show_selection);
    ImGui::Checkbox("Start and goal", &show_markers);
    if (!data.boxes.empty()) {
        ImGui::Checkbox("Obstacles", &show_boxes);
    }

    if (ext != nullptr && ext->overlayCount() > 0) {
        ImGui::Spacing();
        ImGui::TextDisabled("%s overlays", ext->name());
        int count = ext->overlayCount();
        if (count > VIS_MAX_OVERLAYS) count = VIS_MAX_OVERLAYS;
        for (int i = 0; i < count; i++) {
            bool on = overlay_on[i] != 0;
            if (ImGui::Checkbox(ext->overlayName(i), &on)) {
                overlay_on[i] = on ? 1 : 0;
                rebuildOverlay(i);
            }
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s", ext->overlayHelp(i));
            }
        }
        ImGui::SetNextItemWidth(150);
        if (ImGui::SliderFloat("overlay size", &overlay_scale, 0.5f, 60.0f, "%.1f")) {
            overlay_scale_dirty = true;
        }
        if (overlay_scale_dirty && !ImGui::IsItemActive()) {
            // Rebuilding every overlay on each frame of a drag would walk the whole graph sixty
            // times a second, so the rebuild waits for the slider to be released.
            overlay_scale_dirty = false;
            rebuildAllOverlays();
        }
    }
}

void VisApp::uiColor() {
    if (!ImGui::CollapsingHeader("Colour", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    const char* mode_names[] = { "flat", "cost", "tree depth", "field" };
    int mode = (int)color_mode;
    ImGui::SetNextItemWidth(150);
    if (ImGui::Combo("by", &mode, mode_names, 4)) {
        color_mode = (VisColorMode)mode;
        geometry_dirty = true;
    }

    if (color_mode == VIS_COLOR_FIELD) {
        if (data.fields.empty()) {
            ImGui::TextDisabled("this run publishes no fields");
        }
        else {
            std::vector<const char*> names;
            for (size_t i = 0; i < data.fields.size(); i++) {
                names.push_back(data.fields[i].name.c_str());
            }
            ImGui::SetNextItemWidth(150);
            if (ImGui::Combo("field", &color_field, names.data(), (int)names.size())) {
                geometry_dirty = true;
            }
        }
    }

    if (color_mode != VIS_COLOR_FLAT) {
        uiColorBar();
    }
}

void VisApp::uiColorBar() {
    double low = 0;
    double high = 1;
    colorRange(&low, &high);

    ImDrawList* draw = ImGui::GetWindowDrawList();
    ImVec2 origin = ImGui::GetCursorScreenPos();
    float width = ImGui::GetContentRegionAvail().x;
    float height = 14.0f;

    const int STEPS = 48;
    for (int i = 0; i < STEPS; i++) {
        float x0 = origin.x + width * i / STEPS;
        float x1 = origin.x + width * (i + 1) / STEPS;
        uint32_t color = visRamp((i + 0.5) / STEPS);
        draw->AddRectFilled(ImVec2(x0, origin.y), ImVec2(x1, origin.y + height), color);
    }
    ImGui::Dummy(ImVec2(width, height + 2));

    std::string unit = "";
    if (color_mode == VIS_COLOR_FIELD && color_field < (int)data.fields.size()) {
        unit = data.fields[(size_t)color_field].unit;
    }
    char high_text[64];
    snprintf(high_text, sizeof(high_text), "%.4g", high);
    float text_width = ImGui::CalcTextSize(high_text).x;
    ImGui::Text("%.4g", low);
    ImGui::SameLine(width - text_width);
    ImGui::TextUnformatted(high_text);
    if (!unit.empty()) {
        ImGui::TextDisabled("%s", unit.c_str());
    }
    if (color_mode == VIS_COLOR_COST) {
        ImGui::TextDisabled("purple: never costed");
    }
}

void VisApp::uiSelection() {
    if (!ImGui::CollapsingHeader("Node", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    ImGui::SetNextItemWidth(110);
    ImGui::InputInt("id", &goto_node);
    ImGui::SameLine();
    if (ImGui::Button("go to")) {
        if (goto_node >= 0 && goto_node < (int)data.nodes.size()) {
            selectNode(goto_node);
            camera.center_x = data.nodes[(size_t)goto_node].x;
            camera.center_y = data.nodes[(size_t)goto_node].y;
        }
    }

    if (selected < 0 || selected >= (int)data.nodes.size()) {
        ImGui::TextDisabled("click a node in the plot");
        return;
    }

    const VisNode& node = data.nodes[(size_t)selected];
    std::string axis_x = data.metaString("axis_x_label", "x");
    std::string axis_y = data.metaString("axis_y_label", "y");

    ImGui::Text("node %d", node.id);
    ImGui::Text("%s: %.4f", axis_x.c_str(), node.x);
    ImGui::Text("%s: %.4f", axis_y.c_str(), node.y);
    if (std::isfinite(node.cost)) {
        ImGui::Text("cost: %.6f", node.cost);
    }
    else {
        ImGui::TextColored(ImVec4(0.8f, 0.4f, 0.9f, 1.0f), "cost: never costed");
    }

    const float* values = data.fieldsOf(selected);
    for (size_t f = 0; f < data.fields.size() && values != nullptr; f++) {
        ImGui::Text("%s: %.4f %s", data.fields[f].name.c_str(), values[f],
                    data.fields[f].unit.c_str());
    }

    ImGui::Separator();
    ImGui::Text("parent: %d", node.parent);
    ImGui::SameLine();
    if (node.parent >= 0 && ImGui::SmallButton("select")) {
        selectNode(node.parent);
    }
    ImGui::Text("depth: %d", depth[(size_t)selected]);
    ImGui::Text("children: %d", child_count[(size_t)selected]);
    ImGui::Text("on final path: %s", on_path[(size_t)selected] != 0 ? "yes" : "no");

    // The map pixel the node sits on, which answers the question the plot cannot: whether a node
    // that looks like it is on a wall really is on one.
    if (data.map_width > 0 && data.map_height > 0) {
        double origin_x = data.metaNumber("map_origin_x", 0);
        double origin_y = data.metaNumber("map_origin_y", 0);
        double step_x = data.metaNumber("map_step_x", 1);
        double step_y = data.metaNumber("map_step_y", 1);
        int col = pixelIndex(node.x, origin_x, step_x);
        int row = pixelIndex(node.y, origin_y, step_y);
        if (col >= 0 && col < data.map_width && row >= 0 && row < data.map_height) {
            size_t at = ((size_t)row * data.map_width + col) * 4;
            int r = data.map_rgba[at];
            int g = data.map_rgba[at + 1];
            int b = data.map_rgba[at + 2];
            ImGui::Text("map pixel %d,%d: %d %d %d", col, row, r, g, b);
            ImGui::Text("  grey %.3f", (r + g + b) / (3.0 * 255.0));
        }
        else {
            ImGui::TextDisabled("outside the map image");
        }
    }

    if (ext != nullptr) {
        std::vector<std::string> lines;
        ext->describeNode(data, selected, lines);
        if (!lines.empty()) {
            ImGui::Separator();
            for (size_t i = 0; i < lines.size(); i++) {
                ImGui::TextUnformatted(lines[i].c_str());
            }
        }
    }
}

void VisApp::uiRun() {
    if (!ImGui::CollapsingHeader("Run", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    ImGui::Text("state space: %s", data.metaString("statespace", "?").c_str());
    ImGui::Text("nodes: %d", (int)data.nodes.size());
    ImGui::Text("edges: %d", (int)data.edges.size());
    ImGui::Text("path nodes: %d", (int)data.path.size());

    double goal_cost = data.metaNumber("goal_cost", INFINITY);
    if (std::isfinite(goal_cost)) {
        ImGui::Text("goal cost: %.6f", goal_cost);
    }
    else {
        ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.4f, 1.0f), "goal not reached");
    }
    ImGui::Text("cost range: %.4g to %.4g", cost_low, cost_high);
    ImGui::Text("max depth: %d", depth_high);

    for (size_t i = 0; i < run_lines.size(); i++) {
        ImGui::TextUnformatted(run_lines[i].c_str());
    }

    ImGui::Separator();
    ImGui::Text("segments drawn: %d", (int)drawn_segments);
    ImGui::Text("scale: %.4g units/px", camera.scale);
    if (camera.orbit) {
        ImGui::Text("orbit: %.0f deg az, %.0f deg el", camera.azimuth_rad * 57.2957795,
                    camera.elevation_rad * 57.2957795);
        ImGui::Text("distance: %.4g", camera.distance);
    }
    else if (mouse_over_plot) {
        ImGui::Text("cursor: %.2f, %.2f", mouse_plot_x, mouse_plot_y);
    }
    else {
        ImGui::TextDisabled("cursor: off plot");
    }
    ImGui::Text("%.1f fps", ImGui::GetIO().Framerate);
}

void VisApp::uiHelp() {
    if (!ImGui::CollapsingHeader("Controls")) {
        return;
    }
    ImGui::TextUnformatted(
        "drag       pan\n"
        "wheel      zoom at the cursor\n"
        "click      select the nearest node\n"
        "f          fit the whole run\n"
        "p          select this node's parent\n"
        "esc        clear the selection\n"
        "q          quit");
}
