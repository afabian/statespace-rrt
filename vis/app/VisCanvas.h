#ifndef VISCANVAS_H
#define VISCANVAS_H

#include "VisGL.h"

#include <cstdint>
#include <string>
#include <vector>

// Packs a colour the way the vertex buffers want it: four normalised bytes in R,G,B,A memory
// order, which on a little-endian machine is this integer layout.
inline uint32_t visRGBA(int r, int g, int b, int a = 255) {
    return (uint32_t)(r & 0xff) | ((uint32_t)(g & 0xff) << 8)
         | ((uint32_t)(b & 0xff) << 16) | ((uint32_t)(a & 0xff) << 24);
}

// CPU-side geometry in plot coordinates, with a colour per vertex.  Everything the viewer draws
// goes through one of these: a graph edge, a path, a heading tick, a node.  Holding plot
// coordinates rather than pixels is what makes panning and zooming free, since the buffer is
// uploaded once and only the transform changes.
//
// Vertices carry three coordinates whatever the run's dimensionality.  A two-dimensional state
// space stores zero for the third and its camera produces a matrix that ignores it, which keeps one
// renderer rather than one per dimensionality.
class VisGeometry {

public:
    void clear();
    void reserveVertices(size_t count);

    void point(float x, float y, float z, uint32_t color);
    void segment(float x0, float y0, float z0, float x1, float y1, float z1, uint32_t color);
    // Appends an n-point polyline as n-1 segments, from interleaved x,y,z.
    void polyline(const float* xyz, size_t points, uint32_t color);

    // A state space with only two coordinates passes only two.  The third is zero and its camera
    // ignores it, so these are not a lesser path through the renderer, just a shorter call.
    void point(float x, float y, uint32_t color) { point(x, y, 0.0f, color); }
    void segment(float x0, float y0, float x1, float y1, uint32_t color) {
        segment(x0, y0, 0.0f, x1, y1, 0.0f, color);
    }
    void polyline2d(const float* xy, size_t points, uint32_t color);

    size_t vertexCount() const { return xyz.size() / 3; }
    bool empty() const { return xyz.empty(); }

    std::vector<float> xyz;
    std::vector<uint32_t> rgba;

};

// One uploaded copy of a VisGeometry.  Re-uploading is how a colour change or a rebuilt overlay
// reaches the GPU; drawing never touches the vertex data again.
class VisVertexBuffer {

public:
    ~VisVertexBuffer();

    void upload(const VisGeometry& geometry);
    void release();
    void draw(GLenum mode) const;
    GLsizei vertexCount() const { return count; }

private:
    GLuint vao = 0;
    GLuint vbo_xyz = 0;
    GLuint vbo_rgba = 0;
    GLsizei count = 0;
    size_t capacity_vertices = 0;

};

// The map image, drawn as one textured quad placed by the affine the exporter recorded.
class VisMapTexture {

public:
    ~VisMapTexture();

    bool create(int width, int height, const uint8_t* rgba);
    void release();
    bool valid() const { return texture != 0; }

    GLuint handle() const { return texture; }
    int width() const { return image_width; }
    int height() const { return image_height; }

private:
    GLuint texture = 0;
    int image_width = 0;
    int image_height = 0;

};

// Owns the two shader programs and the quad the map is drawn with.  Nothing here knows about the
// run being displayed; it draws whatever geometry it is handed under whatever transform.
class VisCanvas {

public:
    bool init(std::string* error);
    void shutdown();

    void setTransform(const float matrix[16]);

    // alpha multiplies every vertex's own alpha.  It is a uniform rather than baked into the
    // colours so the edge-opacity slider costs nothing: re-colouring a 200k node graph to fade it
    // would walk the whole buffer on every frame of the drag.
    void drawGeometry(const VisVertexBuffer& buffer, GLenum mode, float line_width,
                      float point_size, float alpha = 1.0f);
    // x0,y0 to x1,y1 is the plot rectangle the image fills; the rectangle may be inverted on
    // either axis, which is how a +y-up map is placed.
    void drawMap(const VisMapTexture& map, float x0, float y0, float x1, float y1, float opacity);

private:
    GLuint flat_program = 0;
    GLint flat_transform = -1;
    GLint flat_point_size = -1;
    GLint flat_alpha = -1;

    GLuint map_program = 0;
    GLint map_transform = -1;
    GLint map_opacity = -1;
    GLint map_sampler = -1;

    GLuint quad_vao = 0;
    GLuint quad_vbo = 0;

    float transform[16];

};

#endif
