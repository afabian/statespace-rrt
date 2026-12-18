#include "VisCanvas.h"

#include <cstring>

namespace {

const char* FLAT_VERTEX_SHADER =
    "#version 150\n"
    "uniform mat4 transform;\n"
    "uniform float point_size;\n"
    "in vec3 in_xyz;\n"
    "in vec4 in_color;\n"
    "out vec4 vertex_color;\n"
    "void main() {\n"
    "    gl_Position = transform * vec4(in_xyz, 1.0);\n"
    "    gl_PointSize = point_size;\n"
    "    vertex_color = in_color;\n"
    "}\n";

const char* FLAT_FRAGMENT_SHADER =
    "#version 150\n"
    "uniform float alpha_scale;\n"
    "in vec4 vertex_color;\n"
    "out vec4 out_color;\n"
    "void main() {\n"
    "    out_color = vec4(vertex_color.rgb, vertex_color.a * alpha_scale);\n"
    "}\n";

const char* MAP_VERTEX_SHADER =
    "#version 150\n"
    "uniform mat4 transform;\n"
    "in vec2 in_quad;\n"
    "in vec2 in_uv;\n"
    "out vec2 vertex_uv;\n"
    "void main() {\n"
    "    gl_Position = transform * vec4(in_quad, 0.0, 1.0);\n"
    "    vertex_uv = in_uv;\n"
    "}\n";

const char* MAP_FRAGMENT_SHADER =
    "#version 150\n"
    "uniform sampler2D image;\n"
    "uniform float opacity;\n"
    "in vec2 vertex_uv;\n"
    "out vec4 out_color;\n"
    "void main() {\n"
    "    vec4 texel = texture(image, vertex_uv);\n"
    "    out_color = vec4(texel.rgb, texel.a * opacity);\n"
    "}\n";

bool compileStage(GLenum stage, const char* source, GLuint* out, std::string* error) {
    GLuint shader = glCreateShader(stage);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint compiled = GL_FALSE;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
    if (compiled != GL_TRUE) {
        GLint length = 0;
        glGetShaderiv(shader, GL_INFO_LOG_LENGTH, &length);
        std::string log((size_t)(length > 0 ? length : 1), '\0');
        glGetShaderInfoLog(shader, length, nullptr, &log[0]);
        if (error != nullptr) *error = "shader compile failed: " + log;
        glDeleteShader(shader);
        return false;
    }

    *out = shader;
    return true;
}

bool linkProgram(const char* vertex_source, const char* fragment_source,
                 GLuint* out, std::string* error) {
    GLuint vertex = 0;
    GLuint fragment = 0;
    if (!compileStage(GL_VERTEX_SHADER, vertex_source, &vertex, error)) {
        return false;
    }
    if (!compileStage(GL_FRAGMENT_SHADER, fragment_source, &fragment, error)) {
        glDeleteShader(vertex);
        return false;
    }

    GLuint program = glCreateProgram();
    glAttachShader(program, vertex);
    glAttachShader(program, fragment);
    // Fixed attribute slots, so every buffer in this file can use the same layout without
    // querying locations: 0 is position, 1 is colour or texture coordinate.
    glBindAttribLocation(program, 0, "in_xyz");
    glBindAttribLocation(program, 0, "in_quad");
    glBindAttribLocation(program, 1, "in_color");
    glBindAttribLocation(program, 1, "in_uv");
    glLinkProgram(program);

    GLint linked = GL_FALSE;
    glGetProgramiv(program, GL_LINK_STATUS, &linked);
    if (linked != GL_TRUE) {
        GLint length = 0;
        glGetProgramiv(program, GL_INFO_LOG_LENGTH, &length);
        std::string log((size_t)(length > 0 ? length : 1), '\0');
        glGetProgramInfoLog(program, length, nullptr, &log[0]);
        if (error != nullptr) *error = "program link failed: " + log;
        glDeleteProgram(program);
        program = 0;
    }

    glDeleteShader(vertex);
    glDeleteShader(fragment);

    *out = program;
    return linked == GL_TRUE;
}

}

void VisGeometry::clear() {
    xyz.clear();
    rgba.clear();
}

void VisGeometry::reserveVertices(size_t count) {
    xyz.reserve(count * 3);
    rgba.reserve(count);
}

void VisGeometry::point(float x, float y, float z, uint32_t color) {
    xyz.push_back(x);
    xyz.push_back(y);
    xyz.push_back(z);
    rgba.push_back(color);
}

void VisGeometry::segment(float x0, float y0, float z0, float x1, float y1, float z1,
                          uint32_t color) {
    point(x0, y0, z0, color);
    point(x1, y1, z1, color);
}

void VisGeometry::polyline(const float* source, size_t points, uint32_t color) {
    for (size_t i = 1; i < points; i++) {
        segment(source[(i - 1) * 3], source[(i - 1) * 3 + 1], source[(i - 1) * 3 + 2],
                source[i * 3], source[i * 3 + 1], source[i * 3 + 2], color);
    }
}

void VisGeometry::polyline2d(const float* source, size_t points, uint32_t color) {
    for (size_t i = 1; i < points; i++) {
        segment(source[(i - 1) * 2], source[(i - 1) * 2 + 1],
                source[i * 2], source[i * 2 + 1], color);
    }
}

VisVertexBuffer::~VisVertexBuffer() {
    release();
}

void VisVertexBuffer::release() {
    if (vbo_xyz != 0) glDeleteBuffers(1, &vbo_xyz);
    if (vbo_rgba != 0) glDeleteBuffers(1, &vbo_rgba);
    if (vao != 0) glDeleteVertexArrays(1, &vao);
    vao = 0;
    vbo_xyz = 0;
    vbo_rgba = 0;
    count = 0;
    capacity_vertices = 0;
}

void VisVertexBuffer::upload(const VisGeometry& geometry) {
    if (vao == 0) {
        glGenVertexArrays(1, &vao);
        glGenBuffers(1, &vbo_xyz);
        glGenBuffers(1, &vbo_rgba);
    }

    size_t vertices = geometry.vertexCount();
    count = (GLsizei)vertices;

    glBindVertexArray(vao);

    // The colour buffer is re-uploaded every time the colour mode changes while positions stay
    // put, so the two are separate buffers and the common case touches only one of them.  Both
    // are reallocated rather than sub-updated whenever the vertex count grows.
    bool grew = vertices > capacity_vertices;
    if (grew) capacity_vertices = vertices;

    glBindBuffer(GL_ARRAY_BUFFER, vbo_xyz);
    if (grew) {
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(vertices * 3 * sizeof(float)),
                     geometry.xyz.data(), GL_STATIC_DRAW);
    }
    else {
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)(vertices * 3 * sizeof(float)),
                        geometry.xyz.data());
    }
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);

    glBindBuffer(GL_ARRAY_BUFFER, vbo_rgba);
    if (grew) {
        glBufferData(GL_ARRAY_BUFFER, (GLsizeiptr)(vertices * sizeof(uint32_t)),
                     geometry.rgba.data(), GL_STATIC_DRAW);
    }
    else {
        glBufferSubData(GL_ARRAY_BUFFER, 0, (GLsizeiptr)(vertices * sizeof(uint32_t)),
                        geometry.rgba.data());
    }
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 4, GL_UNSIGNED_BYTE, GL_TRUE, sizeof(uint32_t), (void*)0);

    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void VisVertexBuffer::draw(GLenum mode) const {
    if (vao != 0 && count > 0) {
        glBindVertexArray(vao);
        glDrawArrays(mode, 0, count);
        glBindVertexArray(0);
    }
}

VisMapTexture::~VisMapTexture() {
    release();
}

void VisMapTexture::release() {
    if (texture != 0) {
        glDeleteTextures(1, &texture);
    }
    texture = 0;
    image_width = 0;
    image_height = 0;
}

bool VisMapTexture::create(int width, int height, const uint8_t* rgba) {
    release();
    if (width <= 0 || height <= 0 || rgba == nullptr) {
        return false;
    }

    glGenTextures(1, &texture);
    glBindTexture(GL_TEXTURE_2D, texture);
    // Nearest on magnification: these maps are obstacle masks, and a zoomed-in view should show
    // the pixel grid the planner actually tested rather than a smoothed guess at it.  Minification
    // takes mipmaps instead, because a 1500-pixel map shrunk to fit the window otherwise aliases
    // thin walls in and out of existence as the view moves.
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba);
    glGenerateMipmap(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, 0);

    image_width = width;
    image_height = height;
    return true;
}

bool VisCanvas::init(std::string* error) {
    memset(transform, 0, sizeof(transform));
    transform[0] = 1.0f;
    transform[5] = 1.0f;
    transform[10] = 1.0f;
    transform[15] = 1.0f;

    if (!linkProgram(FLAT_VERTEX_SHADER, FLAT_FRAGMENT_SHADER, &flat_program, error)) {
        return false;
    }
    flat_transform = glGetUniformLocation(flat_program, "transform");
    flat_point_size = glGetUniformLocation(flat_program, "point_size");
    flat_alpha = glGetUniformLocation(flat_program, "alpha_scale");

    if (!linkProgram(MAP_VERTEX_SHADER, MAP_FRAGMENT_SHADER, &map_program, error)) {
        return false;
    }
    map_transform = glGetUniformLocation(map_program, "transform");
    map_opacity = glGetUniformLocation(map_program, "opacity");
    map_sampler = glGetUniformLocation(map_program, "image");

    glGenVertexArrays(1, &quad_vao);
    glGenBuffers(1, &quad_vbo);
    glBindVertexArray(quad_vao);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo);
    glBufferData(GL_ARRAY_BUFFER, 6 * 4 * sizeof(float), nullptr, GL_DYNAMIC_DRAW);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)0);
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 4 * sizeof(float), (void*)(2 * sizeof(float)));
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);

    return true;
}

void VisCanvas::shutdown() {
    if (quad_vbo != 0) glDeleteBuffers(1, &quad_vbo);
    if (quad_vao != 0) glDeleteVertexArrays(1, &quad_vao);
    if (flat_program != 0) glDeleteProgram(flat_program);
    if (map_program != 0) glDeleteProgram(map_program);
    quad_vbo = 0;
    quad_vao = 0;
    flat_program = 0;
    map_program = 0;
}

void VisCanvas::setTransform(const float matrix[16]) {
    memcpy(transform, matrix, sizeof(transform));
}

void VisCanvas::drawGeometry(const VisVertexBuffer& buffer, GLenum mode,
                             float line_width, float point_size, float alpha) {
    if (buffer.vertexCount() > 0) {
        glUseProgram(flat_program);
        glUniformMatrix4fv(flat_transform, 1, GL_FALSE, transform);
        glUniform1f(flat_point_size, point_size);
        glUniform1f(flat_alpha, alpha);
        glLineWidth(line_width);
        buffer.draw(mode);
        glUseProgram(0);
    }
}

void VisCanvas::drawMap(const VisMapTexture& map, float x0, float y0, float x1, float y1,
                        float opacity) {
    if (!map.valid()) {
        return;
    }

    // Texture row 0 is the image's first row and sits at y0, which is what the exporter's affine
    // says.  Flipping a map is therefore done by handing in an inverted rectangle, not by
    // reordering the texture coordinates here.
    const float quad[6][4] = {
        { x0, y0, 0.0f, 0.0f },
        { x1, y0, 1.0f, 0.0f },
        { x1, y1, 1.0f, 1.0f },
        { x0, y0, 0.0f, 0.0f },
        { x1, y1, 1.0f, 1.0f },
        { x0, y1, 0.0f, 1.0f },
    };

    glUseProgram(map_program);
    glUniformMatrix4fv(map_transform, 1, GL_FALSE, transform);
    glUniform1f(map_opacity, opacity);
    glUniform1i(map_sampler, 0);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, map.handle());

    glBindVertexArray(quad_vao);
    glBindBuffer(GL_ARRAY_BUFFER, quad_vbo);
    glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(quad), quad);
    glDrawArrays(GL_TRIANGLES, 0, 6);
    glBindVertexArray(0);
    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindTexture(GL_TEXTURE_2D, 0);
    glUseProgram(0);
}
