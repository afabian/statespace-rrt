#include "RRTVisFile.h"

#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <sstream>

namespace {

const char RRTVIS_MAGIC[6] = { 'R', 'R', 'T', 'V', 'I', 'S' };

// A chunk is built in memory and then written with its length in front, so the writer never has to
// seek back to patch a size.  The payloads here top out at the map image and the edge geometry,
// both of which the process already holds in full.
class ChunkWriter {

public:
    explicit ChunkWriter(const char* _tag) : tag(_tag) {}

    void u32(uint32_t value) { raw(&value, sizeof(value)); }
    void i32(int32_t value) { raw(&value, sizeof(value)); }
    void f32(float value) { raw(&value, sizeof(value)); }
    void text(const std::string& value) { raw(value.data(), value.size()); }
    void raw(const void* data, size_t bytes) {
        const uint8_t* at = static_cast<const uint8_t*>(data);
        payload.insert(payload.end(), at, at + bytes);
    }

    bool flush(FILE* fp) const {
        char padded[8];
        memset(padded, ' ', sizeof(padded));
        size_t taglen = strlen(tag);
        if (taglen > sizeof(padded)) taglen = sizeof(padded);
        memcpy(padded, tag, taglen);
        uint64_t bytes = payload.size();
        bool ok = fwrite(padded, 1, sizeof(padded), fp) == sizeof(padded)
               && fwrite(&bytes, sizeof(bytes), 1, fp) == 1;
        if (ok && bytes > 0) {
            ok = fwrite(payload.data(), 1, payload.size(), fp) == payload.size();
        }
        return ok;
    }

private:
    const char* tag;
    std::vector<uint8_t> payload;

};

// Reads from an already-loaded chunk payload, refusing anything that would run off the end.  Every
// accessor returns false once the cursor has overrun, so a truncated file fails the first check
// after the damage instead of reading rubbish.
class ChunkReader {

public:
    ChunkReader(const uint8_t* _data, size_t _bytes) : data(_data), bytes(_bytes) {}

    bool u32(uint32_t* out) { return raw(out, sizeof(*out)); }
    bool i32(int32_t* out) { return raw(out, sizeof(*out)); }
    bool f32(float* out) { return raw(out, sizeof(*out)); }

    bool raw(void* out, size_t count) {
        bool ok = !overrun && count <= bytes - cursor;
        if (ok) {
            memcpy(out, data + cursor, count);
            cursor += count;
        }
        else {
            overrun = true;
        }
        return ok;
    }

    size_t remaining() const { return overrun ? 0 : bytes - cursor; }

private:
    const uint8_t* data;
    size_t bytes;
    size_t cursor = 0;
    bool overrun = false;

};

std::string trim(const std::string& text) {
    size_t begin = text.find_first_not_of(" \t\r\n");
    size_t end = text.find_last_not_of(" \t\r\n");
    std::string result = "";
    if (begin != std::string::npos) {
        result = text.substr(begin, end - begin + 1);
    }
    return result;
}

// Splits a payload of newline-separated records into trimmed, non-empty lines.
std::vector<std::string> textLines(const uint8_t* data, size_t bytes) {
    std::vector<std::string> lines;
    std::string whole(reinterpret_cast<const char*>(data), bytes);
    std::istringstream stream(whole);
    std::string line;
    while (std::getline(stream, line)) {
        std::string clean = trim(line);
        if (!clean.empty()) {
            lines.push_back(clean);
        }
    }
    return lines;
}

std::string numberToString(double value) {
    char buffer[64];
    snprintf(buffer, sizeof(buffer), "%.9g", value);
    return std::string(buffer);
}

}

bool VisData::save(const std::string& filename, std::string* error) const {
    FILE* fp = fopen(filename.c_str(), "wb");
    if (fp == nullptr) {
        if (error != nullptr) *error = "cannot open " + filename + " for writing";
        return false;
    }

    bool ok = true;

    uint32_t chunk_count = 4;                           // META, FIELDS, NODES, PATH
    if (map_width > 0 && map_height > 0) chunk_count++;
    if (!edges.empty()) chunk_count++;
    if (!boxes.empty()) chunk_count++;

    uint16_t version = RRTVIS_VERSION;
    ok = ok && fwrite(RRTVIS_MAGIC, 1, sizeof(RRTVIS_MAGIC), fp) == sizeof(RRTVIS_MAGIC);
    ok = ok && fwrite(&version, sizeof(version), 1, fp) == 1;
    ok = ok && fwrite(&chunk_count, sizeof(chunk_count), 1, fp) == 1;

    if (ok) {
        ChunkWriter chunk(RRTVIS_TAG_META);
        for (std::map<std::string, std::string>::const_iterator it = meta.begin(); it != meta.end(); ++it) {
            chunk.text(it->first + "=" + it->second + "\n");
        }
        ok = chunk.flush(fp);
    }

    if (ok) {
        ChunkWriter chunk(RRTVIS_TAG_FIELDS);
        for (size_t i = 0; i < fields.size(); i++) {
            chunk.text(fields[i].name + "\t" + fields[i].unit + "\t" + fields[i].kind + "\n");
        }
        ok = chunk.flush(fp);
    }

    if (ok && map_width > 0 && map_height > 0) {
        ChunkWriter chunk(RRTVIS_TAG_MAPRGBA);
        chunk.u32((uint32_t)map_width);
        chunk.u32((uint32_t)map_height);
        chunk.raw(map_rgba.data(), map_rgba.size());
        ok = chunk.flush(fp);
    }

    if (ok) {
        ChunkWriter chunk(RRTVIS_TAG_NODES);
        chunk.u32((uint32_t)nodes.size());
        chunk.u32(field_stride);
        for (size_t i = 0; i < nodes.size(); i++) {
            chunk.i32(nodes[i].id);
            chunk.i32(nodes[i].parent);
            chunk.f32(nodes[i].x);
            chunk.f32(nodes[i].y);
            if (dimensions >= 3) {
                chunk.f32(nodes[i].z);
            }
            chunk.f32(nodes[i].cost);
            const float* values = fieldsOf((int)i);
            for (uint32_t f = 0; f < field_stride; f++) {
                chunk.f32(values == nullptr ? 0.0f : values[f]);
            }
        }
        ok = chunk.flush(fp);
    }

    if (ok && !edges.empty()) {
        ChunkWriter chunk(RRTVIS_TAG_EDGEGEO);
        chunk.u32((uint32_t)edges.size());
        for (size_t i = 0; i < edges.size(); i++) {
            chunk.i32(edges[i].node);
            chunk.u32(edges[i].point_count);
            size_t first = (size_t)edges[i].first_point * (size_t)dimensions;
            size_t count = (size_t)edges[i].point_count * (size_t)dimensions;
            if (first + count <= edge_points.size()) {
                chunk.raw(&edge_points[first], count * sizeof(float));
            }
            else {
                for (size_t p = 0; p < count; p++) chunk.f32(0.0f);
            }
        }
        ok = chunk.flush(fp);
    }

    if (ok && !boxes.empty()) {
        ChunkWriter chunk(RRTVIS_TAG_BOXES);
        chunk.u32((uint32_t)(boxes.size() / 6));
        chunk.raw(boxes.data(), boxes.size() * sizeof(float));
        ok = chunk.flush(fp);
    }

    if (ok) {
        ChunkWriter chunk(RRTVIS_TAG_PATH);
        chunk.u32((uint32_t)path.size());
        for (size_t i = 0; i < path.size(); i++) {
            chunk.i32(path[i]);
        }
        ok = chunk.flush(fp);
    }

    if (fclose(fp) != 0) {
        ok = false;
    }
    if (!ok && error != nullptr) {
        *error = "failed writing " + filename;
    }
    return ok;
}

// Applies one chunk, whatever its source.  The file reader and the live stream both go through
// here, so every parser and every bounds check exists once.  An unknown tag is not an error: that is
// what lets a state space add a chunk a given build has never heard of.
bool VisData::applyChunk(const char tag[8], const uint8_t* payload_data, size_t payload_bytes,
                         std::string* error) {
    const std::vector<uint8_t> payload(payload_data, payload_data + payload_bytes);
    bool ok = true;

    if (memcmp(tag, RRTVIS_TAG_META, 8) == 0) {
        std::vector<std::string> lines = textLines(payload.data(), payload.size());
        for (size_t i = 0; i < lines.size(); i++) {
            size_t split = lines[i].find('=');
            if (split != std::string::npos) {
                meta[trim(lines[i].substr(0, split))] = trim(lines[i].substr(split + 1));
            }
        }
        // Needed before the node and edge chunks can be sized, and META is written first.
        dimensions = (int)metaNumber("dimensions", 2);
        if (dimensions < 2) dimensions = 2;
        if (dimensions > 3) dimensions = 3;
    }

    else if (memcmp(tag, RRTVIS_TAG_FIELDS, 8) == 0) {
        std::vector<std::string> lines = textLines(payload.data(), payload.size());
        for (size_t i = 0; i < lines.size(); i++) {
            VisField field;
            std::istringstream parts(lines[i]);
            std::getline(parts, field.name, '\t');
            std::getline(parts, field.unit, '\t');
            std::getline(parts, field.kind, '\t');
            if (field.kind.empty()) field.kind = "scalar";
            fields.push_back(field);
        }
    }

    else if (memcmp(tag, RRTVIS_TAG_MAPRGBA, 8) == 0) {
        ChunkReader reader(payload.data(), payload.size());
        uint32_t width = 0;
        uint32_t height = 0;
        ok = reader.u32(&width) && reader.u32(&height);
        if (ok && (uint64_t)width * height * 4 > reader.remaining()) {
            if (error != nullptr) *error = "map image chunk is short";
            ok = false;
        }
        if (ok) {
            map_width = (int)width;
            map_height = (int)height;
            map_rgba.resize((size_t)width * height * 4);
            ok = map_rgba.empty() || reader.raw(map_rgba.data(), map_rgba.size());
        }
    }

    else if (memcmp(tag, RRTVIS_TAG_NODES, 8) == 0) {
        ChunkReader reader(payload.data(), payload.size());
        uint32_t count = 0;
        ok = reader.u32(&count) && reader.u32(&field_stride);
        // A node record is two int32s, three floats and one float per field.  Refusing a count
        // the payload cannot hold stops a damaged header from asking for an allocation sized
        // by a number nothing has corroborated.
        uint64_t record_bytes = (uint64_t)(3 + dimensions) * sizeof(uint32_t)
                              + (uint64_t)field_stride * sizeof(float);
        if (ok && (uint64_t)count * record_bytes > reader.remaining()) {
            if (error != nullptr) *error = "node chunk declares more nodes than it holds";
            ok = false;
        }
        if (ok) {
            nodes.resize(count);
            node_fields.resize((size_t)count * field_stride);
        }
        for (uint32_t i = 0; ok && i < count; i++) {
            ok = reader.i32(&nodes[i].id)
              && reader.i32(&nodes[i].parent)
              && reader.f32(&nodes[i].x)
              && reader.f32(&nodes[i].y);
            if (ok && dimensions >= 3) {
                ok = reader.f32(&nodes[i].z);
            }
            ok = ok && reader.f32(&nodes[i].cost);
            for (uint32_t f = 0; ok && f < field_stride; f++) {
                ok = reader.f32(&node_fields[(size_t)i * field_stride + f]);
            }
        }
        if (!ok && error != nullptr) *error = "node chunk is short";
    }

    else if (memcmp(tag, RRTVIS_TAG_EDGEGEO, 8) == 0) {
        ChunkReader reader(payload.data(), payload.size());
        uint32_t count = 0;
        ok = reader.u32(&count);
        // Each edge carries at least its node index and point count, whatever its geometry.
        if (ok && (uint64_t)count * (2 * sizeof(uint32_t)) > reader.remaining()) {
            if (error != nullptr) *error = "edge chunk declares more edges than it holds";
            ok = false;
        }
        if (ok) edges.resize(count);
        for (uint32_t i = 0; ok && i < count; i++) {
            uint32_t points = 0;
            ok = reader.i32(&edges[i].node) && reader.u32(&points);
            if (ok && (uint64_t)points * dimensions * sizeof(float) > reader.remaining()) {
                ok = false;
            }
            if (ok) {
                edges[i].first_point = (uint32_t)(edge_points.size() / (size_t)dimensions);
                edges[i].point_count = points;
                size_t first = edge_points.size();
                edge_points.resize(first + (size_t)points * (size_t)dimensions);
                ok = points == 0 || reader.raw(&edge_points[first],
                                               (size_t)points * dimensions * sizeof(float));
            }
        }
        if (!ok && error != nullptr) *error = "edge geometry chunk is short";
    }

    else if (memcmp(tag, RRTVIS_TAG_BOXES, 8) == 0) {
        ChunkReader reader(payload.data(), payload.size());
        uint32_t count = 0;
        ok = reader.u32(&count);
        if (ok && (uint64_t)count * 6 * sizeof(float) > reader.remaining()) {
            if (error != nullptr) *error = "box chunk declares more boxes than it holds";
            ok = false;
        }
        if (ok) {
            boxes.resize((size_t)count * 6);
            ok = boxes.empty() || reader.raw(boxes.data(), boxes.size() * sizeof(float));
        }
    }

    else if (memcmp(tag, RRTVIS_TAG_PATH, 8) == 0) {
        ChunkReader reader(payload.data(), payload.size());
        uint32_t count = 0;
        ok = reader.u32(&count);
        if (ok && (uint64_t)count * sizeof(int32_t) > reader.remaining()) {
            if (error != nullptr) *error = "path chunk declares more nodes than it holds";
            ok = false;
        }
        if (ok) path.resize(count);
        for (uint32_t i = 0; ok && i < count; i++) {
            ok = reader.i32(&path[i]);
        }
        if (!ok && error != nullptr) *error = "path chunk is short";
    }


    return ok;
}

bool VisData::load(const std::string& filename, std::string* error) {
    meta.clear();
    fields.clear();
    map_width = 0;
    map_height = 0;
    map_rgba.clear();
    field_stride = 0;
    nodes.clear();
    node_fields.clear();
    edges.clear();
    edge_points.clear();
    boxes.clear();
    path.clear();
    edge_of_node.clear();
    dimensions = 2;

    FILE* fp = fopen(filename.c_str(), "rb");
    if (fp == nullptr) {
        if (error != nullptr) *error = "cannot open " + filename;
        return false;
    }

    // How long the file really is, so a declared chunk length can be checked against it.  Without
    // this the reader sizes its buffer from a number the file supplies: a run killed partway
    // through its export, which is the likeliest damaged file here, leaves a length field reading
    // as garbage, and resize() then either throws or asks for terabytes.  Either way the process
    // dies where the contract says load() returns false with error set.
    long file_bytes = 0;
    if (fseek(fp, 0, SEEK_END) == 0) {
        file_bytes = ftell(fp);
    }
    rewind(fp);

    char magic[6] = { 0 };
    uint16_t version = 0;
    uint32_t chunk_count = 0;
    bool ok = file_bytes > 0
           && fread(magic, 1, sizeof(magic), fp) == sizeof(magic)
           && fread(&version, sizeof(version), 1, fp) == 1
           && fread(&chunk_count, sizeof(chunk_count), 1, fp) == 1;
    if (ok && memcmp(magic, RRTVIS_MAGIC, sizeof(magic)) != 0) {
        if (error != nullptr) *error = filename + " is not an rrtvis file";
        ok = false;
    }
    if (ok && version != RRTVIS_VERSION) {
        if (error != nullptr) {
            *error = filename + " is rrtvis version " + numberToString(version)
                   + ", this build reads version " + numberToString(RRTVIS_VERSION);
        }
        ok = false;
    }

    std::vector<uint8_t> payload;
    for (uint32_t c = 0; ok && c < chunk_count; c++) {
        char tag[9] = { 0 };
        uint64_t bytes = 0;
        ok = fread(tag, 1, 8, fp) == 8 && fread(&bytes, sizeof(bytes), 1, fp) == 1;
        if (!ok) break;

        long position = ftell(fp);
        if (position < 0 || bytes > (uint64_t)(file_bytes - position)) {
            if (error != nullptr) {
                *error = filename + " declares a chunk longer than the file";
            }
            ok = false;
            break;
        }

        payload.resize((size_t)bytes);
        if (bytes > 0) {
            ok = fread(payload.data(), 1, (size_t)bytes, fp) == (size_t)bytes;
        }
        if (!ok) break;

        ok = applyChunk(tag, payload.data(), payload.size(), error);

        // Any other tag belongs to a state space this build does not know about; its payload has
        // already been consumed, so skipping it costs nothing.
    }

    fclose(fp);

    // FIELDS and NODES describe the same per-node layout from different chunks, and the viewer
    // reads a node's values by walking fields.  Nothing has tied the two together until here, so a
    // file whose NODES chunk declares fewer floats per node than FIELDS has entries reads one past
    // the end of the last node's values.
    if (ok && field_stride != (uint32_t)fields.size()) {
        if (error != nullptr) {
            *error = filename + " declares " + numberToString(fields.size()) + " fields but "
                   + numberToString(field_stride) + " values per node";
        }
        ok = false;
    }

    buildEdgeIndex();

    if (!ok && error != nullptr && error->empty()) {
        *error = filename + " ended early";
    }
    return ok;
}

void VisData::buildEdgeIndex() {
    edge_of_node.assign(nodes.size(), -1);
    for (size_t i = 0; i < edges.size(); i++) {
        int32_t node = edges[i].node;
        if (node >= 0 && node < (int32_t)edge_of_node.size()) {
            edge_of_node[(size_t)node] = (int32_t)i;
        }
    }
}

std::string VisData::metaString(const std::string& key, const std::string& fallback) const {
    std::map<std::string, std::string>::const_iterator it = meta.find(key);
    return it == meta.end() ? fallback : it->second;
}

double VisData::metaNumber(const std::string& key, double fallback) const {
    std::map<std::string, std::string>::const_iterator it = meta.find(key);
    double result = fallback;
    if (it != meta.end()) {
        char* end = nullptr;
        double parsed = strtod(it->second.c_str(), &end);
        if (end != it->second.c_str()) {
            result = parsed;
        }
    }
    return result;
}

void VisData::setMetaNumber(const std::string& key, double value) {
    meta[key] = numberToString(value);
}

int VisData::fieldIndex(const std::string& name) const {
    int found = -1;
    for (size_t i = 0; i < fields.size() && found < 0; i++) {
        if (fields[i].name == name) {
            found = (int)i;
        }
    }
    return found;
}

const float* VisData::fieldsOf(int node_index) const {
    const float* values = nullptr;
    size_t offset = (size_t)node_index * field_stride;
    if (field_stride > 0 && node_index >= 0 && offset + field_stride <= node_fields.size()) {
        values = &node_fields[offset];
    }
    return values;
}

void VisData::plotBounds(float* x_min, float* y_min, float* z_min,
                         float* x_max, float* y_max, float* z_max) const {
    float lo[3] = { INFINITY, INFINITY, INFINITY };
    float hi[3] = { -INFINITY, -INFINITY, -INFINITY };

    for (size_t i = 0; i < nodes.size(); i++) {
        float at[3] = { nodes[i].x, nodes[i].y, nodes[i].z };
        for (int axis = 0; axis < 3; axis++) {
            if (at[axis] < lo[axis]) lo[axis] = at[axis];
            if (at[axis] > hi[axis]) hi[axis] = at[axis];
        }
    }

    // Obstacle boxes are part of the scene whether or not a node reaches them.
    for (size_t i = 0; i + 5 < boxes.size(); i += 6) {
        for (int axis = 0; axis < 3; axis++) {
            if (boxes[i + axis] < lo[axis]) lo[axis] = boxes[i + axis];
            if (boxes[i + 3 + axis] > hi[axis]) hi[axis] = boxes[i + 3 + axis];
        }
    }

    if (map_width > 0 && map_height > 0) {
        float origin_x = (float)metaNumber("map_origin_x", 0);
        float origin_y = (float)metaNumber("map_origin_y", 0);
        float step_x = (float)metaNumber("map_step_x", 1);
        float step_y = (float)metaNumber("map_step_y", 1);
        float corners_x[2] = { origin_x, origin_x + step_x * map_width };
        float corners_y[2] = { origin_y, origin_y + step_y * map_height };
        for (int i = 0; i < 2; i++) {
            if (corners_x[i] < lo[0]) lo[0] = corners_x[i];
            if (corners_x[i] > hi[0]) hi[0] = corners_x[i];
            if (corners_y[i] < lo[1]) lo[1] = corners_y[i];
            if (corners_y[i] > hi[1]) hi[1] = corners_y[i];
        }
        if (lo[2] > 0) lo[2] = 0;
        if (hi[2] < 0) hi[2] = 0;
    }

    // Nothing to bound, or a degenerate axis: a unit extent keeps the camera's arithmetic finite.
    for (int axis = 0; axis < 3; axis++) {
        if (!(lo[axis] < hi[axis])) {
            if (!std::isfinite(lo[axis]) || !std::isfinite(hi[axis])) {
                lo[axis] = 0;
                hi[axis] = 1;
            }
            else {
                hi[axis] = lo[axis] + 1;
            }
        }
    }

    *x_min = lo[0];
    *y_min = lo[1];
    *z_min = lo[2];
    *x_max = hi[0];
    *y_max = hi[1];
    *z_max = hi[2];
}
