#ifndef RRTVISFILE_H
#define RRTVISFILE_H

#include <cstdint>
#include <map>
#include <string>
#include <vector>

// On-disk description of one planner run: the map, the whole graph, the final path, and whatever
// per-node values the state space chose to publish.  The engine-side exporter writes it and the
// viewer reads it, and neither end shares a type with the other, so the viewer links none of the
// planner and a run can be re-examined long after it finished.
//
// Layout is a fixed header followed by tagged chunks:
//
//   header   char magic[6] = "RRTVIS", uint16 version, uint32 chunk_count
//   chunk    char tag[8], uint64 payload_bytes, payload
//
// A reader skips tags it does not recognise, which is what lets a state space add a chunk of its
// own without the common reader changing.  Integers are little-endian and floats are IEEE-754
// binary32; one machine writes and reads these, so no conversion is attempted and the magic plus
// version is what catches a file from an incompatible build.

const uint16_t RRTVIS_VERSION = 1;

// Tags are exactly 8 bytes, space padded.
#define RRTVIS_TAG_META    "META    "
#define RRTVIS_TAG_FIELDS  "FIELDS  "
#define RRTVIS_TAG_MAPRGBA "MAPRGBA "
#define RRTVIS_TAG_NODES   "NODES   "
#define RRTVIS_TAG_EDGEGEO "EDGEGEO "
#define RRTVIS_TAG_PATH    "PATH    "
// Axis-aligned obstacle boxes, for a state space whose map is geometry rather than an image.
#define RRTVIS_TAG_BOXES   "BOXES   "

// One per-node scalar beyond cost.  kind tells the viewer how to present the number and which
// overlays make sense: an angle can be drawn as a heading tick, a speed can drive a colour ramp.
struct VisField {
    std::string name = "";
    std::string unit = "";
    std::string kind = "scalar";    // scalar | angle_rad | speed | time | position
};

// id is always the node's own index, carried explicitly so a reader can verify the file rather
// than trust it.  parent is an index, or -1 for the root and for anything left unattached.
// x, y and z are plot coordinates, which are not always the state's own: floater plots time across.
// z is zero for a two-dimensional run and the viewer's camera ignores it.
struct VisNode {
    int32_t id = -1;
    int32_t parent = -1;
    float x = 0;
    float y = 0;
    float z = 0;
    float cost = 0;
};

// The geometry of the transition from nodes[node].parent to nodes[node], as a polyline in plot
// coordinates.  Straight-line state spaces emit two points; the ones that integrate a model emit
// the shape the vehicle actually follows, which is the whole reason this is not derived from the
// endpoints in the viewer.
struct VisEdge {
    int32_t node = -1;
    uint32_t first_point = 0;       // index into VisData::edge_points, in points not floats
    uint32_t point_count = 0;
};

class VisData {

public:
    bool load(const std::string& filename, std::string* error);

    // Applies one chunk from any source.  The file reader and the live stream both use it, so the
    // parsers and their bounds checks exist once rather than once per transport.  An unrecognised
    // tag succeeds without doing anything, which is what lets a state space add its own.
    bool applyChunk(const char tag[8], const uint8_t* payload, size_t bytes, std::string* error);
    bool save(const std::string& filename, std::string* error) const;

    // meta carries scenario description and the pixel-to-plot mapping.  Documented keys:
    //   statespace, scenario              which extension the viewer should attach
    //   axis_x_label, axis_y_label        axis names, since plot x is not always state x
    //   map_origin_x, map_origin_y        plot coordinates of image pixel (0,0)
    //   map_step_x, map_step_y            plot units per pixel column and row; negative flips
    //   goal_cost, goal_node, start_node, node_count, elapsed_s, threads, seed, samples
    std::map<std::string, std::string> meta;

    std::vector<VisField> fields;

    // Two or three, from the file's dimensions key.  It decides how many coordinates a node and an
    // edge point carry on disk, which is why a two-dimensional file written before this existed
    // still reads: the key is absent and two is the default.
    int dimensions = 2;

    int map_width = 0;
    int map_height = 0;
    std::vector<uint8_t> map_rgba;      // map_width * map_height * 4, row 0 first

    // Field values live in one flat array rather than inside VisNode, so a 200k node graph costs
    // one allocation and nodes stay 12 bytes.
    uint32_t field_stride = 0;
    std::vector<VisNode> nodes;
    std::vector<float> node_fields;

    std::vector<VisEdge> edges;
    // Interleaved plot coordinates, two or three per point according to dimensions.
    std::vector<float> edge_points;

    // Axis-aligned obstacle boxes, six floats each: lower x,y,z then upper x,y,z.  Used instead of
    // a map image by a state space whose obstacles are geometry.
    std::vector<float> boxes;

    std::vector<int32_t> path;          // start to goal order

    // Derived on load rather than stored: edge_of_node[i] indexes edges for the transition into
    // node i, or -1 when that node has none.  Everything that wants an edge wants it by its child
    // node, and scanning for it is the one lookup a 200k-node graph cannot afford repeatedly.
    std::vector<int32_t> edge_of_node;
    void buildEdgeIndex();

    std::string metaString(const std::string& key, const std::string& fallback) const;
    double metaNumber(const std::string& key, double fallback) const;
    void setMetaNumber(const std::string& key, double value);
    int fieldIndex(const std::string& name) const;
    const float* fieldsOf(int node_index) const;

    // Plot-space bounding box over every node, the map extent and any obstacle boxes.  Falls back
    // to a unit cube when there is nothing to bound.
    void plotBounds(float* x_min, float* y_min, float* z_min,
                    float* x_max, float* y_max, float* z_max) const;

};

#endif
