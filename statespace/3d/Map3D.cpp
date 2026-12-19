#include "Map3D.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cerrno>
#include <iostream>
#include <cmath>
#include <cstdint>

Map3D::Map3D(std::string datafile) {
    FILE* fp = fopen(datafile.c_str(), "r");
    if (fp == NULL) {
        std::cerr << "Map3D: cannot open " << datafile << ": " << strerror(errno) << std::endl;
        abort();
    }

    bool header_ok =
        fscanf(fp, "%lf %lf %lf", &border.bound_lower.x, &border.bound_lower.y, &border.bound_lower.z) == 3 &&
        fscanf(fp, "%lf %lf %lf", &border.bound_upper.x, &border.bound_upper.y, &border.bound_upper.z) == 3;
    if (!header_ok) {
        std::cerr << "Map3D: " << datafile << " does not start with two border corner lines"
                  << std::endl;
        abort();
    }

    // Each object is an origin followed by a size.  The loop ends when a full record does not
    // read, rather than on feof(): testing feof() after a successful read is still false, so the
    // old loop ran one extra iteration and recorded a phantom object from a failed scan, whose
    // bounds were whatever happened to be in memory.
    State3D origin, size;
    while (object_count < MAP3D_MAX_OBJECTS &&
           fscanf(fp, "%lf %lf %lf %lf %lf %lf",
                  &origin.x, &origin.y, &origin.z, &size.x, &size.y, &size.z) == 6) {
        objects[object_count].bound_lower.x = origin.x;
        objects[object_count].bound_lower.y = origin.y;
        objects[object_count].bound_lower.z = origin.z;
        objects[object_count].bound_upper.x = origin.x + size.x;
        objects[object_count].bound_upper.y = origin.y + size.y;
        objects[object_count].bound_upper.z = origin.z + size.z;
        object_count++;
    }

    fclose(fp);
}

// The planning extent, which is the map border.  It lived in the renderer, so deleting that took it
// with it; it is map data and belongs here.
void Map3D::getBounds(State3D *minimums, State3D *maximums) {
    *minimums = border.bound_lower;
    *maximums = border.bound_upper;
}
