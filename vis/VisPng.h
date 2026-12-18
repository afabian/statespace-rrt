#ifndef VISPNG_H
#define VISPNG_H

#include <cstdint>
#include <string>
#include <vector>

// Reads a PNG into tightly packed 8-bit RGBA, row 0 first, for embedding in a .rrtvis file.  The
// Map classes already decode their own image but keep it private and in their own layout, so the
// exporter decodes the file again rather than reaching into them; it runs once per export and
// keeps the viewer free of libpng.
//
// Returns false and fills error on any failure, including a malformed file: unlike the Map loaders
// this must not abort, because a missing map is a reason to export without one.
bool visLoadPngRGBA(const std::string& path, int* width, int* height,
                    std::vector<uint8_t>* rgba, std::string* error);

#endif
