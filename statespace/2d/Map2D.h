#ifndef RRT_MAP2D_H
#define RRT_MAP2D_H

#include "State2D.h"
#include <string>
#include <png.h>

class Map2D {

public:
    Map2D(std::string pngfile);
    ~Map2D();

    // Owns raw row and grayscale buffers, so copying would double-free them.  Nothing copies a
    // Map2D today; the engine holds it by pointer.
    Map2D(const Map2D&) = delete;
    Map2D& operator=(const Map2D&) = delete;

    void getBounds(State2D* minimums, State2D* maximums);
    float getGrayscalePixel(int width_pos, int height_pos);

private:
    void load_png(std::string pngfile);
    void make_grayscale();
    inline int grayoffset(int width_pos, int height_pos) { return height_pos * image_width + width_pos; }

    int image_width = 0;
    int image_height = 0;
    png_bytep *image_rows = NULL;

    float* grayscale = nullptr;

};


#endif
