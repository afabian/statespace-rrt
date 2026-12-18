#ifndef RRT_MAPFLOATER_H
#define RRT_MAPFLOATER_H

#include "StateFloater.h"
#include <string>
#include <png.h>


class MapFloater {

public:
    MapFloater(std::string pngfile, float _accel_scale);
    ~MapFloater();

    // Owns raw row and grayscale buffers, so copying would double-free them.  Nothing copies a
    // MapFloater today; the engine holds it by pointer.
    MapFloater(const MapFloater&) = delete;
    MapFloater& operator=(const MapFloater&) = delete;

    void getBounds(StateFloater* minimums, StateFloater* maximums);
    float getGrayscalePixel(int width_pos, int height_pos);

private:
    void load_png(std::string pngfile);
    void make_grayscale();
    inline int grayoffset(int width_pos, int height_pos) { return height_pos * image_width + width_pos; }

    int image_width = 0;
    int image_height = 0;
    png_bytep *image_rows = NULL;

    float* grayscale = nullptr;

    float accel_scale = 1;

};


#endif
