#ifndef RRT_MAPRACER_H
#define RRT_MAPRACER_H

#include "StateRacer.h"
#include <string>
#include <png.h>


class MapRacer {

public:
    explicit MapRacer(std::string pngfile);
    void getBounds(StateRacer* minimums, StateRacer* maximums);
    bool getPixelIsObstacle(int width_pos, int height_pos);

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
