#include "State2DElevationMath.h"
#include <cmath>

State2DElevationMath::State2DElevationMath() { }

State2DElevationMath::State2DElevationMath(float _cost_scale) {
    cost_scale = _cost_scale;
}

// x and y start at 1 because the gradient is a backward difference against x-1 and y-1.
float State2DElevationMath::pointCost(State2D* point, float heading_rad) {
    int x = point->x;
    int y = point->y;
    if (x < 1 || x >= maximums.x || y < 1 || y >= maximums.y) {
        return INFINITY;
    }
    else {
        float dx = map->getGrayscalePixel(x, y) - map->getGrayscalePixel(x - 1, y);
        float dy = map->getGrayscalePixel(x, y) - map->getGrayscalePixel(x, y - 1);
        // Slope along the direction of travel is the elevation gradient projected onto the
        // heading, so the components are summed before taking the magnitude.  Taking it of each
        // component separately would charge a traverse across a saddle, where one component
        // climbs and the other descends, as if both were climbs.
        float slope = dx * cosf(heading_rad) + dy * sinf(heading_rad);
        return 1.0f + (cost_scale * fabsf(slope));
    }
}
