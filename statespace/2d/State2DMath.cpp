#include "State2DMath.h"
#include <cmath>

State2DMath::State2DMath() { }

State2DMath::State2DMath(float _cost_scale) {
    cost_scale = _cost_scale;
}

float State2DMath::pointCost(State2D* point, float) {
    int x = point->x;
    int y = point->y;
    if (x < 0 || x >= maximums.x || y < 0 || y >= maximums.y) {
        return INFINITY;
    }
    else {
        return 1.0f + (cost_scale * (1.0f - map->getGrayscalePixel(x, y)));
    }
}
