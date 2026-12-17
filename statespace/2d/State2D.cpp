#include "State2D.h"

State2D::State2D() { }

State2D::State2D(double _x, double _y) : x(_x), y(_y) { }

void State2D::set(const State2D& source) {
    x = source.x;
    y = source.y;
}

void State2D::set(double _x, double _y) {
    x = _x;
    y = _y;
}

std::string State2D::toString() const {
    return std::string("(" + std::to_string(x) + "," + std::to_string(y) + ")");
}

bool State2D::operator==(const State2D& other) const {
    return x == other.x && y == other.y;
}
