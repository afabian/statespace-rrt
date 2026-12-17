#include "StateFloater.h"

StateFloater::StateFloater() { }

StateFloater::StateFloater(double _t, double _y, double _vy) {
    t = _t;
    y = _y;
    vy = _vy;
}

void StateFloater::set(double _t, double _y, double _vy) {
    t = _t;
    y = _y;
    vy = _vy;
}

std::string StateFloater::toString() const {
    return std::string("(" + std::to_string(t) + ":" + std::to_string(y)  + "@" + std::to_string(vy) + ")");
}

bool StateFloater::operator==(const StateFloater& other) const {
    return t == other.t && y == other.y && vy == other.vy;
}
