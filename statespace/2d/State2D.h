#ifndef STATE2D_H
#define STATE2D_H

#include <string>

// A point in the 2D state space.  x and y are public because every collaborator
// (State2DMath, State2DElevationMath, Map2D) needs them; the previous protected-plus-friend
// arrangement granted the same access with more ceremony.
class State2D {

public:
    State2D();
    State2D(double _x, double _y);
    void set(const State2D& source);
    void set(double _x, double _y);
    std::string toString() const;
    bool operator==(const State2D& other) const;

    double x = 0;
    double y = 0;

};

#endif
