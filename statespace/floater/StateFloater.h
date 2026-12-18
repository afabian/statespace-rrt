#ifndef STATEFLOATER_H
#define STATEFLOATER_H

#include <string>

// Declared rather than included: the exporter's trait reads this state's fields, and granting it
// that access here is narrower than making the fields public, which is what the alternative was.
template <class State> struct VisTraits;

class StateFloater {

friend class StateFloaterMath;
friend class MapFloater;
friend struct VisTraits<StateFloater>;

public:
    StateFloater();
    StateFloater(double _t, double _y, double _vy);
    void set(double _t, double _y, double _vy);
    std::string toString() const;
    bool operator==(const StateFloater& other) const;

protected:
    double t = 0;
    double y = 0;
    double vy = 0;

};

#endif