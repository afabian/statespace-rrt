#ifndef STATERACER_H
#define STATERACER_H

#include <string>

// Declared rather than included: the exporter's trait reads this state's fields, and granting it
// that access here is narrower than making the fields public, which is what the alternative was.
template <class State> struct VisTraits;

class StateRacer {

    friend class StateRacerMath;
    friend class MapRacer;
    friend class ModelRacer;
    friend struct VisTraits<StateRacer>;

public:
    StateRacer();
    StateRacer(double _x, double _y);
    StateRacer(double _x, double _y, double _v, double _h);
    StateRacer get();
    void set(StateRacer source);
    void set(StateRacer* source);
    void set(double _x, double _y, double _v, double _h);
    std::string toString();
    bool operator==(const StateRacer &other);

protected:
    double x;
    double y;
    double v;
    double h;

};

#endif