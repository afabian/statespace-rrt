#ifndef STATE3D_H
#define STATE3D_H

#include <string>

// Declared rather than included: the exporter's trait reads this state's fields, and granting it
// that access here is narrower than making the fields public.
template <class State> struct VisTraits;

class State3D {
  
friend class State3DMath;
    friend struct VisTraits<State3D>;
friend class Map3D;

public:
    State3D();
    State3D(double _x, double _y, double _z);
    State3D get();
    void set(State3D source);
    void set(State3D* source);
    void set(double _x, double _y, double _z);
    std::string toString();
    bool operator==(const State3D &other);

protected:
    double x = 0;
    double y = 0;
    double z = 0;

};

#endif