#ifndef STATEFLOATER_H
#define STATEFLOATER_H

#include <string>

class StateFloater {

friend class StateFloaterMath;
friend class MapFloater;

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