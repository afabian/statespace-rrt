#ifndef STATE3DMATH_H
#define STATE3DMATH_H

#include "State3D.h"
#include "Map3D.h"
#include <vector>

class State3DMath {

public:
    // Lets RRT deduce its Map parameter, and makes the StateMath/Map pairing explicit.
    using MapType = Map3D;

    State3DMath();
    State3DMath(float scale);

    void setMap(Map3D* _map);
    // Forwarded to the map.  The engine needs the extent of the space to size its goal and
    // neighbourhood thresholds, and this is the only thing it still asks a plug-in about the map.
    void getBounds(State3D* minimums, State3D* maximums);
    // The obstacles as axis-aligned boxes, six floats each: lower x,y,z then upper x,y,z.  Public
    // because anything drawing a 3D run needs the scene as well as the tree, and reaching through
    // to the map for it would make every such caller a friend of Map3D.
    void getObstacleBoxes(std::vector<float>* out) const;
    void setCostScale(float _scale);

    bool edgeInObstacle(State3D* pointA, State3D* pointB);
    float edgeCost(State3D* pointA, State3D* pointB, State3D* pointB_updated=nullptr);

    double distance(State3D* a, State3D* b);
    double approx_distance(State3D* a, State3D* b);

    void setRandomStateConstraints(State3D _minimums, State3D _maximums);
    State3D getRandomState();

protected:
    bool pointInObstacle(State3D* point);
    float pointCost(State3D* point);

    State3D minimums, maximums;
    State3D scale, shift;

    float cost_scale = 1;

    // A segment is parallel to a pair of box faces below this much travel along that axis, and
    // the slab test has to handle that case rather than divide by it.
    const double SEGMENT_PARALLEL_EPSILON = 1e-12;

    bool insideBorder(State3D* point);
    bool segmentHitsBox(State3D* pointA, State3D* pointB, const Map3DObject& box);

    Map3D* map = nullptr;
};

#endif