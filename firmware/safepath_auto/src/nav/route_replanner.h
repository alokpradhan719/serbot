#ifndef ROUTE_REPLANNER_H
#define ROUTE_REPLANNER_H

#include "astar.h"
#include "occupancy_to_astar.h"

namespace SafePath {

class RouteReplanner {
public:

    static PathResult replan(
        const OccupancyGrid& map,
        Point currentPosition,
        Point goal,
        int clearanceCells = 0
    );

};

}

#endif