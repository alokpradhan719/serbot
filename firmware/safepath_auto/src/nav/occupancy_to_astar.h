#ifndef OCCUPANCY_TO_ASTAR_H
#define OCCUPANCY_TO_ASTAR_H

#include "occupancy_grid.h"
#include "nav_types.h"

namespace SafePath {

class OccupancyToAStar {
public:
    static Grid convert(const OccupancyGrid& occupancyGrid);
};

}

#endif